"""S600 ROS subscriber -> bounded previews and complete telemetry over SSH stdio."""
import argparse
from collections import defaultdict, deque
import json
import os
from pathlib import Path
import queue
import signal
import sys
import threading
import time
import zlib
from types import SimpleNamespace

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
from .wire import packet, image_array, cloud_array
from .preview_policy import MODES, supports_cloud, wants_topic
from .preview_encoder import PreviewEncoder
from .preview_budget import PreviewBudget
from .native_receiver import create_receiver, KINDS
from .video_encoder import VideoEncoder

ROOT = Path(__file__).resolve().parent.parent
PREFIX = "/camera/d457/"
SENSOR_QOS = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
LOG_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
TF_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)

def clean(value):
    if isinstance(value, np.generic): return clean(value.item())
    if isinstance(value, np.ndarray): return clean(value.tolist())
    if isinstance(value, dict): return {str(k):clean(v) for k,v in value.items()}
    if isinstance(value, (list, tuple)): return [clean(v) for v in value]
    if isinstance(value, float) and not np.isfinite(value): return None
    return value

def json_packet(kind, value):
    raw=json.dumps(clean(value),ensure_ascii=False,separators=(",", ":")).encode()
    return packet({"type":kind,"codec":"json-zlib"},zlib.compress(raw,1))

def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

class Bridge(Node):
    def __init__(self, stop, camera=None, preview_mode="all"):
        self.camera=camera
        self.preview_mode=preview_mode
        self.cloud_backend='board'  # PC must advertise support before changing wire behavior.
        self.video_codec='jpeg'
        self.video_keyframe_requested=False
        self.capabilities=camera['capabilities'] if camera else dict.fromkeys(
            ('color','depth','infra1','infra2','gyro','accel'),True)
        self.prefix=camera["namespace"]+"/" if camera else PREFIX
        self.alias=camera["alias"] if camera else "d457"
        self.serial=camera["serial"] if camera else "235422300386"
        from realsense_multi.config import binding_id
        self.hardware_id=binding_id(camera) if camera else self.serial
        self.logger_name=self.prefix.strip("/").replace("/", ".")
        super().__init__(self.alias+"_remote_"+str(os.getpid()))
        self.stop=stop
        self.native,self.native_error=create_receiver(camera)
        self.native_sources={}
        self.lock=threading.RLock()
        self.subs={};self.latest={};self.details={};self.imu=defaultdict(lambda:deque(maxlen=1500))
        self.rates=defaultdict(lambda:deque(maxlen=1000));self.counts=defaultdict(int)
        self.topics={};self.params={};self.descriptors={};self.responses=deque(maxlen=30)
        self.driver_logs=deque(maxlen=100)
        self.commands=queue.Queue(maxsize=30)
        self.pc=AsyncParameterClient(self,self.prefix.rstrip("/"))
        self.params_pending=False
        self.last_param_refresh=0.
        self.create_timer(2.,self.discover)
        self.create_timer(.1,self.controls)
        self.discover()

    def discover(self):
        topics=dict(self.get_topic_names_and_types())
        self.topics={k:v for k,v in topics.items() if k.startswith(self.prefix)}
        for name in list(self.subs):
            types=topics.get(name)
            promote=(self.native and self.camera and self.camera.get('backend')=='uvc'
                and name in self.native_sources and self.native_sources[name]==name and name+'/compressed' in topics)
            if not types or not self.wants(name,types[0]) or promote:
                sub=self.subs.pop(name)
                if name in self.native_sources:
                    self.native.subscribe(self.native_sources.pop(name),None)
                else: self.destroy_subscription(sub)
                with self.lock:
                    for mapping in (self.latest,self.details,self.imu,self.rates): mapping.pop(name,None)
        for name,types in topics.items():
            if name in self.subs or not types: continue
            if not self.wants(name,types[0]): continue
            kind=types[0]
            try:
                if self.native and kind in KINDS:
                    source=name
                    compressed=name+'/compressed'
                    if self.camera and self.camera.get('backend')=='uvc' and kind=='sensor_msgs/msg/Image' and compressed in topics:
                        source=compressed;kind='sensor_msgs/msg/CompressedImage'
                    self.native.subscribe(source,kind)
                    self.native_sources[name]=source
                    self.subs[name]=None
                    continue
                cls=get_message(kind)
                qos=LATCHED_QOS if "extrinsics/" in name or name=="/tf_static" or name.endswith("imu_info") else SENSOR_QOS
                if name=="/rosout": qos=LOG_QOS
                if name=="/tf_static": qos=TF_QOS
                self.subs[name]=self.create_subscription(cls,name,lambda msg,n=name,k=kind:self.receive(n,k,msg),qos)
            except Exception as exc:
                self.responses.append({"ok":False,"message":f"Subscribe {name}: {exc}"})
        if not self.params_pending and self.pc.services_are_ready() and (not self.params or time.monotonic()-self.last_param_refresh>=10.):
            self.refresh_parameters()

    def wants(self,name,kind):
        # The compressed transport represents its existing logical image topic;
        # never subscribe to it twice in "all" mode or render a duplicate card.
        if kind=='sensor_msgs/msg/CompressedImage': return False
        if self.cloud_backend=='pc' and supports_cloud(self.capabilities):
            if name==self.prefix+'depth/color/points':return False
            if name==self.prefix+'depth/image_rect_raw' and self.preview_mode in ('cloud','all'):return True
        return wants_topic(name,kind,self.prefix,self.preview_mode,self.capabilities)

    def receive(self,name,kind,msg):
        if not self.wants(name,kind): return
        now=time.monotonic()
        if name=="/rosout":
            if msg.name==self.logger_name or msg.name.startswith(self.logger_name+"."):
                with self.lock:
                    self.driver_logs.append({"stamp":msg.stamp.sec+msg.stamp.nanosec*1e-9,
                        "level":msg.level,"message":msg.msg})
            return
        if name=="/tf_static":
            msg.transforms=[t for t in msg.transforms if t.child_frame_id.startswith(self.alias+"_")]
            if not msg.transforms: return
        if name=="/diagnostics":
            if self.camera and self.camera.get("backend")=="oak":
                msg.status=[s for s in msg.status if self.hardware_id==s.hardware_id]
            else:
                msg.status=[s for s in msg.status if self.hardware_id==s.hardware_id or
                            self.logger_name in s.name or self.alias+":" in s.name]
            if not msg.status: return
        with self.lock:
            self.counts[name]+=1;self.rates[name].append(now)
            if kind in ("sensor_msgs/msg/Image","sensor_msgs/msg/PointCloud2"):
                self.latest[name]=(self.counts[name],now,msg)
            elif kind=="sensor_msgs/msg/Imu":
                row={"stamp":stamp(msg),"arrival":now,"frame":msg.header.frame_id,
                     "gyro":[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z],
                     "accel":[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z],
                     "orientation_available":bool(msg.orientation_covariance[0]!=-1.)}
                self.imu[name].append(row)
                self.details[name]=row
            elif kind=="std_msgs/msg/String" and name.endswith("/status"):
                try: self.details[name]=json.loads(msg.data)
                except ValueError: self.details[name]=msg
            else:
                self.details[name]=msg

    def refresh_parameters(self):
        self.params_pending=True
        self.last_param_refresh=time.monotonic()
        future=self.pc.list_parameters()
        def listed(f):
            try:
                names=f.result().result.names
                self.pc.get_parameters(names).add_done_callback(lambda result:self.got_parameters(names,result))
                self.pc.describe_parameters(names).add_done_callback(lambda result:self.got_descriptors(names,result))
            except Exception as exc:
                self.responses.append({"ok":False,"message":str(exc)})
                self.params_pending=False
        future.add_done_callback(listed)

    def got_parameters(self,names,future):
        try:
            self.params=dict(zip(names,[parameter_value_to_python(v) for v in future.result().values]))
        finally:
            self.params_pending=False

    def got_descriptors(self,names,future):
        self.descriptors={n:message_to_ordereddict(d) for n,d in zip(names,future.result().descriptors)}
        if self.camera:
            from realsense_multi.config import IDENTITY_PARAMETERS
            for name in IDENTITY_PARAMETERS:
                if name in self.descriptors:
                    self.descriptors[name]["read_only"]=True

    def controls(self):
        while not self.commands.empty():
            command=self.commands.get_nowait()
            if not isinstance(command,dict): continue
            if command.get('op')=='keyframe':
                if not self.camera or command.get('camera')==self.alias:self.video_keyframe_requested=True
                continue
            if command.get('op')=='preview':
                if self.camera and command.get('camera')!=self.alias:
                    self.responses.append({'ok':False,'message':'拒绝跨相机预览请求'});continue
                mode=command.get('mode')
                if mode not in MODES:
                    self.responses.append({'ok':False,'message':'无效预览模式'});continue
                cloud_backend=command.get('cloud_backend','board')
                video_codec=command.get('rgb_codec','jpeg')
                if video_codec not in ('jpeg','auto','h264','h265'):
                    self.responses.append({'ok':False,'message':'Invalid RGB preview codec'});continue
                if cloud_backend not in ('board','pc'):
                    self.responses.append({'ok':False,'message':'Invalid cloud preview backend'});continue
                if mode!=self.preview_mode or cloud_backend!=self.cloud_backend:
                    self.preview_mode=mode
                    self.cloud_backend=cloud_backend
                    self.discover()
                self.video_codec=video_codec
                continue
            if command.get("op")=="refresh":
                self.refresh_parameters();continue
            if command.get("op")!="set": continue
            name=command.get("name","")
            if self.camera:
                from realsense_multi.config import IDENTITY_PARAMETERS
                if command.get("camera")!=self.alias or name in IDENTITY_PARAMETERS:
                    self.responses.append({"ok":False,"message":"拒绝跨相机或身份参数修改"});continue
            if name not in self.params or self.descriptors.get(name,{}).get("read_only",False):
                self.responses.append({"ok":False,"message":"参数不存在或只读: "+name});continue
            try:
                future=self.pc.set_parameters([Parameter(name,value=command["value"])])
                future.add_done_callback(lambda f,c=command:self.parameter_set(c,f))
            except Exception as exc:
                self.responses.append({"ok":False,"message":str(exc)})

    def parameter_set(self,command,future):
        try:
            results=future.result().results
            ok=all(x.successful for x in results)
            message=command["name"]+": "+("已应用" if ok else "; ".join(x.reason for x in results))
            if ok and command.get("persist",False):
                import yaml
                from realsense_multi.config import camera_paths, atomic_write
                import fcntl
                path=camera_paths(self.camera)["config"] if self.camera else Path(__file__).with_name("camera.yaml")
                with path.with_suffix(".lock").open("w") as lock:
                    fcntl.flock(lock,fcntl.LOCK_EX)
                    config=yaml.safe_load(path.read_text())
                    config[command["name"]]=command["value"]
                    atomic_write(path,yaml.safe_dump(config,allow_unicode=True,sort_keys=False))
                message+="，已保存为启动参数"
            self.responses.append({"ok":ok,"message":message})
            self.refresh_parameters()
        except Exception as exc:
            self.responses.append({"ok":False,"message":str(exc)})

    def state(self):
        now=time.monotonic()
        with self.lock:
            rates={}
            for name,times in self.rates.items():
                recent=[t for t in times if now-t<2.]
                rate=(len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 else 0.
                rates[name]={"hz":rate,"count":self.counts[name],"age":now-times[-1]}
            details={}
            for name,msg in self.details.items():
                if isinstance(msg,dict): details[name]=msg;continue
                value=message_to_ordereddict(msg)
                if isinstance(value.get("json_data"),str):
                    try: value["json_data"]=json.loads(value["json_data"])
                    except ValueError: pass
                if name=="/diagnostics":
                    for status in value["status"]:
                        if isinstance(status.get("level"),str): status["level"]=ord(status["level"])
                details[name]=value
            batches={name:list(rows) for name,rows in self.imu.items()}
            for rows in self.imu.values(): rows.clear()
            responses=list(self.responses)
            if self.native:
                native_rates=self.native.stats()
                rates.update({name:native_rates[source] for name,source in self.native_sources.items() if source in native_rates})
        return {"camera":self.alias,"serial":self.serial,"namespace":self.prefix.rstrip("/"),
                "preview":{"mode":self.preview_mode,"subscriptions":sorted(self.subs),
                    "cloud_backend":self.cloud_backend,"depth_scale_m":.001,
                    "rgb_codec":self.video_codec,
                    "receiver":self.native.backend if self.native else "python", "receiver_error":self.native_error,
                    "source_topics":dict(self.native_sources)},
                "rates":rates,"details":details,"topics":self.topics,"parameters":self.params,
                "descriptors":self.descriptors,"imu_batches":batches,"responses":responses,
                "driver_logs":list(self.driver_logs),"board_monotonic":now}

def main():
    # Each camera has its own preview process; avoid nested OpenCV thread pools.
    cv2.setNumThreads(1)
    parser=argparse.ArgumentParser()
    parser.add_argument("--preview-fps",type=float,default=10.)
    parser.add_argument("--preview-mib-s",type=float,default=1.,help="Per-camera preview bandwidth ceiling")
    parser.add_argument("--cloud-points",type=int,default=18000)
    parser.add_argument("--camera",help="Registered camera alias or serial")
    parser.add_argument("--preview-mode",choices=MODES,default="all")
    parser.add_argument("--jpeg-backend",choices=('auto','software','jpu'),default='auto')
    parser.add_argument("--color-conversion",choices=('auto','cpu','opencl'),default='auto')
    args=parser.parse_args()
    if not 1<=args.preview_fps<=20 or not 100<=args.cloud_points<=100000 or not .25<=args.preview_mib_s<=20:
        parser.error("preview FPS or cloud point limit out of range")
    stop=threading.Event()
    # Preview is expendable under load; raw acquisition and algorithms have priority.
    try:os.nice(5)
    except OSError:pass
    budget=PreviewBudget(args.preview_fps,args.preview_mib_s*1024*1024)
    write_seconds=0.
    outgoing=queue.Queue(maxsize=1)
    camera=None
    if args.camera:
        from realsense_multi.config import resolve, camera_paths
        camera=resolve(args.camera)
    rclpy.init();node=Bridge(stop,camera,args.preview_mode)
    encoder=PreviewEncoder(args.jpeg_backend,args.color_conversion)
    video=VideoEncoder()
    def encode_video(data,encoding,from_jpeg=False):
        selected=node.video_codec
        if data.ndim!=3 or encoding.lower() not in ('rgb8','bgr8','8uc3'):return None
        if selected=='jpeg' or (selected=='auto' and (from_jpeg or (camera and camera.get('backend')=='uvc'))):return None
        return video.encode(data,encoding,'h264' if selected=='auto' else selected)
    executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
    ros_thread=threading.Thread(target=executor.spin,daemon=True);ros_thread.start()
    dropped=0
    def reader():
        try:
            for line in sys.stdin:
                if len(line)>16384: continue
                try: node.commands.put_nowait(json.loads(line))
                except (ValueError,queue.Full): pass
        finally: stop.set()
    def writer():
        nonlocal write_seconds
        try:
            while not stop.is_set():
                try: raw=outgoing.get(timeout=.2)
                except queue.Empty: continue
                began=time.monotonic()
                sys.stdout.buffer.write(raw);sys.stdout.buffer.flush()
                write_seconds=time.monotonic()-began
        except (BrokenPipeError,OSError): stop.set()
    threading.Thread(target=reader,daemon=True).start()
    threading.Thread(target=writer,daemon=True).start()
    signal.signal(signal.SIGTERM,lambda *_:stop.set())
    signal.signal(signal.SIGINT,lambda *_:stop.set())
    inventory_path=camera_paths(camera)["inventory"] if camera else ROOT/"device_inventory.json"
    def hello_packet():
        inventory=json.loads(inventory_path.read_text()) if inventory_path.exists() else {}
        startup={}
        if camera and camera_paths(camera)["status"].exists():
            startup=json.loads(camera_paths(camera)["status"].read_text())
        from realsense_multi.config import service_unit
        return json_packet("hello",{"camera":camera,"startup":startup,"inventory":inventory,
            "namespace":node.prefix,"preview_fps":args.preview_fps,
            "cloud_limit":args.cloud_points,"camera_owner":service_unit(camera) if camera else "d457-camera.service",
            "imu_units":{"gyro":"rad/s","accel":"m/s²"}})
    outgoing.put(hello_packet())
    last_sent={};last_state=last_cloud=last_hello=0.
    try:
        while not stop.is_set():
            start=time.monotonic();bundle=[]
            if node.video_keyframe_requested:
                video.request_keyframe();node.video_keyframe_requested=False
            if node.video_codec=='jpeg' or (node.video_codec=='auto' and camera and camera.get('backend')=='uvc'):
                video.close()
            # Reannounce after a driver restart or a preview bundle drop.
            if start-last_hello>=5.:
                bundle.append(hello_packet());last_hello=start
            with node.lock: latest=dict(node.latest)
            if node.native:
                for name,source in list(node.native_sources.items()):
                    if name.endswith('/points') and start-last_cloud<.2: continue
                    result=node.native.take(source,last_sent.get('native:'+source,0),args.cloud_points)
                    if not result: continue
                    meta,payload=result
                    if start-meta['received']>2.: continue
                    common=dict(topic=name,seq=meta['seq'],stamp=meta['stamp_ns']/1e9,frame=meta['frame'])
                    if meta['kind']=='cloud':
                        bundle.append(packet(dict(common,type='cloud',shape=meta['shape'],codec='f32-zlib',
                            source_points=meta['source_points']),zlib.compress(payload,1)))
                        last_cloud=start
                    else:
                        video_meta={}
                        if meta['kind']=='jpeg':
                            codec,encoded,backend='jpg',payload,'camera-mjpeg-passthrough'
                            result=None
                            if node.video_codec in ('h264','h265'):
                                pixels=cv2.imdecode(np.frombuffer(payload,np.uint8),cv2.IMREAD_COLOR)
                                if pixels is not None:result=encode_video(pixels,'bgr8',True)
                            if result:codec,encoded,backend,video_meta=result
                            else:encoder.counts['passthrough']+=1
                        else:
                            msg=SimpleNamespace(**meta,data=payload)
                            data=image_array(msg);result=encode_video(data,meta['encoding'])
                            if result:codec,encoded,backend,video_meta=result
                            else:codec,encoded,backend=encoder.encode(data,meta['encoding'])
                        bundle.append(packet(dict(common,type='image',encoding=meta['encoding'],codec=codec,encoder=backend,
                            width=meta['width'],height=meta['height'],**video_meta),encoded))
                    last_sent['native:'+source]=meta['seq']
            for name,(seq,received,msg) in latest.items():
                kind='sensor_msgs/msg/PointCloud2' if name.endswith('/points') else 'sensor_msgs/msg/Image'
                if not node.wants(name,kind): continue
                if last_sent.get(name)==seq or start-received>2.: continue
                if name.endswith("/points"):
                    if start-last_cloud<.2: continue
                    data=cloud_array(msg,args.cloud_points)
                    bundle.append(packet({"type":"cloud","topic":name,"seq":seq,"stamp":stamp(msg),
                        "frame":msg.header.frame_id,"shape":list(data.shape),"codec":"f32-zlib",
                        "source_points":msg.width*msg.height},zlib.compress(data.tobytes(),1)))
                    last_cloud=start
                elif hasattr(msg,"encoding"):
                    data=image_array(msg)
                    result=encode_video(data,msg.encoding);video_meta={}
                    if result:codec,encoded,backend,video_meta=result
                    else:codec,encoded,backend=encoder.encode(data,msg.encoding)
                    bundle.append(packet({"type":"image","topic":name,"seq":seq,"stamp":stamp(msg),
                        "frame":msg.header.frame_id,"encoding":msg.encoding,"codec":codec,"encoder":backend,
                        "width":msg.width,"height":msg.height,**video_meta},encoded))
                last_sent[name]=seq
            if start-last_state>=.2:
                state=node.state();state["preview_bundles_dropped"]=dropped
                state['preview']['encoder']=encoder.status()
                state['preview']['video']=video.status()
                state['preview']['effective_fps']=budget.rate
                state['preview']['bandwidth_budget_mib_s']=budget.bytes_per_second/1024**2
                state['preview']['rate_reductions']=budget.reductions
                bundle.append(json_packet("state",state));last_state=start
            if bundle:
                backlogged=outgoing.full()
                if backlogged:
                    video.request_keyframe()
                    try: outgoing.get_nowait();dropped+=1
                    except queue.Empty: pass
                payload=b"".join(bundle)
                budget.observe(len(payload),write_seconds,backlogged)
                outgoing.put_nowait(payload)
            stop.wait(max(0.,1/budget.rate-(time.monotonic()-start)))
    finally:
        video.close()
        encoder.close()
        stop.set();executor.shutdown(timeout_sec=3.)
        if node.native: node.native.close()
        node.destroy_node();rclpy.shutdown()

if __name__=="__main__": main()
