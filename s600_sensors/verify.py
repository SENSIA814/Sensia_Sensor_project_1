"""S600 read-only acceptance: two consumers, all camera clients, rates and units."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from .client import SensorSuite, N300Client
from .messages import diagnostic_level
from .installation import installed_cameras
from realsense_multi.streams import acquisition_rates, active_config


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=15.)
    parser.add_argument("--output", default="sensor_validation.json")
    parser.add_argument("--no-cameras", action="store_true")
    args = parser.parse_args()
    aliases = () if args.no_cameras else tuple(camera["alias"] for camera in installed_cameras())
    result = dict(checks={}, rates={}, cameras={})
    with SensorSuite(cameras=aliases) as suite:
        second = N300Client(selected=("imu_raw",))
        suite.executor.add_node(second)
        try:
            begin = time.monotonic()
            # Import/DDS discovery and the stationary ESKF initialization are
            # startup phases, not steady-state frequency. Wait for actual
            # readiness instead of assuming a fixed three-second startup.
            while time.monotonic()-begin < 15:
                suite.spin_once(.01)
                if time.monotonic()-begin >= 3 and all((suite.imu.fresh("imu_raw"),
                    suite.imu.fresh("imu"),suite.imu.fresh("diagnostics",2),
                    suite.imu.fresh("filter_diagnostics",2),suite.lidar.fresh("points"),
                    "sample" in suite.imu.latest and suite.imu.json().get("ready",False))):
                    break
            result["warmup_s"] = time.monotonic()-begin
            initial = {n.get_name(): dict(n.sequences) for n in [*suite.nodes, *suite.cameras.values(), second]}
            def counters(client, key):
                msg = client.latest.get(key)
                return {v.key:json.loads(v.value) for v in msg.status[0].values} if msg and msg.status else {}
            acquisition_before = counters(suite.imu, "diagnostics")
            filter_before = counters(suite.imu, "filter_diagnostics")
            begin = time.monotonic()
            while time.monotonic()-begin < args.seconds:
                suite.spin_once(.01)
            elapsed = time.monotonic()-begin
            checks = result["checks"]
            for name, client in (("n300", suite.imu), ("mid360", suite.lidar), ("second_n300", second)):
                result["rates"][name] = {k: (v-initial[client.get_name()].get(k, 0))/elapsed for k,v in client.sequences.items()}
            for name, client, key, low, high in (("n300", suite.imu, "imu_raw", 475, 525),
                ("n300", suite.imu, "imu", 475, 525), ("n300", suite.imu, "raw", 475, 525),
                ("mid360", suite.lidar, "points", 7, 12), ("mid360", suite.lidar, "imu", 160, 230),
                ("second_n300", second, "imu_raw", 475, 525)):
                checks[name+"_"+key+"_rate"] = low < result["rates"][name].get(key, 0) < high and client.fresh(key)
            if "imu_raw" in suite.imu.latest:
                msg = suite.imu.latest["imu_raw"]
                checks["n300_raw_orientation_absent"] = msg.orientation_covariance[0] == -1.
                checks["n300_frame_rfu"] = msg.header.frame_id == "n300_link_rfu"
                result["n300_acceleration_norm_m_s2"] = float(np.linalg.norm([msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z]))
            if "sample" in suite.imu.latest:
                result["n300_sample"] = suite.imu.json()
                checks["n300_eskf_ready"] = bool(result["n300_sample"].get("ready"))
            else:
                checks["n300_eskf_ready"] = False
            if "filter_diagnostics" in suite.imu.latest:
                rows = suite.imu.latest["filter_diagnostics"].status
                result["n300_filter_diagnostics"] = [dict(level=diagnostic_level(s.level),message=s.message,
                    values={v.key:v.value for v in s.values}) for s in rows]
                checks["n300_filter_diagnostics_live"] = suite.imu.fresh("filter_diagnostics",2.) and all(diagnostic_level(s.level)<2 for s in rows)
            else:
                checks["n300_filter_diagnostics_live"] = False
            if "points" in suite.lidar.latest:
                cloud = suite.lidar.latest["points"]
                points = suite.lidar.points()
                result["mid360"] = dict(points=len(points), fields=list(points.dtype.names), point_step=cloud.point_step,
                                        frame=cloud.header.frame_id, below_zero_z=int(np.sum(points["z"] < 0)))
                checks["mid360_full_fields"] = all(k in points.dtype.names for k in ("x","y","z","intensity","tag","offset_time","time","timestamp"))
                checks["mid360_layout"] = cloud.point_step == 40 and len(cloud.data) == cloud.row_step*cloud.height
                checks["mid360_points_finite"] = len(points)>100 and all(np.isfinite(points[k]).all() for k in ("x","y","z","time","timestamp"))
            else:
                checks["mid360_full_fields"] = False
            for name, client in (("n300", suite.imu), ("mid360", suite.lidar)):
                if "diagnostics" in client.latest:
                    rows = client.latest["diagnostics"].status
                    result[name+"_diagnostics"] = [dict(level=diagnostic_level(s.level), message=s.message,
                        values={v.key:v.value for v in s.values}) for s in rows]
                    checks[name+"_diagnostics_live"] = client.fresh("diagnostics", 2.) and all(diagnostic_level(s.level) < 2 for s in rows)
                else:
                    checks[name+"_diagnostics_live"] = False
            for label, before, after, keys in (
                ("acquisition", acquisition_before, counters(suite.imu,"diagnostics"), ("queue_drops","stale_drops")),
                ("filter", filter_before, counters(suite.imu,"filter_diagnostics"), ("stale_drops","missing_input_samples"))):
                delta = {k:after.get(k,0)-before.get(k,0) for k in keys}
                result["n300_"+label+"_counter_deltas"] = delta
                checks["n300_"+label+"_no_new_drops"] = bool(before and after) and all(v == 0 for v in delta.values())
            for alias, client in suite.cameras.items():
                expected_rates = acquisition_rates(client.camera, active_config(client.camera))
                image_key = "color/image_raw" if "color/image_raw" in expected_rates else "depth/image_rect_raw"
                rate = (client.sequences.get(image_key, 0)-initial[client.get_name()].get(image_key, 0))/elapsed
                expected = expected_rates.get(image_key)
                row = dict(hz=rate, expected_hz=expected, topic=image_key, serial=client.camera["serial"],
                           backend=client.camera.get("backend", "realsense"), sequences=dict(client.sequences))
                if expected and image_key in client.latest:
                    image = client.image(image_key)
                    row.update(shape=list(image.shape), dtype=str(image.dtype), frame=client.latest[image_key].header.frame_id)
                    checks[alias] = (rate >= .70 * expected and client.fresh(image_key, max_age=max(.5, 2.5 / expected))
                                     and row["frame"].startswith(alias+"_"))
                else:
                    checks[alias] = False
                result["cameras"][alias] = row
            result["duration_s"] = elapsed
            result["checks"] = {k: bool(v) for k,v in checks.items()}
            result["passed"] = all(checks.values())
        finally:
            suite.executor.remove_node(second)
            second.destroy_node()
    Path(args.output).write_text(json.dumps(result, ensure_ascii=False, indent=2))
    print(json.dumps({k:v for k,v in result.items() if k not in ("n300_sample", "cameras")}, ensure_ascii=False, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
