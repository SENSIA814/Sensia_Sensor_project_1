// Full-rate ROS reception stays in C++. Python only takes a sampled snapshot.
// This component is subscription-only: it never opens sensor hardware.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <thread>
#include <vector>
#include <unistd.h>
using Json = nlohmann::json;
using Image = sensor_msgs::msg::Image;
using Jpeg = sensor_msgs::msg::CompressedImage;
using Cloud = sensor_msgs::msg::PointCloud2;
static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
static thread_local std::string error;
struct Entry {
    std::mutex mutex;
    rclcpp::SubscriptionBase::SharedPtr sub;
    Image::ConstSharedPtr image;
    Jpeg::ConstSharedPtr jpeg;
    Cloud::ConstSharedPtr cloud;
    uint64_t count=0;
    uint64_t intra_count=0;
    std::deque<double> times;
    template<class M> void receive(std::shared_ptr<const M> msg,bool intra=false) {
        std::lock_guard<std::mutex> lock(mutex);
        if constexpr(std::is_same_v<M,Image>) image=std::move(msg);
        if constexpr(std::is_same_v<M,Jpeg>) jpeg=std::move(msg);
        if constexpr(std::is_same_v<M,Cloud>) cloud=std::move(msg);
        ++count; if(intra)++intra_count; times.push_back(now());
        while(times.size()>1500 || (times.size()>1 && times.back()-times.front()>2)) times.pop_front();
    }
};
struct Receiver {
    rclcpp::Context::SharedPtr context;
    rclcpp::Node::SharedPtr node;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
    std::thread thread;
    std::map<std::string,std::shared_ptr<Entry>> entries;
    std::map<std::string,uint64_t> counts,intra_counts;
    std::mutex error_mutex;
    std::string thread_error,stats;
    explicit Receiver(rclcpp::Node::SharedPtr attached):node(std::move(attached)) {}
    Receiver() {
        context=std::make_shared<rclcpp::Context>(); context->init(0,nullptr);
        rclcpp::NodeOptions options; options.context(context).enable_rosout(false).use_global_arguments(false);
        node=std::make_shared<rclcpp::Node>("preview_native_"+std::to_string(getpid()),options);
        rclcpp::ExecutorOptions eo; eo.context=context;
        executor=std::make_shared<rclcpp::executors::SingleThreadedExecutor>(eo);
        executor->add_node(node);
        thread=std::thread([this] { try { executor->spin(); } catch(const std::exception& e) {
            std::lock_guard<std::mutex> lock(error_mutex); thread_error=e.what();
        }});
    }
    ~Receiver() { if(executor)executor->cancel(); if(thread.joinable())thread.join(); entries.clear(); node.reset(); if(context)context->shutdown("preview closed"); }
    template<class M> void add(const std::string& topic, std::shared_ptr<Entry> entry) {
        std::weak_ptr<Entry> weak=entry;
        entry->sub=node->create_subscription<M>(topic,rclcpp::SensorDataQoS().keep_last(2),
            [weak](typename M::ConstSharedPtr msg,const rclcpp::MessageInfo& info) {
                if(auto e=weak.lock())e->receive<M>(std::move(msg),info.get_rmw_message_info().from_intra_process);
            });
    }
};
struct Result { std::vector<uint8_t> data; };
template<class T> static T scalar(const uint8_t* p,bool big) {
    uint8_t bytes[sizeof(T)];
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    bool swap=big;
#else
    bool swap=!big;
#endif
    for(size_t i=0;i<sizeof(T);++i)bytes[i]=p[swap?sizeof(T)-1-i:i];
    T value; std::memcpy(&value,bytes,sizeof(T)); return value;
}
static size_t field_size(uint8_t type) { const size_t sizes[]={0,1,1,2,2,4,4,4,8}; return type<9?sizes[type]:0; }
static double number(const uint8_t* p,uint8_t type,bool big) {
    switch(type) {
        case 1:return scalar<int8_t>(p,big); case 2:return scalar<uint8_t>(p,big);
        case 3:return scalar<int16_t>(p,big); case 4:return scalar<uint16_t>(p,big);
        case 5:return scalar<int32_t>(p,big); case 6:return scalar<uint32_t>(p,big);
        case 7:return scalar<float>(p,big); case 8:return scalar<double>(p,big);
        default:throw std::runtime_error("Unsupported point field type");
    }
}
static std::vector<float> points(const Cloud& msg,size_t limit,bool lidar) {
    // The installed RealSense NEON producer leaves row_step at the original
    // organized width after compacting to a single row. The final row's
    // trailing padding is never accessed and need not exist in data.
    uint64_t needed=(msg.height && msg.width)?uint64_t(msg.height-1)*msg.row_step+uint64_t(msg.width)*msg.point_step:0;
    if(!limit || limit>100000 || !msg.point_step || msg.row_step<uint64_t(msg.width)*msg.point_step ||
       msg.data.size()<needed)throw std::runtime_error("Invalid cloud layout/limit");
    std::map<std::string,sensor_msgs::msg::PointField> fields;
    for(const auto& f:msg.fields) {
        if(!f.count || !field_size(f.datatype) || uint64_t(f.offset)+field_size(f.datatype)*f.count>msg.point_step)
            throw std::runtime_error("Invalid point field bounds");
        fields[f.name]=f;
    }
    for(auto name:{"x","y","z"})if(!fields.count(name))throw std::runtime_error("Missing XYZ");
    if(lidar && !fields.count("intensity"))throw std::runtime_error("Missing intensity");
    auto rgb=fields.find("rgb"); if(rgb==fields.end())rgb=fields.find("rgba");
    if(!lidar && rgb!=fields.end() && field_size(rgb->second.datatype)!=4)throw std::runtime_error("Invalid packed RGB");
    size_t total=size_t(msg.width)*msg.height, stride=std::max(size_t(1),(total+limit-1)/limit);
    std::vector<float> out; out.reserve(std::min(total,limit)*(lidar?4:6));
    for(size_t i=0;i<total;i+=stride) {
        const auto* p=msg.data.data()+(i/msg.width)*msg.row_step+(i%msg.width)*msg.point_step;
        auto get=[&](const char* n) { const auto& f=fields.at(n); return float(number(p+f.offset,f.datatype,msg.is_bigendian)); };
        float x=get("x"),y=get("y"),z=get("z");
        if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)||(!lidar&&z<=0))continue;
        if(lidar) { float intensity=get("intensity"); if(!std::isfinite(intensity))continue;
            out.insert(out.end(),{x,y,z,intensity});
        } else {
            uint32_t color=rgb==fields.end()?0x46bee6:scalar<uint32_t>(p+rgb->second.offset,msg.is_bigendian);
            out.insert(out.end(),{x,y,z,float((color>>16)&255),float((color>>8)&255),float(color&255)});
        }
    }
    return out;
}
static std::pair<int,int> jpeg_size(const std::vector<uint8_t>& d) {
    if(d.size()<4 || d[0]!=255 || d[1]!=216)throw std::runtime_error("Invalid JPEG SOI");
    size_t i=2;
    while(i+3<d.size()) {
        if(d[i++]!=255)throw std::runtime_error("Invalid JPEG marker");
        while(i<d.size() && d[i]==255)++i;
        if(i>=d.size())break;
        int marker=d[i++]; if(marker==0xd9||marker==0xda)break;
        if(marker==1 || (marker>=0xd0 && marker<=0xd7))continue;
        if(i+2>d.size())break;
        size_t n=(d[i]<<8)|d[i+1]; if(n<2 || i+n>d.size())break;
        if(marker>=0xc0 && marker<=0xc3 && n>=8)return {(d[i+5]<<8)|d[i+6],(d[i+3]<<8)|d[i+4]};
        i+=n;
    }
    throw std::runtime_error("JPEG dimensions unavailable");
}
static void header(Json& h,const std_msgs::msg::Header& source) {
    h["stamp_ns"]=int64_t(source.stamp.sec)*1000000000+source.stamp.nanosec; h["frame"]=source.frame_id;
}
// Only called by the component, whose lifetime encloses every connection.
// A non-owning shared_ptr avoids a component -> server -> node ownership cycle.
void* preview_open_attached(rclcpp::Node* node) {
    return new Receiver(std::shared_ptr<rclcpp::Node>(node,[](rclcpp::Node*){}));
}
extern "C" {
const char* preview_error() {return error.c_str();}
void* preview_open() {try {return new Receiver();}catch(const std::exception& e){error=e.what();return nullptr;}}
void preview_close(void* ptr) {delete static_cast<Receiver*>(ptr);}
int preview_subscribe(void* ptr,const char* topic,int kind) {
    try {auto& r=*static_cast<Receiver*>(ptr);
        auto old=r.entries.find(topic);
        if(old!=r.entries.end()) {std::lock_guard<std::mutex> lock(old->second->mutex);
            r.counts[topic]=old->second->count;r.intra_counts[topic]=old->second->intra_count;}
        r.entries.erase(topic);
        if(!kind)return 0;
        if(r.entries.size()>=64)throw std::runtime_error("Too many preview topics");
        auto entry=std::make_shared<Entry>();
        entry->count=r.counts[topic];
        entry->intra_count=r.intra_counts[topic];
        if(kind==1)r.add<Image>(topic,entry); else if(kind==2)r.add<Cloud>(topic,entry); else if(kind==3)r.add<Jpeg>(topic,entry);
        else throw std::runtime_error("Unknown topic kind");
        r.entries[topic]=entry;return 0;
    }catch(const std::exception& e){error=e.what();return -1;}
}
const char* preview_stats(void* ptr) {
    try {auto& r=*static_cast<Receiver*>(ptr); Json stats=Json::object();double t=now();
        {std::lock_guard<std::mutex> lock(r.error_mutex); if(!r.thread_error.empty())throw std::runtime_error(r.thread_error);}
        for(auto& [name,e]:r.entries){std::lock_guard<std::mutex> lock(e->mutex);
            if(e->times.empty())continue;
            size_t i=0;while(i<e->times.size() && t-e->times[i]>=2)++i;
            double hz=e->times.size()-i>1?(e->times.size()-i-1)/(e->times.back()-e->times[i]):0.;
            stats[name]={{"hz",hz},{"count",e->count},{"age",t-e->times.back()},
                         {"intra_process_count",e->intra_count}};
        }r.stats=stats.dump();return r.stats.c_str();
    }catch(const std::exception& e){error=e.what();return nullptr;}
}
void* preview_take(void* ptr,const char* topic,uint64_t after,size_t limit,int lidar) {
    try {error.clear();auto& r=*static_cast<Receiver*>(ptr);auto found=r.entries.find(topic);if(found==r.entries.end())return nullptr;
        auto e=found->second; Image::ConstSharedPtr image;Cloud::ConstSharedPtr cloud;Jpeg::ConstSharedPtr jpeg;Json h;
        {std::lock_guard<std::mutex> lock(e->mutex);if(e->count<=after)return nullptr;
            h={{"seq",e->count},{"received",e->times.back()}};image=e->image;cloud=e->cloud;jpeg=e->jpeg;}
        std::vector<uint8_t> payload;
        if(image) {header(h,image->header);h["kind"]="image";h["width"]=image->width;h["height"]=image->height;
            h["step"]=image->step;h["encoding"]=image->encoding;h["is_bigendian"]=image->is_bigendian;
            if(image->data.size()>16*1024*1024)throw std::runtime_error("Image exceeds preview limit");
            payload=image->data;
        } else if(jpeg) {header(h,jpeg->header);auto [w,ht]=jpeg_size(jpeg->data);h["kind"]="jpeg";h["width"]=w;h["height"]=ht;
            h["encoding"]="rgb8";if(jpeg->data.size()>16*1024*1024)throw std::runtime_error("JPEG exceeds limit");payload=jpeg->data;
        } else if(cloud) {header(h,cloud->header);h["kind"]="cloud";h["source_points"]=uint64_t(cloud->width)*cloud->height;
            auto p=points(*cloud,limit,lidar);h["shape"]={p.size()/(lidar?4:6),lidar?4:6};
            payload.resize(p.size()*4);std::memcpy(payload.data(),p.data(),payload.size());
        } else return nullptr;
        auto text=h.dump();auto result=std::make_unique<Result>();uint32_t length=text.size();
        result->data.resize(4+text.size()+payload.size());std::memcpy(result->data.data(),&length,4);
        std::memcpy(result->data.data()+4,text.data(),text.size());std::memcpy(result->data.data()+4+text.size(),payload.data(),payload.size());
        return result.release();
    }catch(const std::exception& e){error=e.what();return nullptr;}
}
const void* preview_data(void* ptr) {return static_cast<Result*>(ptr)->data.data();}
size_t preview_size(void* ptr) {return static_cast<Result*>(ptr)->data.size();}
void preview_free(void* ptr) {delete static_cast<Result*>(ptr);}
}
