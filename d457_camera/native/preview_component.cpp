// A bounded, local sampling endpoint composed with one RealSense driver.
// Hardware access remains exclusively in the official RealSense component.
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <nlohmann/json.hpp>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/stat.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <poll.h>
#include <atomic>
#include <cerrno>
#include <cstring>
#include <mutex>
#include <regex>
#include <thread>
#include <vector>
#include <set>
void* preview_open_attached(rclcpp::Node*);
extern "C" {
void preview_close(void*);
const char* preview_error();
int preview_subscribe(void*,const char*,int);
const char* preview_stats(void*);
void* preview_take(void*,const char*,uint64_t,size_t,int);
const void* preview_data(void*);
size_t preview_size(void*);
void preview_free(void*);
}
namespace s600_preview {
using Json=nlohmann::json;
static bool transfer(int fd,void* ptr,size_t n,bool write) {
    char* p=static_cast<char*>(ptr);
    while(n){ssize_t got=write?send(fd,p,n,MSG_NOSIGNAL):recv(fd,p,n,0);
        if(got<0 && errno==EINTR)continue;if(got<=0)return false;p+=got;n-=got;}
    return true;
}
static bool response(int fd,const void* ptr,uint32_t size) {
    return transfer(fd,&size,4,true)&&transfer(fd,const_cast<void*>(ptr),size,true);
}
static bool json_response(int fd,const Json& value) {
    auto s=value.dump();uint32_t len=s.size();std::vector<char> data(4+s.size());
    std::memcpy(data.data(),&len,4);std::memcpy(data.data()+4,s.data(),s.size());
    return response(fd,data.data(),data.size());
}
class Server {
    rclcpp::Node* node_;
    std::string path_,prefix_;
    int listener_=-1;
    std::atomic<bool> stop_{false};
    std::thread accept_;
    std::mutex mutex_;
    std::set<int> clients_;
    struct Job {std::thread thread;std::shared_ptr<std::atomic<bool>> done;};
    std::vector<Job> jobs_;
    void serve(int fd) {
        setpriority(PRIO_PROCESS,syscall(SYS_gettid),5);
        void* receiver=preview_open_attached(node_);
        while(!stop_) {
            uint32_t len=0;
            if(!transfer(fd,&len,4,false)||!len||len>16384)break;
            std::string raw(len,'\0');if(!transfer(fd,raw.data(),len,false))break;
            try {
                auto cmd=Json::parse(raw);std::string op=cmd.at("op");
                if(op=="hello") {if(!json_response(fd,{{"backend","ros2-intra-process"},{"pid",getpid()},{"prefix",prefix_}}))break;continue;}
                if(op=="stats") {const char* s=preview_stats(receiver);if(!s)throw std::runtime_error(preview_error());
                    if(!json_response(fd,{{"stats",Json::parse(s)}}))break;continue;}
                std::string topic=cmd.at("topic");
                if(topic.rfind(prefix_,0)!=0)throw std::runtime_error("Cross-camera topic rejected");
                if(op=="subscribe") {
                    if(preview_subscribe(receiver,topic.c_str(),cmd.at("kind")))throw std::runtime_error(preview_error());
                    if(!json_response(fd,{{"ok",true}}))break;
                } else if(op=="take") {
                    void* result=preview_take(receiver,topic.c_str(),cmd.value("after",uint64_t(0)),cmd.value("limit",18000),0);
                    if(!result) {
                        if(std::strlen(preview_error()))throw std::runtime_error(preview_error());
                        if(!json_response(fd,{{"empty",true}}))break;
                    } else {
                        bool ok=response(fd,preview_data(result),preview_size(result));preview_free(result);if(!ok)break;
                    }
                } else throw std::runtime_error("Unknown preview operation");
            }catch(const std::exception& e){if(!json_response(fd,{{"rpc_error",e.what()}}))break;}
        }
        preview_close(receiver);
        {std::lock_guard<std::mutex> lock(mutex_);clients_.erase(fd);close(fd);}
    }
public:
    Server(rclcpp::Node* node,const std::string& alias):node_(node),prefix_("/camera/"+alias+"/") {
        if(!std::regex_match(alias,std::regex("[a-z][a-z0-9_]{0,63}")))throw std::runtime_error("Invalid camera alias");
        std::string dir="/tmp/s600-preview-"+std::to_string(getuid());
        if(mkdir(dir.c_str(),0700)<0 && errno!=EEXIST)throw std::runtime_error("Cannot create preview socket directory");
        struct stat st{};
        if(lstat(dir.c_str(),&st)||!S_ISDIR(st.st_mode)||st.st_uid!=getuid()||(st.st_mode&0077))throw std::runtime_error("Unsafe preview socket directory");
        path_=dir+"/"+alias+".sock";
        sockaddr_un addr{};addr.sun_family=AF_UNIX;
        if(path_.size()>=sizeof(addr.sun_path))throw std::runtime_error("Socket path too long");
        std::strcpy(addr.sun_path,path_.c_str());
        if(!lstat(path_.c_str(),&st)) {
            if(!S_ISSOCK(st.st_mode)||st.st_uid!=getuid())throw std::runtime_error("Unsafe existing preview endpoint");
            int check=socket(AF_UNIX,SOCK_STREAM|SOCK_CLOEXEC,0);int alive=connect(check,reinterpret_cast<sockaddr*>(&addr),sizeof(addr));close(check);
            if(!alive)throw std::runtime_error("Preview endpoint already active");
            if(unlink(path_.c_str()))throw std::runtime_error("Cannot clear stale preview endpoint");
        }
        listener_=socket(AF_UNIX,SOCK_STREAM|SOCK_CLOEXEC,0);
        if(listener_<0)throw std::runtime_error("Cannot create preview listener");
        if(bind(listener_,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))||chmod(path_.c_str(),0600)||listen(listener_,4)) {
            close(listener_);listener_=-1;unlink(path_.c_str());throw std::runtime_error("Cannot bind preview endpoint");
        }
        accept_=std::thread([this]{
            while(!stop_) {
                for(auto it=jobs_.begin();it!=jobs_.end();) {if(*it->done){it->thread.join();it=jobs_.erase(it);}else ++it;}
                pollfd p{listener_,POLLIN,0};if(poll(&p,1,200)<=0)continue;
                int fd=accept4(listener_,nullptr,nullptr,SOCK_CLOEXEC);if(fd<0)continue;
                timeval timeout{3,0};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&timeout,sizeof(timeout));
                std::lock_guard<std::mutex> lock(mutex_);
                ucred cred{};socklen_t n=sizeof(cred);
                if(clients_.size()>=4||getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&cred,&n)||cred.uid!=getuid()){close(fd);continue;}
                clients_.insert(fd);auto done=std::make_shared<std::atomic<bool>>(false);
                jobs_.push_back({std::thread([this,fd,done]{try{serve(fd);}catch(...){std::lock_guard<std::mutex> lock(mutex_);clients_.erase(fd);close(fd);}*done=true;}),done});
            }
        });
    }
    ~Server() {
        stop_=true;shutdown(listener_,SHUT_RDWR);if(accept_.joinable())accept_.join();
        {std::lock_guard<std::mutex> lock(mutex_);for(int fd:clients_)shutdown(fd,SHUT_RDWR);}
        for(auto& job:jobs_)if(job.thread.joinable())job.thread.join();
        close(listener_);unlink(path_.c_str());
    }
};
class PreviewComponent:public rclcpp::Node {
    std::unique_ptr<Server> server_;
public:
    explicit PreviewComponent(const rclcpp::NodeOptions& options):Node("s600_preview",options) {
        const auto alias=declare_parameter<std::string>("camera_alias","");
        server_=std::make_unique<Server>(this,alias);
        RCLCPP_INFO(get_logger(),"Bounded preview sampling ready for %s; intra-process=%s",alias.c_str(),options.use_intra_process_comms()?"true":"false");
    }
};
rclcpp::Node::SharedPtr make_component(const rclcpp::NodeOptions& options) {
    return std::make_shared<PreviewComponent>(options);
}
}
RCLCPP_COMPONENTS_REGISTER_NODE(s600_preview::PreviewComponent)
