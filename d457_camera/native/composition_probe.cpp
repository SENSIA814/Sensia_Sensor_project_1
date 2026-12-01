// Hardware-free integration test publisher for the composed subscription path.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <chrono>
#include <iostream>
namespace s600_preview {rclcpp::Node::SharedPtr make_component(const rclcpp::NodeOptions&);}
int main() {
    rclcpp::init(0,nullptr);
    rclcpp::NodeOptions opts;opts.use_intra_process_comms(true);
    opts.parameter_overrides({rclcpp::Parameter("camera_alias","composition_probe")});
    auto component=s600_preview::make_component(opts);
    auto source=std::make_shared<rclcpp::Node>("composition_probe_source",opts);
    auto pub=source->create_publisher<sensor_msgs::msg::Image>("/camera/composition_probe/depth/image_rect_raw",rclcpp::SensorDataQoS());
    uint64_t count=0;
    auto timer=source->create_wall_timer(std::chrono::milliseconds(10),[&]{
        auto msg=std::make_unique<sensor_msgs::msg::Image>();msg->header.stamp=source->now();msg->header.frame_id="probe_optical";
        msg->width=2;msg->height=2;msg->step=4;msg->encoding="16UC1";msg->data={232,3,208,7,184,11,160,15};
        pub->publish(std::move(msg));++count;
    });
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(component);executor.add_node(source);
    auto end=std::chrono::steady_clock::now()+std::chrono::seconds(30);
    std::cout<<"ready"<<std::endl;
    while(rclcpp::ok()&&std::chrono::steady_clock::now()<end){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    executor.remove_node(component);executor.remove_node(source);component.reset();source.reset();rclcpp::shutdown();
}
