#include "Mocap.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

// #include <chrono>
#include <iostream>
#include <memory>
// #include <thread>
#include <unordered_map>

// using namespace std::chrono_literals;

// consts ----------------------------------------------------------------------
constexpr const char* kNodeName = "multi_body_tracker";

constexpr const char* kMocapFrameName = "mocap_frame";

// The IPs are fixed for Optitrack in the "bunker" lab in Poznan.
constexpr const char* kLocalAddress  = "192.168.1.54";
constexpr const char* kServerAddress = "192.168.1.2";

// node ------------------------------------------------------------------------
class MultiBodyTrackerNode : public rclcpp::Node {
    Mocap _mocap;

    std::unique_ptr<tf2_ros::TransformBroadcaster> _tf_broadcaster;

    std::unordered_map<
        int, std::shared_ptr<rclcpp::Publisher<geometry_msgs::msg::PoseStamped>>
    > _pose_publishers;

public:
    MultiBodyTrackerNode()
    : rclcpp::Node(kNodeName)
    , _mocap(kLocalAddress, kServerAddress)
    {
        _tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    void spinMocap()
    {
        auto poses = _mocap.getLatestPoses();
        auto stamp = this->now();
        for(auto& pose : poses) {
            // Publish pose
            geometry_msgs::msg::PoseStamped pose_msg;
            pose_msg.header.frame_id = kMocapFrameName;
            pose_msg.header.stamp = stamp;

            pose_msg.pose.position.x = pose.t.x();
            pose_msg.pose.position.y = pose.t.y();
            pose_msg.pose.position.z = pose.t.z();

            pose_msg.pose.orientation.x = pose.r.x();
            pose_msg.pose.orientation.y = pose.r.y();
            pose_msg.pose.orientation.z = pose.r.z();
            pose_msg.pose.orientation.w = pose.r.w();

            auto publisher = _pose_publishers.find(pose.id);
            if(publisher == _pose_publishers.end()) {
                std::tie(publisher, std::ignore) = _pose_publishers.emplace(
                    pose.id,
                    this->create_publisher<geometry_msgs::msg::PoseStamped>(
                        "/mocap/body_" + std::to_string(pose.id), 10)
                );
            }
            publisher->second->publish(pose_msg);

            // Publish tf
            geometry_msgs::msg::TransformStamped T;

            T.header.frame_id = kMocapFrameName;
            T.header.stamp = stamp;
            T.child_frame_id = "body_" + std::to_string(pose.id);

            T.transform.translation.x = pose.t.x();
            T.transform.translation.y = pose.t.y();
            T.transform.translation.z = pose.t.z();

            T.transform.rotation.x = pose.r.x();
            T.transform.rotation.y = pose.r.y();
            T.transform.rotation.z = pose.r.z();
            T.transform.rotation.w = pose.r.w();

            _tf_broadcaster->sendTransform(T);
        }
    }
};

// main ------------------------------------------------------------------------
int main(int argc, const char *argv[]) 
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<MultiBodyTrackerNode>();

    while(rclcpp::ok()) {
        node->spinMocap(); 
    }

    rclcpp::shutdown();
}
