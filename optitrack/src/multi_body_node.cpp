#include "Mocap.hpp"

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

#include <iostream>
#include <memory>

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

public:
    MultiBodyTrackerNode()
    : rclcpp::Node(kNodeName)
    , _mocap(kLocalAddress, kServerAddress)
    {
        _tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    void spinMocap()
    {
        for(auto& pose : _mocap.getLatestPoses()) {
            geometry_msgs::msg::TransformStamped T;

            T.header.frame_id = kMocapFrameName;
            T.header.stamp = this->now();  // FIXME: !!! What is pose.timestamp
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
