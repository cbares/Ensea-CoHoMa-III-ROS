// Position of the robot in the map, as a topic: /robot_pose (geometry_msgs/PoseStamped),
// TF frame_id (map) -> base_frame (base_footprint), at `rate` Hz.
//
// Used by the web page (rosbridge cannot follow /tf, too busy) and by explore. In C++
// because a Python TF listener decodes every /tf message (EKF, slam_toolbox, wheels:
// about 80 per second), which took a quarter of a core of the Pi per Python node.

#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class RobotPosePublisher : public rclcpp::Node
{
public:
  RobotPosePublisher()
  : Node("robot_pose_publisher")
  {
    frame_id_ = declare_parameter("frame_id", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    const double rate = declare_parameter("rate", 5.0);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>("/robot_pose", 1);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {publish();});
  }

private:
  void publish()
  {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform(frame_id_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;  // no map yet
    }
    geometry_msgs::msg::PoseStamped msg;
    msg.header = t.header;
    msg.pose.position.x = t.transform.translation.x;
    msg.pose.position.y = t.transform.translation.y;
    msg.pose.position.z = t.transform.translation.z;
    msg.pose.orientation = t.transform.rotation;
    publisher_->publish(msg);
  }

  std::string frame_id_;
  std::string base_frame_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotPosePublisher>());
  rclcpp::shutdown();
  return 0;
}
