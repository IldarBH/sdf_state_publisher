#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <sdf/sdf.hh>

#include <memory>
#include <map>
#include <string>
#include <iostream>
#include <filesystem>

static inline geometry_msgs::msg::TransformStamped create_message(
  const std::string& parent_frame, 
  const std::string& this_frame, 
  const gz::math::Pose3d& pose,
  const rclcpp::Time& stamp)
{
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = parent_frame;
  msg.child_frame_id = this_frame;
  msg.transform.translation.x = pose.Pos().X();
  msg.transform.translation.y = pose.Pos().Y();
  msg.transform.translation.z = pose.Pos().Z();
  msg.transform.rotation.x = pose.Rot().X();
  msg.transform.rotation.y = pose.Rot().Y();
  msg.transform.rotation.z = pose.Rot().Z();
  msg.transform.rotation.w = pose.Rot().W();
  return msg;
}

class SDFStatePublisher : public rclcpp::Node
{
public:
  SDFStatePublisher() : Node("sdf_state_publisher")
  {
    static_broadcaster_ptr_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    dynamic_broadcaster_ptr_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    this->declare_parameter<std::string>("sdf", "model.sdf");
  }

  void publish()
  {
    const std::string sdf_filename = this->get_parameter("sdf").as_string();
    RCLCPP_DEBUG(get_logger(), "SDF filename: %s", sdf_filename.c_str());

    sdf::Root root;
    const auto errors = root.Load(sdf_filename);
    if (!errors.empty()) {
      RCLCPP_ERROR(get_logger(), "Failed to read SDF file: %s.", sdf_filename.c_str());
      for (const auto& error : errors) {
        RCLCPP_ERROR(get_logger(), error.Message().c_str());
      }
      return;
    }
    RCLCPP_INFO(get_logger(), "Successfully loaded SDF file: %s", sdf_filename.c_str());

    const sdf::Model* model_sdf = root.Model();
    if (!model_sdf) {
      RCLCPP_ERROR(get_logger(), "No model found in SDF file: %s", sdf_filename.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "Successfully loaded SDF model: %s", model_sdf->Name().c_str());

    extract_joints_(model_sdf);
    extract_frames_(model_sdf);
    publish_transforms_();
  }
private:
  void extract_joints_(const sdf::Model* model_sdf)
  {
    for (size_t i = 0; i < model_sdf->JointCount(); ++i) {
      const sdf::Joint* joint_sdf = model_sdf->JointByIndex(i);
      if (!joint_sdf) {
        RCLCPP_WARN(get_logger(), "Failed to get joint at index %zu", i);
        continue;
      }
      const auto parent_frame = joint_sdf->ParentName();
      const auto child_frame = joint_sdf->ChildName();
      const auto child_link = model_sdf->LinkByName(child_frame);
      const auto child_pose = child_link->RawPose();
      const auto msg = create_message(parent_frame, child_frame, child_pose, this->get_clock()->now());
      if (joint_sdf->Type() == sdf::JointType::FIXED) {
        static_transforms_.push_back(msg);
        RCLCPP_DEBUG(get_logger(), "Extracted fixed joint: parent=%s, child=%s", parent_frame.c_str(), child_frame.c_str());
      } else {
        dynamic_transforms_.push_back(msg);
        RCLCPP_DEBUG(get_logger(), "Extracted dynamic joint: parent=%s, child=%s", parent_frame.c_str(), child_frame.c_str());
      }
    }
  }

  void extract_frames_(const sdf::Model* model_sdf)
  {
    for (size_t i = 0; i < model_sdf->FrameCount(); ++i) {
      const sdf::Frame* frame_sdf = model_sdf->FrameByIndex(i);
      if (!frame_sdf) {
        RCLCPP_WARN(get_logger(), "Failed to get frame at index %zu", i);
        continue;
      }
      const auto parent_frame = frame_sdf->AttachedTo();
      const auto child_frame = frame_sdf->Name();
      const auto pose = frame_sdf->RawPose();
      const auto msg = create_message(parent_frame, child_frame, pose, this->get_clock()->now());
      static_transforms_.push_back(msg);
      RCLCPP_DEBUG(get_logger(), "Extracted frame: parent=%s, child=%s", parent_frame.c_str(), child_frame.c_str());
    }
  }

  void publish_transforms_()
  {
    if (!static_transforms_.empty()) {
      static_broadcaster_ptr_->sendTransform(static_transforms_);
      RCLCPP_INFO(get_logger(), "Published %zu static transforms", static_transforms_.size());
    }
    if (!dynamic_transforms_.empty()) {
      dynamic_broadcaster_ptr_->sendTransform(dynamic_transforms_);
      RCLCPP_INFO(get_logger(), "Published %zu dynamic transforms", dynamic_transforms_.size());
    }
  }

private:
  std::vector<geometry_msgs::msg::TransformStamped> static_transforms_;
  std::vector<geometry_msgs::msg::TransformStamped> dynamic_transforms_;

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_ptr_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> dynamic_broadcaster_ptr_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SDFStatePublisher>();
  node->publish();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}