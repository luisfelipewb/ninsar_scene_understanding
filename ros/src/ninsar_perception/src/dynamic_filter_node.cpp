// dynamic_filter: keeps dynamic classes out of the voxel map.
//
//   semantic_cloud (semantic_cloud_adapter, all classes)
//     -> drop the points of dynamic_classes -> cloud_in (the Voxeland server)
//
// Only points are removed: header, pose, instances and categories pass through unchanged, so the
// class indices and colours of the map and of object_detector (which reads semantic_cloud) agree.
// Contract: docs/specs/cloud_in.md.

#include <algorithm>
#include <chrono>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <segmentation_msgs/msg/semantic_point_cloud.hpp>

#include "ninsar_perception/dynamic_filter.hpp"

namespace ninsar_perception
{

using segmentation_msgs::msg::SemanticPointCloud;

class DynamicFilter : public rclcpp::Node
{
public:
  DynamicFilter()
  : Node("dynamic_filter")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "semantic_cloud");
    const auto output_topic = declare_parameter<std::string>("output_topic", "cloud_in");
    // Classes whose points are dropped; [""] = none.
    for (const auto & name : declare_parameter<std::vector<std::string>>("dynamic_classes", {""})) {
      if (!name.empty()) {
        dynamic_classes_.push_back(name);
      }
    }

    // Reliable, keep last 1, as object_detector: old frames are dropped when processing falls behind.
    pub_ = create_publisher<SemanticPointCloud>(output_topic, rclcpp::QoS(1));
    sub_ = create_subscription<SemanticPointCloud>(
      input_topic, rclcpp::QoS(1),
      [this](SemanticPointCloud::UniquePtr msg) {cloud_cb(std::move(msg));});
    stats_timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {log_stats();});

    std::ostringstream os;
    for (const auto & c : dynamic_classes_) {
      os << " " << c;
    }
    RCLCPP_INFO(get_logger(), "'%s' -> '%s', dropping:%s", sub_->get_topic_name(), pub_->get_topic_name(),
                dynamic_classes_.empty() ? " nothing" : os.str().c_str());
  }

private:
  void warn_once(const std::string & key, const std::string & text)
  {
    if (warned_.insert(key).second) {
      RCLCPP_WARN(get_logger(), "%s", text.c_str());
    }
  }

  void cloud_cb(SemanticPointCloud::UniquePtr msg)
  {
    ++frames_;
    for (const auto & name : dynamic_classes_) {
      if (std::find(msg->categories.begin(), msg->categories.end(), name) == msg->categories.end()) {
        warn_once("missing:" + name, "dynamic class '" + name + "' is not in the cloud's categories: "
                  "its points can't be recognized and are mapped as unknown");
      }
    }
    try {
      const auto removed = remove_points(msg->cloud, dynamic_instances(msg->instances, dynamic_classes_));
      dynamic_points_ += removed.dynamic;
      if (removed.bad_instance) {
        warn_once("instance", "instance_id outside the instances table; those points are dropped");
      }
    } catch (const std::runtime_error & e) {
      // Not forwarded: an unfiltered cloud would map the dynamic classes.
      warn_once("fields", std::string("Cannot read the cloud, skipping frames: ") + e.what());
      return;
    }
    pub_->publish(std::move(msg));
    ++published_;
  }

  void log_stats()
  {
    RCLCPP_INFO(get_logger(), "frames %zu, published %zu, dynamic points dropped %zu (last 10 s)",
                frames_, published_, dynamic_points_);
    frames_ = published_ = dynamic_points_ = 0;
  }

  std::vector<std::string> dynamic_classes_;
  std::set<std::string> warned_;
  size_t frames_ = 0, published_ = 0, dynamic_points_ = 0;

  rclcpp::Publisher<SemanticPointCloud>::SharedPtr pub_;
  rclcpp::Subscription<SemanticPointCloud>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
};

}  // namespace ninsar_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ninsar_perception::DynamicFilter>());
  rclcpp::shutdown();
  return 0;
}
