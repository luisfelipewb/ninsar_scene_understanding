// Removes the points of dynamic classes (things that move, such as people) from a
// SemanticPointCloud, so that they don't end up in the voxel map.
//
// Pure functions on message structs, no ROS graph (covered by test/test_dynamic_filter.cpp).
// The node is src/dynamic_filter_node.cpp; the contract is docs/specs/cloud_in.md.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <vision_msgs/msg/detection2_d.hpp>

namespace ninsar_perception
{

// Per instance index (atoi(id), as the Voxeland server reads it): true if any of its results is a
// dynamic class, whatever its score. Unlike decode_instance_table, which keeps the best class: here
// the safe choice is to drop on any match.
std::vector<bool> dynamic_instances(
  const std::vector<vision_msgs::msg::Detection2D> & instances,
  const std::vector<std::string> & dynamic_classes);

struct RemovedPoints
{
  size_t dynamic = 0;
  size_t bad_instance = 0;  // instance_id outside the table; the server would read past its end
};

// Removes in place the points whose instance is dynamic or outside the table. The others keep their
// bytes and order; a cloud that loses points becomes unorganized (height 1).
// Throws std::runtime_error if the cloud has no int32 instance_id, or less data than its size says.
RemovedPoints remove_points(sensor_msgs::msg::PointCloud2 & cloud, const std::vector<bool> & dynamic);

}  // namespace ninsar_perception
