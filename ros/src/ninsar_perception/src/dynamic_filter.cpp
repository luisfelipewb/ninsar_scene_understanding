#include "ninsar_perception/dynamic_filter.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

namespace ninsar_perception
{

std::vector<bool> dynamic_instances(
  const std::vector<vision_msgs::msg::Detection2D> & instances,
  const std::vector<std::string> & dynamic_classes)
{
  std::vector<bool> dynamic;
  for (const auto & det : instances) {
    const int i = std::atoi(det.id.c_str());  // as the server: atoi(instances[i].id)
    if (i < 0) {
      continue;
    }
    if (static_cast<size_t>(i) >= dynamic.size()) {
      dynamic.resize(i + 1, false);
    }
    dynamic[i] = std::any_of(
      det.results.begin(), det.results.end(), [&dynamic_classes](const auto & hyp) {
        return std::find(dynamic_classes.begin(), dynamic_classes.end(),
                         hyp.hypothesis.class_id) != dynamic_classes.end();
      });
  }
  return dynamic;
}

RemovedPoints remove_points(sensor_msgs::msg::PointCloud2 & cloud, const std::vector<bool> & dynamic)
{
  using sensor_msgs::msg::PointField;
  const auto field = std::find_if(
    cloud.fields.begin(), cloud.fields.end(), [](const auto & f) {
      return f.name == "instance_id" && f.datatype == PointField::INT32;
    });
  if (field == cloud.fields.end() || field->offset + sizeof(int32_t) > cloud.point_step) {
    throw std::runtime_error("cloud has no int32 field 'instance_id'");
  }
  const size_t step = cloud.point_step;
  const size_t width = cloud.width;
  if (cloud.height > 0 && (cloud.row_step < width * step ||
    cloud.data.size() < static_cast<size_t>(cloud.row_step) * cloud.height))
  {
    throw std::runtime_error("cloud data is smaller than its size says");
  }

  RemovedPoints removed;
  uint8_t * out = cloud.data.data();
  for (size_t row = 0; row < cloud.height; ++row) {
    const uint8_t * in = cloud.data.data() + row * cloud.row_step;
    for (size_t col = 0; col < width; ++col, in += step) {
      int32_t id;
      std::memcpy(&id, in + field->offset, sizeof(id));
      if (id < 0 || static_cast<size_t>(id) >= dynamic.size()) {
        ++removed.bad_instance;
        continue;
      }
      if (dynamic[id]) {
        ++removed.dynamic;
        continue;
      }
      if (out != in) {
        std::memmove(out, in, step);
      }
      out += step;
    }
  }
  if (removed.dynamic + removed.bad_instance > 0) {
    const size_t kept = (out - cloud.data.data()) / step;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(kept);
    cloud.row_step = static_cast<uint32_t>(kept * step);
    cloud.data.resize(kept * step);
  }
  return removed;
}

}  // namespace ninsar_perception
