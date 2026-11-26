// Checks the pure side of dynamic_filter: which instances are dynamic, and which points go.

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "ninsar_perception/dynamic_filter.hpp"

using namespace ninsar_perception;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{

vision_msgs::msg::Detection2D instance(const std::string & id,
                                       const std::vector<std::pair<std::string, double>> & results)
{
  vision_msgs::msg::Detection2D det;
  det.id = id;
  for (const auto & [cls, score] : results) {
    vision_msgs::msg::ObjectHypothesisWithPose hyp;
    hyp.hypothesis.class_id = cls;
    hyp.hypothesis.score = score;
    det.results.push_back(hyp);
  }
  return det;
}

// semantic_cloud_adapter's layout: x, y, z, rgb (float32), instance_id (int32). x = point index, so
// every point can be told apart; `padding` bytes after each row.
PointCloud2 make_cloud(const std::vector<int32_t> & ids, uint32_t height = 1, uint32_t padding = 0)
{
  PointCloud2 cloud;
  uint32_t offset = 0;
  for (const char * name : {"x", "y", "z", "rgb", "instance_id"}) {
    PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = std::string(name) == "instance_id" ? PointField::INT32 : PointField::FLOAT32;
    f.count = 1;
    cloud.fields.push_back(f);
    offset += 4;
  }
  cloud.point_step = offset;
  cloud.height = height;
  cloud.width = static_cast<uint32_t>(ids.size()) / height;
  cloud.row_step = cloud.width * cloud.point_step + padding;
  cloud.data.assign(static_cast<size_t>(cloud.row_step) * height, 0xEE);
  for (size_t i = 0; i < ids.size(); ++i) {
    const float v[4] = {static_cast<float>(i), 1.0f, 2.0f, 3.0f};
    uint8_t * p = &cloud.data[(i / cloud.width) * cloud.row_step + (i % cloud.width) * cloud.point_step];
    std::memcpy(p, v, sizeof(v));
    std::memcpy(p + 16, &ids[i], 4);
  }
  return cloud;
}

// The index (x) of each remaining point; also checks that the cloud's sizes are consistent.
std::vector<int> remaining(const PointCloud2 & cloud)
{
  EXPECT_EQ(cloud.height, 1u);
  EXPECT_EQ(cloud.row_step, cloud.width * cloud.point_step);
  EXPECT_EQ(cloud.data.size(), static_cast<size_t>(cloud.row_step));
  std::vector<int> out;
  for (size_t i = 0; i < cloud.width; ++i) {
    float v[4];
    std::memcpy(v, &cloud.data[i * cloud.point_step], sizeof(v));
    EXPECT_EQ(v[1], 1.0f);
    EXPECT_EQ(v[2], 2.0f);
    EXPECT_EQ(v[3], 3.0f);
    out.push_back(static_cast<int>(v[0]));
  }
  return out;
}

}  // namespace

TEST(DynamicInstances, GroundTruthTable)
{
  const auto d = dynamic_instances(
    {instance("0", {{"unknown", 0.05}}), instance("1", {{"ground", 1.0}}), instance("2", {{"person", 1.0}})},
    {"person"});
  EXPECT_EQ(d, (std::vector<bool>{false, false, true}));
}

TEST(DynamicInstances, ConfidenceBinsWhateverTheScore)
{
  const auto d = dynamic_instances(
    {instance("0", {{"unknown", 0.05}}), instance("1", {{"person", 0.05}, {"unknown", 0.95}}),
      instance("2", {{"unknown", 0.05}, {"person", 0.95}}), instance("3", {{"tree", 0.05}, {"unknown", 0.95}})},
    {"person"});
  EXPECT_EQ(d, (std::vector<bool>{false, true, true, false}));
}

TEST(DynamicInstances, IndexIsTheIdAndGapsAreNotDynamic)
{
  const auto d = dynamic_instances({instance("3", {{"person", 1.0}}), instance("1", {{"tree", 1.0}})}, {"person"});
  EXPECT_EQ(d, (std::vector<bool>{false, false, false, true}));
  EXPECT_EQ(dynamic_instances({instance("0", {{"person", 1.0}})}, {}), (std::vector<bool>{false}));
}

TEST(RemovePoints, OnlyDynamicPointsGoAndOrderIsKept)
{
  auto cloud = make_cloud({2, 0, 1, 2, 1, 2});
  const auto r = remove_points(cloud, {false, false, true});
  EXPECT_EQ(r.dynamic, 3u);
  EXPECT_EQ(r.bad_instance, 0u);
  EXPECT_EQ(remaining(cloud), (std::vector<int>{1, 2, 4}));
}

TEST(RemovePoints, IdsOutsideTheTableGo)
{
  auto cloud = make_cloud({0, -1, 3, 1});
  const auto r = remove_points(cloud, {false, false, true});
  EXPECT_EQ(r.dynamic, 0u);
  EXPECT_EQ(r.bad_instance, 2u);
  EXPECT_EQ(remaining(cloud), (std::vector<int>{0, 3}));
}

TEST(RemovePoints, NothingToRemoveLeavesTheCloudAlone)
{
  auto cloud = make_cloud({0, 1, 1, 0}, 2, 4);
  const auto before = cloud;
  const auto r = remove_points(cloud, {false, false});
  EXPECT_EQ(r.dynamic + r.bad_instance, 0u);
  EXPECT_EQ(cloud.width, 2u);
  EXPECT_EQ(cloud.height, 2u);
  EXPECT_EQ(cloud.row_step, before.row_step);
  EXPECT_EQ(cloud.data.size(), before.data.size());
}

TEST(RemovePoints, OrganizedCloudWithRowPadding)
{
  auto cloud = make_cloud({0, 1, 0, 1, 0, 0}, 2, 8);
  EXPECT_EQ(remove_points(cloud, {false, true}).dynamic, 2u);
  EXPECT_EQ(remaining(cloud), (std::vector<int>{0, 2, 4, 5}));
}

TEST(RemovePoints, EverythingOrNothing)
{
  auto all = make_cloud({1, 1});
  EXPECT_EQ(remove_points(all, {false, true}).dynamic, 2u);
  EXPECT_TRUE(remaining(all).empty());
  auto empty = make_cloud({});
  EXPECT_EQ(remove_points(empty, {false, true}).dynamic, 0u);
  EXPECT_TRUE(remaining(empty).empty());
}

TEST(RemovePoints, RejectsCloudsItCannotRead)
{
  auto no_id = make_cloud({0});
  no_id.fields.pop_back();
  EXPECT_THROW(remove_points(no_id, {false}), std::runtime_error);
  auto short_data = make_cloud({0, 0});
  short_data.data.resize(10);
  EXPECT_THROW(remove_points(short_data, {false}), std::runtime_error);
}
