#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_dynamic_footprint/dynamic_footprint.hpp"
#include "rcl_interfaces/msg/log.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

using namespace std::chrono_literals;
using nav2_dynamic_footprint::DynamicFootprint;
using nav2_dynamic_footprint::DynamicFootprintLifecycle;

namespace
{
const char * description =
  "<robot name='test'><link name='base_link'><collision><geometry>"
  "<box size='1 1 1'/></geometry></collision></link></robot>";

rclcpp::NodeOptions options()
{
  rclcpp::NodeOptions result;
  result.parameter_overrides({rclcpp::Parameter("robot_description", description)});
  return result;
}

void spin_for(rclcpp::Executor & executor, std::chrono::milliseconds duration)
{
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_once(10ms);
  }
}
}  // namespace

class ParametersLifecycle : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

// Reject invalid or read-only parameter changes without committing partial updates.
TEST_F(ParametersLifecycle, RejectedAtomicUpdatesHaveNoSideEffects)
{
  auto node = std::make_shared<DynamicFootprint>(options());
  const std::vector<double> invalid = {0, -1, 1e-10, 0.99, 1001,
    std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()};
  for (const double rate : invalid) {
    EXPECT_FALSE(
      node->set_parameters_atomically(
        {rclcpp::Parameter(
            "publish_rate",
            rate)}).successful);
  }
  for (const double age : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
    EXPECT_FALSE(
      node->set_parameters_atomically(
    {
      rclcpp::Parameter("publish_rate", 20.0),
      rclcpp::Parameter("transform_tolerance", age)}).successful);
    EXPECT_DOUBLE_EQ(node->get_parameter("publish_rate").as_double(), 10.0);
    EXPECT_DOUBLE_EQ(node->get_parameter("transform_tolerance").as_double(), 0.5);
  }
  for (const auto & parameter : {
    rclcpp::Parameter("base_frame", "other"),
    rclcpp::Parameter("footprint_topic", "/other"),
    rclcpp::Parameter("robot_description_topic", "/other"),
    rclcpp::Parameter("robot_description", "other"),
    rclcpp::Parameter("publish_stamped_footprint", true)})
  {
    EXPECT_FALSE(node->set_parameters_atomically({parameter}).successful);
  }
  EXPECT_FALSE(node->set_parameters_atomically({rclcpp::Parameter("publish_rate", 20)}).successful);
  for (const double padding : {-0.1, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    EXPECT_FALSE(
      node->set_parameters_atomically(
    {
      rclcpp::Parameter("publish_rate", 20.0),
      rclcpp::Parameter("footprint_padding", padding)}).successful);
    EXPECT_DOUBLE_EQ(node->get_parameter("publish_rate").as_double(), 10.0);
    EXPECT_DOUBLE_EQ(node->get_parameter("footprint_padding").as_double(), 0.0);
  }
  EXPECT_FALSE(
    node->set_parameters_atomically(
      {rclcpp::Parameter(
          "footprint_padding",
          1)}).successful);
}

// Apply runtime padding to both message types without accumulating margins between updates.
TEST_F(ParametersLifecycle, PaddingUpdatesBothMessageTypesWithoutAccumulation)
{
  for (const bool stamped : {false, true}) {
    auto config = options();
    const std::string topic = stamped ? "/padding_stamped" : "/padding_plain";
    config.append_parameter_override("footprint_topic", topic);
    config.append_parameter_override("publish_stamped_footprint", stamped);
    config.append_parameter_override("footprint_padding", 0.05);
    auto node = std::make_shared<DynamicFootprint>(config);
    auto observer = std::make_shared<rclcpp::Node>("padding_observer");
    double max_x = 0.0;
    const auto receive = [&max_x](const auto & polygon) {
        max_x = -std::numeric_limits<double>::infinity();
        for (const auto & p : polygon.points) {
          max_x = std::max(max_x, static_cast<double>(p.x));
        }
      };
    rclcpp::SubscriptionBase::SharedPtr subscription;
    if (stamped) {
      subscription = observer->create_subscription<geometry_msgs::msg::PolygonStamped>(
        topic, 1, [&](geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg) {
          receive(msg->polygon);
        });
    } else {
      subscription = observer->create_subscription<geometry_msgs::msg::Polygon>(
        topic, 1, [&](geometry_msgs::msg::Polygon::ConstSharedPtr msg) {receive(*msg);});
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(observer);
    spin_for(executor, 400ms);
    EXPECT_NEAR(max_x, 0.55, 1e-6);
    ASSERT_TRUE(
      node->set_parameters_atomically(
    {
      rclcpp::Parameter("footprint_padding", 0.1)}).successful);
    spin_for(executor, 300ms);
    EXPECT_NEAR(max_x, 0.6, 1e-6);
    EXPECT_FALSE(
      node->set_parameters_atomically(
    {
      rclcpp::Parameter("footprint_padding", -0.1)}).successful);
    spin_for(executor, 300ms);
    EXPECT_NEAR(max_x, 0.6, 1e-6);
    ASSERT_TRUE(
      node->set_parameters_atomically(
    {
      rclcpp::Parameter("footprint_padding", 0.0)}).successful);
    spin_for(executor, 300ms);
    EXPECT_NEAR(max_x, 0.5, 1e-6);
  }
}

// Check that runtime publish-rate changes alter the observed message frequency.
TEST_F(ParametersLifecycle, PublishRateChangesImmediately)
{
  auto node = std::make_shared<DynamicFootprint>(options());
  auto observer = std::make_shared<rclcpp::Node>("rate_observer");
  size_t count = 0;
  auto subscription = observer->create_subscription<geometry_msgs::msg::Polygon>(
    "/dynamic_footprint", 10, [&](geometry_msgs::msg::Polygon::ConstSharedPtr) {++count;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(observer);
  ASSERT_TRUE(node->set_parameters_atomically({rclcpp::Parameter("publish_rate", 2.0)}).successful);
  spin_for(executor, 1200ms);
  const auto slow = count;
  EXPECT_GE(slow, 1u);
  EXPECT_LE(slow, 3u);
  ASSERT_TRUE(
    node->set_parameters_atomically(
      {rclcpp::Parameter(
          "publish_rate",
          80.0)}).successful);
  spin_for(executor, 1200ms);
  EXPECT_GT(count - slow, 30u);
}

// Publish only while active and release publishers on cleanup and shutdown.
TEST_F(ParametersLifecycle, LifecycleTransitionsGatePublishingAndReleaseResources)
{
  auto node = std::make_shared<DynamicFootprintLifecycle>(options());
  auto observer = std::make_shared<rclcpp::Node>("lifecycle_observer");
  size_t count = 0;
  double max_x = 0.0;
  auto subscription = observer->create_subscription<geometry_msgs::msg::Polygon>(
    "/dynamic_footprint", 10, [&](geometry_msgs::msg::Polygon::ConstSharedPtr msg) {
      ++count;
      max_x = msg->points[2].x;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(observer);
  const auto expect_no_publishers = [&]() {
      // DDS graph removal is asynchronous even after the publisher has been destroyed.
      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (node->count_publishers("/dynamic_footprint") != 0 &&
        std::chrono::steady_clock::now() < deadline)
      {
        executor.spin_once(10ms);
      }
      EXPECT_EQ(node->count_publishers("/dynamic_footprint"), 0u);
    };
  EXPECT_EQ(node->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  spin_for(executor, 200ms);
  EXPECT_EQ(count, 0u);
  expect_no_publishers();
  for (int cycle = 0; cycle < 2; ++cycle) {
    ASSERT_TRUE(
      node->set_parameters_atomically(
    {
      rclcpp::Parameter("footprint_padding", 0.1 * (cycle + 1))}).successful);
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    const auto before = count;
    spin_for(executor, 200ms);
    EXPECT_EQ(count, before);
    ASSERT_TRUE(
      node->set_parameters_atomically(
        {rclcpp::Parameter(
            "publish_rate",
            50.0)}).successful);
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    spin_for(executor, 300ms);
    EXPECT_GT(count, before);
    EXPECT_NEAR(max_x, 0.5 + 0.1 * (cycle + 1), 1e-6);
    ASSERT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    spin_for(executor, 100ms);  // Drain samples published before the transition.
    const auto stopped = count;
    ASSERT_TRUE(
      node->set_parameters_atomically(
        {rclcpp::Parameter(
            "publish_rate",
            20.0)}).successful);
    spin_for(executor, 200ms);
    EXPECT_EQ(count, stopped);
    ASSERT_EQ(node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    expect_no_publishers();
  }
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(node->shutdown().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  expect_no_publishers();
}

// Recover from a failed configuration after correcting the invalid parameter.
TEST_F(ParametersLifecycle, FailedConfigurationCanBeRetriedAfterTuningCorrection)
{
  auto invalid = options();
  invalid.append_parameter_override("publish_rate", -1.0);
  auto node = std::make_shared<DynamicFootprintLifecycle>(invalid);
  EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(node->count_publishers("/dynamic_footprint"), 0u);
  ASSERT_TRUE(
    node->set_parameters_atomically(
      {rclcpp::Parameter(
          "publish_rate",
          20.0)}).successful);
  EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

// Transform every collision on a moving link, including distinct collision origins.
TEST_F(ParametersLifecycle, MultipleCollisionsFollowTheirLinkTransform)
{
  rclcpp::NodeOptions config;
  config.append_parameter_override(
    "robot_description",
    "<robot name='test'><link name='base_link'/><link name='moving'>"
    "<collision><origin xyz='-2 0 0'/><geometry><box size='1 1 1'/></geometry></collision>"
    "<collision><origin xyz='2 0 0'/><geometry><box size='1 1 1'/></geometry></collision>"
    "</link><joint name='joint' type='fixed'><parent link='base_link'/>"
    "<child link='moving'/></joint></robot>");
  auto node = std::make_shared<DynamicFootprint>(config);
  auto source = std::make_shared<rclcpp::Node>("multi_collision_source");
  tf2_ros::TransformBroadcaster broadcaster(*source);
  double offset = 0.0;
  auto timer = source->create_wall_timer(
    20ms, [&]() {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.frame_id = "base_link";
      transform.child_frame_id = "moving";
      transform.header.stamp = source->now();
      transform.transform.translation.x = offset;
      transform.transform.rotation.w = 1.0;
      broadcaster.sendTransform(transform);
    });
  geometry_msgs::msg::Polygon::ConstSharedPtr received;
  auto subscription = source->create_subscription<geometry_msgs::msg::Polygon>(
    "/dynamic_footprint", 10, [&](geometry_msgs::msg::Polygon::ConstSharedPtr msg) {
      received = std::move(msg);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(source);
  const auto check_bounds = [&]() {
      ASSERT_TRUE(received);
      double min_x = std::numeric_limits<double>::infinity(), max_x = -min_x;
      for (const auto & point : received->points) {
        min_x = std::min(min_x, static_cast<double>(point.x));
        max_x = std::max(max_x, static_cast<double>(point.x));
      }
      EXPECT_NEAR(min_x, offset - 2.5, 1e-6);
      EXPECT_NEAR(max_x, offset + 2.5, 1e-6);
    };
  spin_for(executor, 500ms);
  check_bounds();
  offset = 3.0;
  spin_for(executor, 500ms);
  check_bounds();
}

// Keep warning while no valid robot_description is available, and report recovery.
TEST_F(ParametersLifecycle, MissingOrInvalidDescriptionIsReported)
{
  auto observer = std::make_shared<rclcpp::Node>("description_observer");
  std::vector<std::string> logs;
  auto log_subscription = observer->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", rclcpp::RosoutQoS(), [&](rcl_interfaces::msg::Log::ConstSharedPtr msg) {
      if (msg->name == "dynamic_footprint") {
        logs.push_back(msg->msg);
      }
    });
  auto publisher = observer->create_publisher<std_msgs::msg::String>(
    "robot_description", rclcpp::QoS(1).reliable().transient_local());
  const auto publish = [&](const std::string & urdf) {
      logs.clear();
      std_msgs::msg::String msg;
      msg.data = urdf;
      publisher->publish(msg);
    };
  auto node = std::make_shared<DynamicFootprint>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(observer);
  const auto logged = [&](const std::string & text) {
      const auto deadline = std::chrono::steady_clock::now() + 5s;
      while (std::chrono::steady_clock::now() < deadline) {
        executor.spin_once(10ms);
        if (std::any_of(
            logs.begin(), logs.end(), [&text](const auto & log) {
              return log.find(text) != std::string::npos;
            }))
        {
          return true;
        }
      }
      return false;
    };
  const std::string reason = "no valid robot_description received";
  EXPECT_TRUE(logged("Waiting for first valid footprint: " + reason));
  EXPECT_TRUE(logged("Footprint still withheld after"));
  publish(description);
  EXPECT_TRUE(logged("Footprint publishing started"));
  publish("invalid");
  EXPECT_TRUE(logged("Footprint publishing interrupted: " + reason));
  publish(description);
  EXPECT_TRUE(logged("Footprint publishing resumed"));
}

// Gate publication by transform_tolerance and preserve the geometry timestamp in stamped messages.
TEST_F(ParametersLifecycle, TransformToleranceChangesAffectPublication)
{
  auto config = options();
  config.append_parameter_override(
    "robot_description", std::string(
      "<robot name='test'><link name='base_link'/><link name='threshold_link'>"
      "<collision><geometry><box size='1 1 1'/></geometry></collision></link>"
      "<joint name='test_joint' type='fixed'><parent link='base_link'/>"
      "<child link='threshold_link'/></joint></robot>"));
  config.append_parameter_override("transform_tolerance", 0.1);
  config.append_parameter_override("publish_stamped_footprint", true);
  auto node = std::make_shared<DynamicFootprint>(config);
  auto source = std::make_shared<rclcpp::Node>("age_test_source");
  tf2_ros::TransformBroadcaster broadcaster(*source);
  std::vector<builtin_interfaces::msg::Time> transform_stamps;
  auto timer = source->create_wall_timer(
    20ms, [&]() {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.frame_id = "base_link";
      transform.child_frame_id = "threshold_link";
      transform.header.stamp = source->now() - rclcpp::Duration::from_seconds(0.3);
      transform.transform.rotation.w = 1.0;
      transform_stamps.push_back(transform.header.stamp);
      broadcaster.sendTransform(transform);
    });
  size_t count = 0;
  geometry_msgs::msg::PolygonStamped::ConstSharedPtr received;
  auto subscription = source->create_subscription<geometry_msgs::msg::PolygonStamped>(
    "/dynamic_footprint", 10, [&](geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg) {
      received = std::move(msg);
      ++count;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(source);
  spin_for(executor, 500ms);
  EXPECT_EQ(count, 0u);
  ASSERT_TRUE(
    node->set_parameters_atomically(
  {
    rclcpp::Parameter("transform_tolerance", 1.0)}).successful);
  spin_for(executor, 500ms);
  ASSERT_GT(count, 0u);
  ASSERT_TRUE(received);
  EXPECT_EQ(received->header.frame_id, "base_link");
  EXPECT_NE(
    std::find(transform_stamps.begin(), transform_stamps.end(), received->header.stamp),
    transform_stamps.end());
  ASSERT_TRUE(
    node->set_parameters_atomically(
  {
    rclcpp::Parameter("transform_tolerance", 0.1)}).successful);
  spin_for(executor, 100ms);
  const auto stopped = count;
  spin_for(executor, 300ms);
  EXPECT_EQ(count, stopped);
}

// Apply the latest committed tuning and ignore rejected changes and stale event payloads.
TEST_F(ParametersLifecycle, OnlyLatestCommittedTuningChangesPublishing)
{
  auto node = std::make_shared<DynamicFootprint>(options());
  auto observer = std::make_shared<rclcpp::Node>("committed_tuning_observer");
  size_t count = 0;
  auto subscription = observer->create_subscription<geometry_msgs::msg::Polygon>(
    "/dynamic_footprint", 10, [&](geometry_msgs::msg::Polygon::ConstSharedPtr) {++count;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(observer);
  // Queue multiple events before spinning: historical payloads must not overwrite current values.
  ASSERT_TRUE(node->set_parameters_atomically({rclcpp::Parameter("publish_rate", 1.0)}).successful);
  ASSERT_TRUE(
    node->set_parameters_atomically(
      {rclcpp::Parameter(
          "publish_rate",
          50.0)}).successful);
  EXPECT_FALSE(
    node->set_parameters_atomically(
  {
    rclcpp::Parameter("publish_rate", 1.0),
    rclcpp::Parameter("transform_tolerance", -1.0)}).successful);
  spin_for(executor, 1000ms);
  EXPECT_GT(count, 15u);
  EXPECT_DOUBLE_EQ(node->get_parameter("publish_rate").as_double(), 50.0);
  ASSERT_TRUE(node->set_parameters_atomically({rclcpp::Parameter("publish_rate", 2.0)}).successful);
  // Drain samples from the previous rate before checking the slower timer.
  spin_for(executor, 100ms);
  const auto before = count;
  // A later validator must also be able to reject a change without runtime side effects.
  auto reject = node->add_on_set_parameters_callback(
    [](const auto &) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false;
      result.reason = "test rejection";
      return result;
    });
  EXPECT_FALSE(
    node->set_parameters_atomically(
      {rclcpp::Parameter(
          "publish_rate",
          80.0)}).successful);
  spin_for(executor, 1000ms);
  EXPECT_GE(count - before, 1u);
  EXPECT_LE(count - before, 3u);
}
