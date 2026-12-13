#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "nav2_dynamic_footprint/dynamic_footprint.hpp"

using namespace std::chrono_literals;

class Collisions : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  static rclcpp::NodeOptions options(const std::string & collisions)
  {
    rclcpp::NodeOptions result;
    result.parameter_overrides(
      {rclcpp::Parameter(
          "robot_description",
          "<robot name='test'><link name='base_link'>" + collisions + "</link></robot>")});
    return result;
  }

  geometry_msgs::msg::Polygon::ConstSharedPtr project(const rclcpp::NodeOptions & config)
  {
    auto node = std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(config);
    auto observer = std::make_shared<rclcpp::Node>("collision_observer");
    geometry_msgs::msg::Polygon::ConstSharedPtr received;
    auto subscription = observer->create_subscription<geometry_msgs::msg::Polygon>(
      "/dynamic_footprint", 1, [&received](geometry_msgs::msg::Polygon::ConstSharedPtr msg) {
        received = std::move(msg);
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(observer);
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!received && std::chrono::steady_clock::now() < deadline) {
      executor.spin_once(20ms);
    }
    return received;
  }

  void expectBounds(
    const std::string & geometry, const std::string & origin,
    double min_x, double max_x, double min_y, double max_y)
  {
    const auto received = project(
      options("<collision>" + origin + "<geometry>" + geometry + "</geometry></collision>"));
    ASSERT_TRUE(received);
    double x0 = std::numeric_limits<double>::infinity(), y0 = x0;
    double x1 = -x0, y1 = -y0;
    for (const auto & p : received->points) {
      x0 = std::min(x0, static_cast<double>(p.x));
      x1 = std::max(x1, static_cast<double>(p.x));
      y0 = std::min(y0, static_cast<double>(p.y));
      y1 = std::max(y1, static_cast<double>(p.y));
    }
    EXPECT_NEAR(x0, min_x, 1e-5);
    EXPECT_NEAR(x1, max_x, 1e-5);
    EXPECT_NEAR(y0, min_y, 1e-5);
    EXPECT_NEAR(y1, max_y, 1e-5);
  }
};

// Check that collision origin translation and rotation produce the expected box bounds.
TEST_F(Collisions, RotatedOffsetBox)
{
  expectBounds(
    "<box size='2 1 1'/>", "<origin xyz='1 2 0' rpy='0 0 1.5707963267948966'/>",
    0.5, 1.5, 1, 3);
}

// Check that sphere and rotated cylinder bounds conservatively contain their geometry.
TEST_F(Collisions, CurvedPrimitivesConservativelyBounded)
{
  expectBounds("<sphere radius='1'/>", "", -1, 1, -1, 1);
  expectBounds(
    "<cylinder radius='1' length='4'/>",
    "<origin rpy='1.5707963267948966 0 0'/>", -1, 1, -2, 2);
}

// Each edge must enclose the exact support of a sphere or a tilted finite cylinder.
TEST_F(Collisions, CurvedOutlinesEncloseTheAnalyticProjection)
{
  for (const bool sphere : {true, false}) {
    const std::string shape = sphere ? "<sphere radius='1'/>" : "<cylinder radius='1' length='4'/>";
    auto config = options(
      "<collision><origin xyz='1 2 0' rpy='0 0.7 0.4'/><geometry>" + shape +
      "</geometry></collision>");
    config.append_parameter_override("primitive_segments", 12);
    const auto polygon = project(config);
    ASSERT_TRUE(polygon);
    const auto & points = polygon->points;
    ASSERT_GE(points.size(), 12u);
    if (sphere) {
      EXPECT_EQ(points.size(), 12u);
      EXPECT_NEAR(points.front().x, 0.0, 1e-6);
    }
    for (size_t i = 0; i < points.size(); ++i) {
      const auto & a = points[i];
      const auto & b = points[(i + 1) % points.size()];
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double length = std::hypot(dx, dy);
      ASSERT_GT(length, 0.0);
      const double nx = dy / length, ny = -dx / length;
      const double axis = std::sin(0.7) * (nx * std::cos(0.4) + ny * std::sin(0.4));
      const double support = sphere ? 1.0 : 2 * std::abs(axis) + std::sqrt(1 - axis * axis);
      const double excess = nx * (a.x - 1) + ny * (a.y - 2) - support;
      EXPECT_GE(excess, -1e-6);
      EXPECT_LE(excess, sphere ? 1e-6 : 0.035277);
    }
  }
}

// Reject invalid segment counts and keep the precomputed resolution fixed at runtime.
TEST_F(Collisions, PrimitiveSegmentsAreValidatedAndReadOnly)
{
  using nav2_dynamic_footprint::DynamicFootprint;
  const auto config = options("<collision><geometry><sphere radius='1'/></geometry></collision>");
  for (int count : {2, 1025}) {
    auto invalid = config;
    invalid.append_parameter_override("primitive_segments", count);
    EXPECT_THROW(std::make_shared<DynamicFootprint>(invalid), std::invalid_argument);
  }
  auto node = std::make_shared<DynamicFootprint>(config);
  EXPECT_EQ(node->get_parameter("primitive_segments").as_int(), 16);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("primitive_segments", 8)).successful);
}

// Load a mesh resource and verify that scale and collision origin affect its bounds.
TEST_F(Collisions, ScaledMeshResource)
{
  expectBounds(
    "<mesh filename='file://" TEST_MESH "' scale='2 3 1'/>",
    "<origin xyz='1 2 0'/>", 1, 3, 2, 5);
}

// Reuse a mesh at different origins while keeping nonuniform scales independent.
TEST_F(Collisions, RepeatedMeshInstancesKeepTheirOriginsAndScales)
{
  const auto instance = [](const std::string & origin, const std::string & scale) {
      return "<collision><origin xyz='" + origin + "'/><geometry><mesh filename='file://"
             TEST_MESH "' scale='" + scale + "'/></geometry></collision>";
    };
  const auto polygon = project(
    options(
      instance("-2 0 0", "1 1 1") + instance("3 0 0", "1 1 1") +
      instance("0 0 0", "1 2 1")));
  ASSERT_TRUE(polygon);
  const auto & points = polygon->points;
  const auto has_point = [&points](double x, double y) {
      return std::any_of(
        points.begin(), points.end(), [x, y](const auto & point) {
          return std::hypot(point.x - x, point.y - y) < 1e-6;
        });
    };
  EXPECT_TRUE(has_point(-2, 0));
  EXPECT_TRUE(has_point(4, 0));
  EXPECT_TRUE(has_point(0, 2));
}

// Reject malformed URDF, missing collisions, and invalid primitive dimensions.
TEST_F(Collisions, InvalidDescriptionAndEmptyCollisionsFailConstruction)
{
  rclcpp::NodeOptions invalid;
  invalid.parameter_overrides({rclcpp::Parameter("robot_description", "invalid XML")});
  EXPECT_THROW(
    std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(invalid),
    std::invalid_argument);
  EXPECT_THROW(
    std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(options("")),
    std::invalid_argument);
  EXPECT_THROW(
    std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(
      options(
        "<collision><geometry><box size='0 1 1'/></geometry></collision>")),
    std::invalid_argument);
}

// Receive a retained URDF, apply updates, withhold invalid geometry, and recover.
TEST_F(Collisions, RetainedTopicDescriptionAndUpdates)
{
  auto source = std::make_shared<rclcpp::Node>("description_source");
  auto publisher = source->create_publisher<std_msgs::msg::String>(
    "test_description", rclcpp::QoS(1).transient_local());
  std_msgs::msg::String description;
  const auto xml = [](const std::string & size) {
      return "<robot name='test'><link name='base_link'><collision><geometry><box size='" +
             size + "'/></geometry></collision></link></robot>";
    };
  description.data = xml("2 1 1");
  // Publish before the subscriber exists to verify transient-local delivery.
  publisher->publish(description);
  rclcpp::NodeOptions topic_options;
  topic_options.parameter_overrides(
  {
    rclcpp::Parameter("robot_description_topic", "test_description"),
    rclcpp::Parameter("enable_concave", true),
    rclcpp::Parameter("footprint_topic", "test_topic_footprint")});
  auto node = std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(topic_options);
  geometry_msgs::msg::Polygon::ConstSharedPtr received;
  size_t count = 0;
  auto subscription = source->create_subscription<geometry_msgs::msg::Polygon>(
    "test_topic_footprint", 1, [&](geometry_msgs::msg::Polygon::ConstSharedPtr msg) {
      received = std::move(msg);
      ++count;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(source);
  const auto wait = [&executor](const auto & predicate) {
      const auto deadline = std::chrono::steady_clock::now() + 5s;
      while (std::chrono::steady_clock::now() < deadline) {
        executor.spin_once(20ms);
        if (predicate()) {
          return true;
        }
      }
      return false;
    };
  const auto max_x = [&received]() {
      double result = -std::numeric_limits<double>::infinity();
      if (received) {
        for (const auto & p : received->points) {
          result = std::max(result, static_cast<double>(p.x));
        }
      }
      return result;
    };
  ASSERT_TRUE(wait([&]() {return max_x() == 1.0;}));
  description.data = xml("4 1 1");
  publisher->publish(description);
  ASSERT_TRUE(wait([&]() {return max_x() == 2.0;}));
  description.data = "invalid URDF";
  publisher->publish(description);
  const auto drain_until = std::chrono::steady_clock::now() + 300ms;
  while (std::chrono::steady_clock::now() < drain_until) {
    executor.spin_once(20ms);
  }
  const auto before = count;
  const auto stop_until = std::chrono::steady_clock::now() + 300ms;
  while (std::chrono::steady_clock::now() < stop_until) {
    executor.spin_once(20ms);
  }
  EXPECT_EQ(count, before);
  description.data = xml("6 1 1");
  publisher->publish(description);
  ASSERT_TRUE(wait([&]() {return max_x() == 3.0;}));
  // Reusing a mesh URI must still rebuild geometry when its scale or origin changes.
  const auto mesh_xml = [](const std::string & scale, const std::string & origin) {
      return "<robot name='test'><link name='base_link'><collision><origin xyz='" + origin +
             "'/><geometry><mesh filename='file://" TEST_MESH "' scale='" + scale +
             "'/></geometry></collision></link></robot>";
    };
  description.data = mesh_xml("1 1 1", "0 0 0");
  publisher->publish(description);
  ASSERT_TRUE(wait([&]() {return max_x() == 1.0;}));
  description.data = mesh_xml("4 2 3", "5 0 0");
  publisher->publish(description);
  ASSERT_TRUE(wait([&]() {return max_x() == 9.0;}));
  // Reload two overlapping elements on the same link, then return to a single box.
  description.data =
    "<robot name='test'><link name='base_link'>"
    "<collision><geometry><box size='2 1 1'/></geometry></collision>"
    "<collision><origin xyz='1.5 0 0'/><geometry><box size='2 0.5 1'/></geometry></collision>"
    "</link></robot>";
  publisher->publish(description);
  ASSERT_TRUE(wait([&]() {return max_x() == 2.5;}));
  const auto & points = received->points;
  // Boost.Geometry can round intersection coordinates differently across versions.
  const auto has_corner = [](const auto & p) {
      return std::hypot(p.x - 1.0, p.y - 0.25) < 1e-6;
    };
  EXPECT_TRUE(std::any_of(points.begin(), points.end(), has_corner));
  description.data = xml("2 1 1");
  publisher->publish(description);
  ASSERT_TRUE(wait([&]() {return max_x() == 1.0;}));
  EXPECT_EQ(received->points.size(), 4u);
}

// Use explicit URDF parameters without subscribing to the description topic.
TEST_F(Collisions, ParameterDescriptionDisablesTopicSubscription)
{
  auto node = std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(
    options(
      "<collision><geometry><box size='1 1 1'/></geometry></collision>"));
  for (const auto & endpoint : node->get_subscriptions_info_by_topic("robot_description")) {
    EXPECT_NE(endpoint.node_name(), node->get_name());
  }
}
