#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>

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

// Each edge must enclose the exact outline of a sphere or a tilted finite cylinder.
// The support is the distance from the shape's centre to its outline along an edge normal n.
// For a cylinder with unit axis u it is half_length * |n.u| + radius * sqrt(1 - (n.u)^2).
TEST_F(Collisions, CurvedOutlinesEncloseTheAnalyticProjection)
{
  // The sides of the 12-gon touch the unit circle, so only its corners lie outside, at 1 / cos(15 deg).
  const double corner_excess = 1.0 / std::cos(std::acos(-1.0) / 12.0) - 1.0;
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
      // n.u: the cylinder axis is the Z axis after pitch 0.7 and yaw 0.4.
      const double axis = std::sin(0.7) * (nx * std::cos(0.4) + ny * std::sin(0.4));
      const double support = sphere ? 1.0 : 2 * std::abs(axis) + std::sqrt(1 - axis * axis);
      const double excess = nx * (a.x - 1) + ny * (a.y - 2) - support;
      EXPECT_GE(excess, -1e-6);
      EXPECT_LE(excess, (sphere ? 0.0 : corner_excess) + 1e-6);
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

class DescriptionTopic : public Collisions
{
protected:
  void SetUp() override
  {
    publisher = source->create_publisher<std_msgs::msg::String>(
      "test_description", rclcpp::QoS(1).transient_local());
    // Publish before the node exists, so every test relies on transient-local delivery.
    publish(box("2 1 1"));
    rclcpp::NodeOptions config;
    config.append_parameter_override("robot_description_topic", "test_description");
    config.append_parameter_override("enable_concave", true);
    config.append_parameter_override("footprint_topic", "test_topic_footprint");
    node = std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(config);
    subscription = source->create_subscription<geometry_msgs::msg::Polygon>(
      "test_topic_footprint", 1, [this](geometry_msgs::msg::Polygon::ConstSharedPtr msg) {
        received = std::move(msg);
        ++count;
      });
    executor.add_node(node);
    executor.add_node(source);
    ASSERT_TRUE(wait_for_max_x(1.0));
  }

  static std::string box(const std::string & size, const std::string & origin = "0 0 0")
  {
    return "<collision><origin xyz='" + origin + "'/><geometry><box size='" + size +
           "'/></geometry></collision>";
  }

  static std::string mesh(const std::string & scale, const std::string & origin)
  {
    return "<collision><origin xyz='" + origin + "'/><geometry><mesh filename='file://"
           TEST_MESH "' scale='" + scale + "'/></geometry></collision>";
  }

  void publish(const std::string & collisions)
  {
    std_msgs::msg::String msg;
    msg.data = "<robot name='test'><link name='base_link'>" + collisions + "</link></robot>";
    publisher->publish(msg);
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_once(20ms);
    }
  }

  bool wait_for_max_x(double expected)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_once(20ms);
      double max_x = -std::numeric_limits<double>::infinity();
      if (received) {
        for (const auto & p : received->points) {
          max_x = std::max(max_x, static_cast<double>(p.x));
        }
      }
      if (max_x == expected) {
        return true;
      }
    }
    return false;
  }

  rclcpp::Node::SharedPtr source = std::make_shared<rclcpp::Node>("description_source");
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher;
  std::shared_ptr<nav2_dynamic_footprint::DynamicFootprint> node;
  rclcpp::Subscription<geometry_msgs::msg::Polygon>::SharedPtr subscription;
  geometry_msgs::msg::Polygon::ConstSharedPtr received;
  size_t count = 0;
  rclcpp::executors::SingleThreadedExecutor executor;
};

// SetUp receives the URDF published before the node started. A later URDF must replace it.
TEST_F(DescriptionTopic, ReceivesRetainedDescriptionAndUpdates)
{
  publish(box("4 1 1"));
  EXPECT_TRUE(wait_for_max_x(2.0));
}

// An invalid URDF must stop publication until a valid one arrives.
TEST_F(DescriptionTopic, InvalidDescriptionWithholdsFootprintUntilCorrected)
{
  publish("<invalid");
  spin_for(300ms);  // Drain footprints published before the update.
  const auto before = count;
  spin_for(300ms);
  EXPECT_EQ(count, before);
  publish(box("6 1 1"));
  EXPECT_TRUE(wait_for_max_x(3.0));
}

// Reusing a mesh URI must still rebuild geometry when its scale or origin changes.
TEST_F(DescriptionTopic, ReloadsMeshWithNewScaleAndOrigin)
{
  publish(mesh("4 2 3", "5 0 0"));
  EXPECT_TRUE(wait_for_max_x(9.0));
  publish(mesh("2 2 3", "5 0 0"));
  EXPECT_TRUE(wait_for_max_x(7.0));
}

// Reload two overlapping elements on one link, then return to a single box.
TEST_F(DescriptionTopic, ReloadsConcaveElements)
{
  publish(box("2 1 1") + box("2 0.5 1", "1.5 0 0"));
  ASSERT_TRUE(wait_for_max_x(2.5));
  const auto & points = received->points;
  // Boost.Geometry can round intersection coordinates differently across versions.
  const auto has_corner = [](const auto & p) {
      return std::hypot(p.x - 1.0, p.y - 0.25) < 1e-6;
    };
  EXPECT_TRUE(std::any_of(points.begin(), points.end(), has_corner));
  publish(box("2 1 1"));
  ASSERT_TRUE(wait_for_max_x(1.0));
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

// A collision mesh that cannot be loaded must fail instead of shrinking the footprint.
TEST_F(Collisions, MissingMeshFileFailsConstruction)
{
  const std::string box = "<collision><geometry><box size='1 1 1'/></geometry></collision>";
  const std::string mesh =
    "<collision><geometry><mesh filename='file:///missing.stl'/></geometry></collision>";
  EXPECT_THROW(
    std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(options(box + mesh)),
    std::invalid_argument);
}

// The configured base_frame must be a link of the robot.
TEST_F(Collisions, UnknownBaseFrameFailsConstruction)
{
  auto config = options("<collision><geometry><box size='1 1 1'/></geometry></collision>");
  config.append_parameter_override("base_frame", "unknown_link");
  EXPECT_THROW(
    std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(config), std::invalid_argument);
}

// In concave mode a box and two overlapping spheres must each keep their own outline.
TEST_F(Collisions, ConcaveOutlineIncludesSpheres)
{
  const auto sphere = [](const std::string & origin) {
      return "<collision><origin xyz='" + origin +
             "'/><geometry><sphere radius='0.5'/></geometry></collision>";
    };
  auto config = options(
    "<collision><geometry><box size='2 2 1'/></geometry></collision>" +
    sphere("1.2 0 0") + sphere("0 1.2 0"));
  config.append_parameter_override("enable_concave", true);
  const auto polygon = project(config);
  ASSERT_TRUE(polygon);
  double max_x = 0.0, max_y = 0.0;
  bool has_box_corner = false;
  for (const auto & p : polygon->points) {
    max_x = std::max(max_x, static_cast<double>(p.x));
    max_y = std::max(max_y, static_cast<double>(p.y));
    has_box_corner = has_box_corner || std::hypot(p.x - 1.0, p.y - 1.0) < 1e-6;
  }
  EXPECT_NEAR(max_x, 1.7, 1e-6);
  EXPECT_NEAR(max_y, 1.7, 1e-6);
  EXPECT_TRUE(has_box_corner);
}
