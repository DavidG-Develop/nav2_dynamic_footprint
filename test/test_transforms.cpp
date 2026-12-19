#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "nav2_dynamic_footprint/dynamic_footprint.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

using namespace std::chrono_literals;
using geometry_msgs::msg::PolygonStamped;
using geometry_msgs::msg::TransformStamped;

class Transforms : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override {setup_robot("continuous");}

  void setup_robot(const std::string & joint_type)
  {
    const std::string box_collision =
      "<collision><geometry><box size='1 1 1'/></geometry></collision>";
    std::string urdf = "<robot name='test'><link name='base_link'>" + box_collision + "</link>";
    for (const std::string link_name : {"left", "right"}) {
      urdf += "<link name='" + link_name + "'>" + box_collision + "</link>"
        "<joint name='joint_" + link_name + "' type='" + joint_type + "'>"
        "<parent link='base_link'/>"
        "<child link='" + link_name + "'/></joint>";
    }
    start_robot(urdf + "</robot>");
  }

  void start_robot(const std::string & urdf)
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("robot_description", urdf);
    options.append_parameter_override("publish_stamped_footprint", true);
    options.append_parameter_override("transform_tolerance", 30.0);
    options.append_parameter_override("publish_rate", 20.0);
    footprint_node = std::make_shared<nav2_dynamic_footprint::DynamicFootprint>(options);
    footprint_subscription = test_node->create_subscription<PolygonStamped>(
      "/dynamic_footprint", 10, [this](PolygonStamped::ConstSharedPtr msg) {
        footprints.push_back(msg);
      });
    executor.add_node(footprint_node);
    executor.add_node(test_node);
    const auto endpoints_ready = [this]() {
        const bool dynamic_ready = test_node->count_subscribers("/tf") > 0;
        const bool static_ready = test_node->count_subscribers("/tf_static") > 0;
        return dynamic_ready && static_ready && footprint_subscription->get_publisher_count() > 0;
      };
    ASSERT_TRUE(wait_until(endpoints_ready));
  }

  template<typename Predicate>
  bool wait_until(Predicate ready, std::chrono::milliseconds timeout = 5s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_once(10ms);
      if (ready()) {
        return true;
      }
    }
    return false;
  }

  TransformStamped make_transform(
    const std::string & child_frame, double translation_x,
    const rclcpp::Time & stamp)
  {
    TransformStamped tf_msg;
    tf_msg.header.frame_id = "base_link";
    tf_msg.child_frame_id = child_frame;
    tf_msg.header.stamp = stamp;
    tf_msg.transform.translation.x = translation_x;
    tf_msg.transform.rotation.w = 1.0;
    return tf_msg;
  }

  // Place both arms at x, on either side of the base, leaving a gap between them.
  void send_arms(double x)
  {
    const auto stamp = test_node->now();
    auto left = make_transform("left", x, stamp);
    auto right = make_transform("right", x, stamp);
    left.transform.translation.y = 0.75;
    right.transform.translation.y = -0.75;
    tf_broadcaster.sendTransform({left, right});
  }

  void expect_x_bounds(double expected_min_x, double expected_max_x)
  {
    ASSERT_FALSE(footprints.empty());
    const auto & points = footprints.back()->polygon.points;
    ASSERT_EQ(points.size(), 4u);
    const auto x_bounds = std::minmax_element(
      points.begin(), points.end(), [](const auto & a, const auto & b) {return a.x < b.x;});
    EXPECT_FLOAT_EQ(x_bounds.first->x, expected_min_x);
    EXPECT_FLOAT_EQ(x_bounds.second->x, expected_max_x);
  }

  rclcpp::Node::SharedPtr test_node = std::make_shared<rclcpp::Node>("tf_test_source");
  tf2_ros::TransformBroadcaster tf_broadcaster{*test_node};
  tf2_ros::StaticTransformBroadcaster static_tf_broadcaster{*test_node};
  std::shared_ptr<nav2_dynamic_footprint::DynamicFootprint> footprint_node;
  std::vector<PolygonStamped::ConstSharedPtr> footprints;
  rclcpp::Subscription<PolygonStamped>::SharedPtr footprint_subscription;
  rclcpp::executors::SingleThreadedExecutor executor;
};

// TF2 interpolates the left link to x = -4 m at the right link’s timestamp.
TEST_F(Transforms, UsesCommonTimeForGeometryAndHeader)
{
  const auto common_time = test_node->now() - rclcpp::Duration::from_seconds(3);
  const auto time_offset = rclcpp::Duration::from_seconds(1);
  tf_broadcaster.sendTransform(
    {make_transform("left", -2, common_time - time_offset),
      make_transform("left", -6, common_time + time_offset),
      make_transform("right", 3, common_time)});
  ASSERT_TRUE(wait_until([this]() {return !footprints.empty();}));
  EXPECT_EQ(rclcpp::Time(footprints.back()->header.stamp), common_time);
  expect_x_bounds(-4.5, 3.5);
}

// Wait for both link transforms before publishing the footprint.
TEST_F(Transforms, MissingTransformBlocksPartialFootprint)
{
  const auto stamp = test_node->now();
  tf_broadcaster.sendTransform(make_transform("left", -2, stamp));
  ASSERT_FALSE(wait_until([this]() {return !footprints.empty();}, 300ms));
  tf_broadcaster.sendTransform(make_transform("right", 3, stamp));
  ASSERT_TRUE(wait_until([this]() {return !footprints.empty();}));
  expect_x_bounds(-2.5, 3.5);
}

// Accept a transform ahead of the clock by less than transform_tolerance (30 s).
TEST_F(Transforms, PublishesTransformAheadOfClockWithinTolerance)
{
  const auto future_stamp = test_node->now() + rclcpp::Duration::from_seconds(15);
  static_tf_broadcaster.sendTransform(make_transform("left", -2, test_node->now()));
  tf_broadcaster.sendTransform(make_transform("right", 3, future_stamp));
  ASSERT_TRUE(wait_until([this]() {return !footprints.empty();}));
  EXPECT_LT(test_node->now(), future_stamp);
  EXPECT_EQ(rclcpp::Time(footprints.front()->header.stamp), future_stamp);
  expect_x_bounds(-2.5, 3.5);
}

// A stamp too far ahead, such as wall time in simulation, must not hold a footprint forever.
TEST_F(Transforms, WithholdsTransformAheadOfClockBeyondTolerance)
{
  const auto future_stamp = test_node->now() + rclcpp::Duration::from_seconds(60);
  static_tf_broadcaster.sendTransform(make_transform("left", -2, test_node->now()));
  tf_broadcaster.sendTransform(make_transform("right", 3, future_stamp));
  ASSERT_FALSE(wait_until([this]() {return !footprints.empty();}, 500ms));
  // Raising the limit publishes it, so the age check was the only blocker.
  const rclcpp::Parameter limit("transform_tolerance", 120.0);
  ASSERT_TRUE(footprint_node->set_parameter(limit).successful);
  ASSERT_TRUE(wait_until([this]() {return !footprints.empty();}));
  expect_x_bounds(-2.5, 3.5);
}

// Old static transforms remain valid and the output uses the current node time.
TEST_F(Transforms, StaticTransformsDoNotExpire)
{
  const auto test_start = test_node->now();
  const auto static_stamp = test_start - rclcpp::Duration::from_seconds(120);
  static_tf_broadcaster.sendTransform(
    {make_transform("left", -2, static_stamp),
      make_transform("right", 3, static_stamp)});
  ASSERT_TRUE(wait_until([this]() {return footprints.size() >= 2;}));
  const rclcpp::Time first_stamp(footprints.front()->header.stamp);
  const rclcpp::Time latest_stamp(footprints.back()->header.stamp);
  EXPECT_GE(first_stamp, test_start);
  EXPECT_GT(latest_stamp, first_stamp);
  expect_x_bounds(-2.5, 3.5);
}

// Fresh but disjoint TF histories cannot form a footprint until their times overlap.
TEST_F(Transforms, RequiresOverlappingTransformHistories)
{
  const auto right_stamp = test_node->now() - rclcpp::Duration::from_seconds(2);
  const auto left_stamp = right_stamp - rclcpp::Duration::from_seconds(1);
  tf_broadcaster.sendTransform(
    {make_transform("left", -2, left_stamp),
      make_transform("right", 3, right_stamp)});
  ASSERT_FALSE(wait_until([this]() {return !footprints.empty();}, 300ms));
  tf_broadcaster.sendTransform(make_transform("left", -4, right_stamp));
  ASSERT_TRUE(wait_until([this]() {return !footprints.empty();}));
  EXPECT_EQ(rclcpp::Time(footprints.back()->header.stamp), right_stamp);
  expect_x_bounds(-4.5, 3.5);
}

// Toggle the gap at runtime and keep both arms covered when they separate from the base.
TEST_F(Transforms, ConcaveOutlineFollowsMovingLinksAndRecoversFromFallback)
{
  const auto has_gap = [this]() {
      const auto & points = footprints.back()->polygon.points;
      return std::any_of(
        points.begin(), points.end(), [](const auto & point) {
          // Allow sub-micrometre rounding at the union intersection.
          return std::hypot(point.x - 0.5, point.y - 0.25) < 1e-6;
        });
    };
  send_arms(0.75);
  ASSERT_TRUE(wait_until([this]() {return !footprints.empty();}));
  EXPECT_FALSE(has_gap());
  const rclcpp::Parameter enable("enable_concave", true);
  ASSERT_TRUE(footprint_node->set_parameter(enable).successful);
  ASSERT_TRUE(wait_until(has_gap));

  send_arms(3.0);
  const auto spans_arms = [this]() {
      const auto & points = footprints.back()->polygon.points;
      return std::count_if(
        points.begin(), points.end(), [](const auto & p) {return p.x == 3.5f;}) == 2;
    };
  ASSERT_TRUE(wait_until(spans_arms));
  EXPECT_FALSE(has_gap());
  send_arms(0.75);
  ASSERT_TRUE(wait_until(has_gap));
  const rclcpp::Parameter disable("enable_concave", false);
  ASSERT_TRUE(footprint_node->set_parameter(disable).successful);
  EXPECT_TRUE(wait_until([&has_gap]() {return !has_gap();}));
}

class ConcavePadding : public Transforms
{
protected:
  void SetUp() override
  {
    Transforms::SetUp();
    set_parameter("enable_concave", true);
  }

  template<typename T>
  void set_parameter(const std::string & name, const T & value)
  {
    ASSERT_TRUE(footprint_node->set_parameter(rclcpp::Parameter(name, value)).successful);
  }

  // Check the padded base, the open gap between the arms, and the padded arm tips.
  bool wait_for_outline(double x, double padding)
  {
    return wait_until(
      [this, x, padding]() {
        if (footprints.empty()) {
          return false;
        }
        const auto & points = footprints.back()->polygon.points;
        const auto has_corner = [&points](double corner_x, double corner_y) {
          return std::any_of(
            points.begin(), points.end(), [&](const auto & p) {
              return std::hypot(p.x - corner_x, p.y - corner_y) < 1e-6;
            });
        };
        const double tip = x + 0.5 + padding;
        for (const double side : {-1.0, 1.0}) {
          if (!has_corner(-0.5 - padding, side * (0.5 + padding)) ||
          !has_corner(0.5 + padding, side * (0.25 - padding)) ||
          !has_corner(tip, side * (0.25 - padding)) ||
          !has_corner(tip, side * (1.25 + padding)))
          {
            return false;
          }
        }
        return true;
      });
  }
};

// Padding must surround the base and both arms while the arms move.
TEST_F(ConcavePadding, FollowsMovingLinks)
{
  set_parameter("footprint_padding", 0.05);
  for (const double x : {0.75, 0.9, 0.6}) {
    SCOPED_TRACE(::testing::Message() << "x=" << x);
    send_arms(x);
    EXPECT_TRUE(wait_for_outline(x, 0.05));
  }
}

// Runtime changes must update the cached base and the arms without accumulating.
TEST_F(ConcavePadding, AppliesRuntimeChanges)
{
  send_arms(0.75);
  for (const double padding : {0.0, 0.05, 0.1, 0.0}) {
    SCOPED_TRACE(::testing::Message() << "padding=" << padding);
    set_parameter("footprint_padding", padding);
    EXPECT_TRUE(wait_for_outline(0.75, padding));
  }
}

class FixedTransforms : public Transforms
{
protected:
  void SetUp() override {setup_robot("fixed");}
};

// A replacement static transform must invalidate the fixed projection.
TEST_F(FixedTransforms, ReprojectsAfterStaticTransformReplacement)
{
  const auto stamp = test_node->now();
  static_tf_broadcaster.sendTransform(
    {make_transform("left", -2, stamp), make_transform("right", 3, stamp)});
  ASSERT_TRUE(wait_until([this]() {return footprints.size() >= 2;}));
  expect_x_bounds(-2.5, 3.5);
  static_tf_broadcaster.sendTransform(make_transform("right", 5, test_node->now()));
  const auto updated = [this]() {
      const auto & points = footprints.back()->polygon.points;
      return std::any_of(points.begin(), points.end(), [](const auto & p) {return p.x > 5;});
    };
  ASSERT_TRUE(wait_until(updated));
  expect_x_bounds(-2.5, 5.5);
}

class TiltingSensor : public Transforms
{
protected:
  void SetUp() override
  {
    start_robot(
      R"(
      <robot name="ptu">
        <link name="base_link">
          <collision><geometry><box size="2 2 1"/></geometry></collision>
        </link>
        <link name="tilt">
          <collision><geometry><cylinder radius="0.1" length="0.2"/></geometry></collision>
        </link>
        <joint name="pivot" type="continuous">
          <parent link="base_link"/><child link="tilt"/><axis xyz="0 1 0"/>
        </joint>
        <link name="sensor">
          <collision><origin xyz="0 0 1"/>
            <geometry><cylinder radius="0.1" length="2"/></geometry>
          </collision>
        </link>
        <joint name="mount" type="fixed">
          <parent link="tilt"/><child link="sensor"/>
        </joint>
      </robot>)");
  }

  // Upright, the sensor stays inside the base, which ends at x = 1 m.
  void expect_upright_sensor_inside_base() {check_tilt(false, 1.0);}
  // Horizontal, the sensor reaches x = 2 m.
  void expect_horizontal_sensor_extends_footprint() {check_tilt(true, 2.0);}

private:
  void check_tilt(bool horizontal, double expected_max_x)
  {
    const auto stamp = test_node->now();
    auto tilt = make_transform("tilt", 0, stamp);
    if (horizontal) {
      tilt.transform.rotation.y = std::sqrt(0.5);
      tilt.transform.rotation.w = std::sqrt(0.5);
    }
    tf_broadcaster.sendTransform(tilt);
    const auto received = [this, stamp]() {
        return !footprints.empty() && rclcpp::Time(footprints.back()->header.stamp) == stamp;
      };
    ASSERT_TRUE(wait_until(received));
    const auto & points = footprints.back()->polygon.points;
    ASSERT_FALSE(points.empty());
    const auto tip = std::max_element(
      points.begin(), points.end(), [](const auto & a, const auto & b) {return a.x < b.x;});
    EXPECT_NEAR(tip->x, expected_max_x, 1e-6);
  }
};

// The pivot stays enclosed while its fixed child swings out of the base and back.
TEST_F(TiltingSensor, ChecksDescendantBoundsIndependentlyOnEveryUpdate)
{
  auto mount = make_transform("sensor", 0, test_node->now());
  mount.header.frame_id = "tilt";
  static_tf_broadcaster.sendTransform(mount);
  expect_upright_sensor_inside_base();
  expect_upright_sensor_inside_base();
  expect_horizontal_sensor_extends_footprint();
  expect_upright_sensor_inside_base();
}

class OffsetSphere : public Transforms
{
protected:
  void SetUp() override
  {
    start_robot(
      "<robot name='test'><link name='base_link'/><link name='arm'><collision>"
      "<origin xyz='2 0 0'/><geometry><sphere radius='0.5'/></geometry></collision></link>"
      "<joint name='joint' type='continuous'><parent link='base_link'/>"
      "<child link='arm'/></joint></robot>");
  }
};

// A sphere mounted away from the joint must swing with the link when it rotates.
TEST_F(OffsetSphere, SwingsWithItsLink)
{
  auto arm = make_transform("arm", 0, test_node->now());
  arm.transform.rotation.z = std::sqrt(0.5);  // 90 degrees: the sphere moves from +x to +y.
  arm.transform.rotation.w = std::sqrt(0.5);
  tf_broadcaster.sendTransform(arm);
  ASSERT_TRUE(wait_until([this]() {return !footprints.empty();}));
  for (const auto & p : footprints.back()->polygon.points) {
    EXPECT_NEAR(std::hypot(p.x, p.y - 2.0), 0.5, 0.02);
  }
}
