#include "nav2_dynamic_footprint/dynamic_footprint.hpp"
#include "nav2_dynamic_footprint/geometry.hpp"
#include "nav2_dynamic_footprint/mesh_geometry.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "geometric_shapes/shape_operations.h"
#include "rclcpp_components/register_node_macro.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "tf2/LinearMath/Transform.hpp"
#if __has_include("urdf/model.hpp")
#include "urdf/model.hpp"
#else
#include "urdf/model.h"
#endif

namespace nav2_dynamic_footprint
{
namespace
{
std::vector<MeshVertex> load_mesh_vertices(const urdf::Mesh & mesh, const rclcpp::Logger & logger)
{
  std::unique_ptr<shapes::Mesh> shape(shapes::createMeshFromResource(
      mesh.filename, Eigen::Vector3d(mesh.scale.x, mesh.scale.y, mesh.scale.z)));
  if (!shape || shape->vertex_count == 0) {
    throw std::invalid_argument("Cannot load collision mesh: " + mesh.filename);
  }
  std::vector<MeshVertex> vertices;
  vertices.reserve(shape->vertex_count);
  for (unsigned int i = 0; i < shape->vertex_count; ++i) {
    vertices.push_back(
      {shape->vertices[3 * i], shape->vertices[3 * i + 1], shape->vertices[3 * i + 2]});
  }
  std::string warning;
  vertices = reduce_mesh_vertices(std::move(vertices), &warning);
  if (!warning.empty()) {
    RCLCPP_WARN(
      logger, "Using all %zu vertices of collision mesh %s, which costs more CPU: %s",
      vertices.size(), mesh.filename.c_str(), warning.c_str());
  }
  return vertices;
}

// Bound the link-local vertices after mesh scaling and collision origin transforms.
std::vector<tf2::Vector3> bounding_box(const std::vector<tf2::Vector3> & vertices)
{
  if (vertices.size() <= 8) {
    return {};
  }
  auto low = vertices.front();
  auto high = low;
  for (const auto & vertex : vertices) {
    if (!std::isfinite(vertex.x()) || !std::isfinite(vertex.y()) || !std::isfinite(vertex.z())) {
      return {};
    }
    low.setMin(vertex);
    high.setMax(vertex);
  }
  std::vector<tf2::Vector3> corners;
  corners.reserve(8);
  for (const double x : {low.x(), high.x()}) {
    for (const double y : {low.y(), high.y()}) {
      for (const double z : {low.z(), high.z()}) {
        corners.emplace_back(x, y, z);
      }
    }
  }
  return corners;
}

// The projected box lies inside the convex hull if every corner is left of every CCW edge.
bool box_inside_hull(
  const std::vector<tf2::Vector3> & corners, const tf2::Transform & transform,
  const std::vector<Point> & hull)
{
  for (const auto & corner : corners) {
    const auto p = transform * corner;
    auto a = hull.back();
    for (const auto & b : hull) {
      const double dx = b.x - a.x;
      const double dy = b.y - a.y;
      const double cross = dx * (p.y() - a.y) - dy * (p.x() - a.x);
      // Keep boundary and numerically uncertain cases on the full projection path.
      if (!(cross > 1e-9 * (std::abs(dx) + std::abs(dy)))) {
        return false;
      }
      a = b;
    }
  }
  return true;
}

void check_dimension(double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("Collision dimensions must be positive and finite");
  }
}

void validate_tuning(double rate, double age, double padding)
{
  if (!std::isfinite(rate) || rate < 1.0 || rate > 1000.0 ||
    !std::isfinite(age) || age <= 0.0)
  {
    throw std::invalid_argument("publish_rate must be in [1, 1000] and transform_tolerance > 0");
  }
  if (!std::isfinite(padding) || padding < 0.0) {
    throw std::invalid_argument("footprint_padding must be finite and >= 0");
  }
}
}  // namespace

template<typename NodeT>
FootprintNode<NodeT>::FootprintNode(const rclcpp::NodeOptions & options)
: NodeT("dynamic_footprint", options)
{
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  this->template declare_parameter<std::string>("base_frame", "base_link", startup);
  this->template declare_parameter<std::string>("robot_description", "", startup);
  this->template declare_parameter<std::string>(
    "robot_description_topic", "robot_description", startup);
  this->template declare_parameter<std::string>("footprint_topic", "dynamic_footprint", startup);
  this->template declare_parameter<bool>("publish_stamped_footprint", false, startup);
  const auto segments = this->template declare_parameter<int64_t>(
    "primitive_segments", 16, startup);
  if (segments < 3 || segments > 1024) {
    throw std::invalid_argument("primitive_segments must be between 3 and 1024");
  }
  // Place the sides tangent to the unit circle, with the first edge normal along +X.
  const double half_angle = std::acos(-1.0) / segments;
  const double radius = 1.0 / std::cos(half_angle);
  for (int i = 0; i < segments; ++i) {
    const double angle = (2 * i + 1) * half_angle;
    unit_ring_.push_back({radius * std::cos(angle), radius * std::sin(angle)});
  }
  this->template declare_parameter<bool>("enable_concave", false);
  this->template declare_parameter<double>("publish_rate", 10.0);
  this->template declare_parameter<double>("transform_tolerance", 0.5);
  this->template declare_parameter<double>("footprint_padding", 0.0);
  validation_callback_ = this->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      double rate = this->get_parameter("publish_rate").as_double();
      double age = this->get_parameter("transform_tolerance").as_double();
      double padding = this->get_parameter("footprint_padding").as_double();
      try {
        for (const auto & parameter : parameters) {
          if (parameter.get_name() == "publish_rate") {
            rate = parameter.as_double();
          } else if (parameter.get_name() == "transform_tolerance") {
            age = parameter.as_double();
          } else if (parameter.get_name() == "footprint_padding") {
            padding = parameter.as_double();
          }
        }
        validate_tuning(rate, age, padding);
      } catch (const std::exception & error) {
        result.successful = false;
        result.reason = error.what();
      }
      return result;
    });
  // Parameter events exist on Humble too and are emitted only after a successful commit.
  // Read the committed snapshot instead of applying event payloads, which may be older.
  parameter_events_ = rclcpp::AsyncParametersClient::on_parameter_event(
    this->get_node_topics_interface(),
    [this](rcl_interfaces::msg::ParameterEvent::ConstSharedPtr event) {
      if (event->node != this->get_node_base_interface()->get_fully_qualified_name()) {
        return;
      }
      const auto tuning_changed = [](const auto & parameters) {
        return std::any_of(
          parameters.begin(), parameters.end(), [](const auto & parameter) {
            if (parameter.name == "footprint_padding" || parameter.name == "enable_concave") {
              return true;
            }
            return parameter.name == "publish_rate" || parameter.name == "transform_tolerance";
          });
      };
      if (!tuning_changed(event->new_parameters) && !tuning_changed(event->changed_parameters)) {
        return;
      }
      const auto parameters = this->get_parameters(
        {"publish_rate", "transform_tolerance", "footprint_padding", "enable_concave"});
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      const bool rate_changed = publish_rate_ != parameters[0].as_double();
      publish_rate_ = parameters[0].as_double();
      transform_tolerance_ = parameters[1].as_double();
      footprint_padding_ = parameters[2].as_double();
      enable_concave_ = parameters[3].as_bool();
      if (active_ && rate_changed) {
        reset_timer();
      }
    });
}

template<typename NodeT>
void FootprintNode<NodeT>::configure_runtime()
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  base_frame_ = this->get_parameter("base_frame").as_string();
  const auto description = this->get_parameter("robot_description").as_string();
  const auto description_topic = this->get_parameter("robot_description_topic").as_string();
  const auto topic = this->get_parameter("footprint_topic").as_string();
  enable_concave_ = this->get_parameter("enable_concave").as_bool();
  publish_stamped_footprint_ = this->get_parameter("publish_stamped_footprint").as_bool();
  publish_rate_ = this->get_parameter("publish_rate").as_double();
  transform_tolerance_ = this->get_parameter("transform_tolerance").as_double();
  footprint_padding_ = this->get_parameter("footprint_padding").as_double();
  validate_tuning(publish_rate_, transform_tolerance_, footprint_padding_);
  if (base_frame_.empty() || topic.empty() || description_topic.empty()) {
    throw std::invalid_argument("Frame and topic names must not be empty");
  }
  buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);
  if (publish_stamped_footprint_) {
    stamped_publisher_ = this->template create_publisher<geometry_msgs::msg::PolygonStamped>(
      topic, rclcpp::QoS(1));
  } else {
    publisher_ = this->template create_publisher<geometry_msgs::msg::Polygon>(
      topic,
      rclcpp::QoS(1));
  }
  if (!description.empty()) {
    load_description(description);
  } else {
    description_subscription_ = this->template create_subscription<std_msgs::msg::String>(
      description_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        try {
          load_description(msg->data);
          RCLCPP_INFO(this->get_logger(), "Loaded robot_description from topic");
        } catch (const std::exception & error) {
          collisions_.clear();
          fixed_geometry_ = {};
          element_ends_.clear();
          RCLCPP_ERROR(
            this->get_logger(), "Footprint withheld: invalid robot_description: %s",
            error.what());
        }
      });
    RCLCPP_INFO(
      this->get_logger(), "Waiting for robot_description on %s",
      description_topic.c_str());
  }
}

template<typename NodeT>
void FootprintNode<NodeT>::load_description(const std::string & description)
{
  // Share scaled mesh vertices before applying each origin. Reload resources on every new URDF.
  using MeshKey = std::tuple<std::string, double, double, double>;
  std::map<MeshKey, std::vector<MeshVertex>> mesh_cache;
  std::vector<Collision> collisions;
  std::size_t vertex_count = 0;
  urdf::Model model;
  if (!model.initString(description) || !model.getLink(base_frame_)) {
    throw std::invalid_argument("robot_description must contain base_frame");
  }
  // Fixed siblings share a root, while a fixed tool on a moving arm has a different root.
  const auto fixed_root = [](urdf::LinkConstSharedPtr link) {
      while (link->parent_joint && link->parent_joint->type == urdf::Joint::FIXED) {
        link = link->getParent();
      }
      return link->name;
    };
  const auto base_root = fixed_root(model.getLink(base_frame_));
  for (const auto & entry : model.links_) {
    Collision output;
    output.frame = entry.first;
    output.fixed = fixed_root(entry.second) == base_root;
    output.cacheable = output.frame == base_frame_;
    for (const auto & collision : entry.second->collision_array) {
      const auto & pose = collision->origin;
      const tf2::Transform origin(
        tf2::Quaternion(pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w),
        tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
      const auto & geometry = collision->geometry;
      if (!geometry) {
        throw std::invalid_argument("Collision has no geometry: " + entry.first);
      }
      if (geometry->type == urdf::Geometry::BOX) {
        const auto box = std::static_pointer_cast<urdf::Box>(geometry);
        const auto & size = box->dim;
        check_dimension(size.x);
        check_dimension(size.y);
        check_dimension(size.z);
        for (const double x : {-size.x, size.x}) {
          for (const double y : {-size.y, size.y}) {
            for (const double z : {-size.z, size.z}) {
              output.vertices.push_back(origin * tf2::Vector3(x / 2, y / 2, z / 2));
            }
          }
        }
      } else if (geometry->type == urdf::Geometry::SPHERE) {
        const auto sphere = std::static_pointer_cast<urdf::Sphere>(geometry);
        check_dimension(sphere->radius);
        output.spheres.push_back({origin.getOrigin(), sphere->radius});
        continue;
      } else if (geometry->type == urdf::Geometry::CYLINDER) {
        const auto cylinder = std::static_pointer_cast<urdf::Cylinder>(geometry);
        check_dimension(cylinder->radius);
        check_dimension(cylinder->length);
        const double half_length = cylinder->length / 2;
        for (const auto & point : unit_ring_) {
          for (const double z : {-half_length, half_length}) {
            output.vertices.push_back(
              origin * tf2::Vector3(point.x * cylinder->radius, point.y * cylinder->radius, z));
          }
        }
      } else if (geometry->type == urdf::Geometry::MESH) {
        const auto mesh = std::static_pointer_cast<urdf::Mesh>(geometry);
        const auto & scale = mesh->scale;
        if (!std::isfinite(scale.x) || !std::isfinite(scale.y) || !std::isfinite(scale.z)) {
          throw std::invalid_argument("Non-finite mesh scale: " + mesh->filename);
        }
        const MeshKey key{mesh->filename, scale.x, scale.y, scale.z};
        auto [it, inserted] = mesh_cache.try_emplace(key);
        if (inserted) {
          it->second = load_mesh_vertices(*mesh, this->get_logger());
        }
        const auto & reduced = it->second;
        output.vertices.reserve(output.vertices.size() + reduced.size());
        for (const auto & vertex : reduced) {
          output.vertices.push_back(
            origin * tf2::Vector3(vertex[0], vertex[1], vertex[2]));
        }
      } else {
        throw std::invalid_argument("Unsupported collision geometry");
      }
      // Preserve element boundaries while sharing one transform per link.
      output.element_ends.push_back(output.vertices.size());
    }
    if (!output.fixed) {
      output.box_corners = bounding_box(output.vertices);
    }
    vertex_count += output.vertices.size();
    // Projection emits all 3D vertices first, then one XY ring per sphere.
    for (std::size_t i = 0; i < output.spheres.size(); ++i) {
      vertex_count += unit_ring_.size();
      output.element_ends.push_back(output.vertices.size() + (i + 1) * unit_ring_.size());
    }
    if (!output.vertices.empty() || !output.spheres.empty()) {
      collisions.push_back(std::move(output));
    }
  }
  if (collisions.empty()) {
    throw std::invalid_argument("URDF has no collision geometry");
  }
  collisions_ = std::move(collisions);
  fixed_geometry_ = {};
  projected_points_.reserve(vertex_count);
}

template<typename NodeT>
void FootprintNode<NodeT>::update()
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!active_) {
    return;
  }
  if (collisions_.empty()) {
    report_failure("no valid robot_description received");
    return;
  }
  try {
    auto & points = projected_points_;
    points.clear();
    element_ends_.clear();
    auto & fixed = fixed_geometry_;
    // Query cached transforms directly; no timeout or dedicated listener thread is needed.
    const tf2::BufferCore & transforms = *buffer_;
    // A common timestamp prevents mixing independently moving links at different times.
    const auto stamp = this->now();
    auto query = stamp;
    bool dynamic_transform = false;
    for (auto & collision : collisions_) {
      if (collision.frame == base_frame_) {
        continue;
      }
      const auto latest = transforms.lookupTransform(
        base_frame_, collision.frame, tf2::TimePointZero);
      const rclcpp::Time latest_stamp(latest.header.stamp, this->get_clock()->get_clock_type());
      if (collision.fixed) {
        const bool cacheable = latest_stamp.nanoseconds() == 0;
        if (cacheable != collision.cacheable ||
          (cacheable && latest.transform != collision.static_transform))
        {
          fixed.valid = false;
          collision.cacheable = cacheable;
          collision.static_transform = latest.transform;
        }
      }
      // TF returns zero for entirely static chains, which never expire.
      if (latest_stamp.nanoseconds() != 0) {
        const double age = (stamp - latest_stamp).seconds();
        // Clock skew can put TF slightly ahead. Apply the same limit in both directions.
        if (age < -transform_tolerance_) {
          throw std::runtime_error(
                  "Collision TF for " + collision.frame + " is " +
                  std::to_string(-age) + " s ahead of the node clock; transform_tolerance=" +
                  std::to_string(transform_tolerance_) +
                  " s; check clock synchronization and use_sim_time");
        }
        if (age > transform_tolerance_) {
          throw std::runtime_error(
                  "Collision TF for " + collision.frame + " is " +
                  std::to_string(age) + " s old; transform_tolerance=" +
                  std::to_string(transform_tolerance_) + " s");
        }
        if (!dynamic_transform || latest_stamp < query) {
          query = latest_stamp;
        }
        dynamic_transform = true;
      }
    }
    const auto query_time = tf2::TimePoint(std::chrono::nanoseconds(query.nanoseconds()));
    const bool rebuild = !fixed.valid || fixed.concave != enable_concave_ ||
      fixed.padding != footprint_padding_;
    std::vector<Point> fixed_points;
    std::vector<std::size_t> fixed_ends;
    for (const auto & collision : collisions_) {
      if (collision.cacheable && !rebuild) {
        continue;
      }
      const auto pose = collision.cacheable ? collision.static_transform :
        transforms.lookupTransform(base_frame_, collision.frame, query_time).transform;
      const auto & q = pose.rotation;
      const auto & t = pose.translation;
      const tf2::Transform transform(
        tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(t.x, t.y, t.z));
      auto & projected = collision.cacheable ? fixed_points : points;
      if (enable_concave_) {
        auto & ends = collision.cacheable ? fixed_ends : element_ends_;
        for (const auto end : collision.element_ends) {
          ends.push_back(projected.size() + end);
        }
      }
      // Each descendant has its own base-relative TF. Never cull an entire subtree.
      const bool enclosed = !enable_concave_ && !rebuild && fixed.has_hull &&
        !collision.box_corners.empty() &&
        box_inside_hull(collision.box_corners, transform, fixed.hull);
      if (!enclosed) {
        for (const auto & vertex : collision.vertices) {
          const auto p = transform * vertex;
          projected.push_back({p.x(), p.y()});
        }
      }
      // A rotating sphere has the same silhouette. Only its center follows TF.
      for (const auto & sphere : collision.spheres) {
        const auto center = transform * sphere.center;
        for (const auto & p : unit_ring_) {
          projected.push_back({center.x() + sphere.radius * p.x, center.y() + sphere.radius * p.y});
        }
      }
    }
    if (rebuild) {
      fixed = {};
      if (!fixed_points.empty()) {
        if (enable_concave_) {
          fixed.outline = prepare_union(fixed_points, fixed_ends, footprint_padding_);
        }
        try {
          fixed.hull = convex_hull(fixed_points);
          fixed.has_hull = true;
        } catch (const std::invalid_argument &) {
          // A line or point can still contribute to the combined hull.
          fixed.hull = std::move(fixed_points);
        }
      }
      fixed.padding = footprint_padding_;
      fixed.concave = enable_concave_;
      fixed.valid = true;
    }
    std::vector<Point> outline;
    if (enable_concave_) {
      outline = concave_outline(points, element_ends_, footprint_padding_, fixed.outline.get());
      if (outline.empty() && !using_convex_fallback_) {
        RCLCPP_WARN(
          this->get_logger(),
          "Cannot form a single valid collision outline; using the convex footprint");
      } else if (!outline.empty() && using_convex_fallback_) {
        RCLCPP_INFO(this->get_logger(), "Collision outline restored; ending convex fallback");
      }
    }
    using_convex_fallback_ = enable_concave_ && outline.empty();
    const auto * footprint = &outline;
    if (outline.empty()) {
      points.insert(points.end(), fixed.hull.begin(), fixed.hull.end());
      convex_hull(points, hull_);
      footprint = &hull_;
      if (footprint_padding_ > 0.0) {
        pad_convex_polygon(hull_, footprint_padding_, padded_hull_);
        footprint = &padded_hull_;
      }
    }
    geometry_msgs::msg::Polygon polygon;
    polygon.points.reserve(footprint->size());
    for (const auto & point : *footprint) {
      geometry_msgs::msg::Point32 p;
      p.x = static_cast<float>(point.x);
      p.y = static_cast<float>(point.y);
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
        throw std::runtime_error("Footprint coordinates exceed Polygon float32 range");
      }
      polygon.points.push_back(p);
    }
    if (publish_stamped_footprint_) {
      auto message = std::make_unique<geometry_msgs::msg::PolygonStamped>();
      message->header.frame_id = base_frame_;
      message->header.stamp = query;
      message->polygon = std::move(polygon);
      stamped_publisher_->publish(std::move(message));
    } else {
      publisher_->publish(std::make_unique<geometry_msgs::msg::Polygon>(std::move(polygon)));
    }
    report_success();
  } catch (const std::exception & error) {
    report_failure(error.what());
  }
}

template<typename NodeT>
void FootprintNode<NodeT>::report_failure(const std::string & reason)
{
  const auto now = std::chrono::steady_clock::now();
  if (!publication_blocked_) {
    publication_blocked_ = true;
    blocked_since_ = now;
    // This grace period affects logging only: invalid footprints are always withheld.
    next_warning_ = now + std::chrono::seconds(published_once_ ? 5 : 2);
    if (published_once_) {
      RCLCPP_WARN(this->get_logger(), "Footprint publishing interrupted: %s", reason.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "Waiting for first valid footprint: %s", reason.c_str());
    }
  } else if (now >= next_warning_) {
    const double duration = std::chrono::duration<double>(now - blocked_since_).count();
    RCLCPP_WARN(
      this->get_logger(), "Footprint still withheld after %.1f s: %s",
      duration, reason.c_str());
    next_warning_ = now + std::chrono::seconds(5);
  }
}

template<typename NodeT>
void FootprintNode<NodeT>::report_success()
{
  if (publication_blocked_) {
    const double duration = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - blocked_since_).count();
    RCLCPP_INFO(
      this->get_logger(), "Footprint publishing %s after %.2f s; geometry and TF valid",
      published_once_ ? "resumed" : "started", duration);
  } else if (!published_once_) {
    RCLCPP_INFO(this->get_logger(), "Footprint publishing started; geometry and TF valid");
  }
  published_once_ = true;
  publication_blocked_ = false;
}

template<typename NodeT>
void FootprintNode<NodeT>::reset_timer()
{
  if (timer_) {
    timer_->cancel();
  }
  timer_ = this->create_wall_timer(
    std::chrono::duration<double>(1.0 / publish_rate_), [this]() {update();});
}

template<typename NodeT>
void FootprintNode<NodeT>::activate_runtime()
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if constexpr (std::is_same_v<NodeT, rclcpp_lifecycle::LifecycleNode>) {
    if (stamped_publisher_) {
      stamped_publisher_->on_activate();
    } else {
      publisher_->on_activate();
    }
  }
  published_once_ = false;
  using_convex_fallback_ = false;
  publication_blocked_ = false;
  active_ = true;
  reset_timer();
}

template<typename NodeT>
void FootprintNode<NodeT>::deactivate_runtime()
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  active_ = false;
  timer_.reset();
  if constexpr (std::is_same_v<NodeT, rclcpp_lifecycle::LifecycleNode>) {
    if (publisher_) {
      publisher_->on_deactivate();
    }
    if (stamped_publisher_) {
      stamped_publisher_->on_deactivate();
    }
  }
}

template<typename NodeT>
void FootprintNode<NodeT>::cleanup_runtime()
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  deactivate_runtime();
  description_subscription_.reset();
  listener_.reset();
  buffer_.reset();
  publisher_.reset();
  stamped_publisher_.reset();
  collisions_.clear();
  fixed_geometry_ = {};
  element_ends_.clear();
  std::vector<Point>().swap(projected_points_);
  std::vector<Point>().swap(hull_);
  std::vector<Point>().swap(padded_hull_);
}

template class FootprintNode<rclcpp::Node>;
template class FootprintNode<rclcpp_lifecycle::LifecycleNode>;

DynamicFootprint::DynamicFootprint(const rclcpp::NodeOptions & options)
: FootprintNode<rclcpp::Node>(options)
{
  configure_runtime();
  activate_runtime();
}

DynamicFootprintLifecycle::DynamicFootprintLifecycle(const rclcpp::NodeOptions & options)
: FootprintNode<rclcpp_lifecycle::LifecycleNode>(options)
{
  preshutdown_callback_ = std::make_unique<rclcpp::PreShutdownCallbackHandle>(
    get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [this]() {
        // The executor may still be in a TF callback. The destructor releases the TF buffer.
        std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
        deactivate_runtime();
        bond_.reset();
      }));
}

DynamicFootprintLifecycle::~DynamicFootprintLifecycle()
{
  get_node_base_interface()->get_context()->remove_pre_shutdown_callback(*preshutdown_callback_);
  cleanup_runtime();
  bond_.reset();
}

DynamicFootprintLifecycle::CallbackReturn DynamicFootprintLifecycle::on_configure(
  const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
  try {
    configure_runtime();
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "Configuration failed: %s", error.what());
    cleanup_runtime();
    return CallbackReturn::FAILURE;
  }
}

DynamicFootprintLifecycle::CallbackReturn DynamicFootprintLifecycle::on_activate(
  const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
  try {
    bond_ = std::make_shared<bond::Bond>(
      "bond", get_name(), get_node_base_interface(), get_node_logging_interface(),
      get_node_parameters_interface(), get_node_timers_interface(), get_node_topics_interface());
    bond_->setHeartbeatPeriod(0.1);
    bond_->setHeartbeatTimeout(4.0);
    bond_->start();
    activate_runtime();
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "Activation failed: %s", error.what());
    deactivate_runtime();
    bond_.reset();
    return CallbackReturn::FAILURE;
  }
}

DynamicFootprintLifecycle::CallbackReturn DynamicFootprintLifecycle::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
  deactivate_runtime();
  bond_.reset();
  return CallbackReturn::SUCCESS;
}

DynamicFootprintLifecycle::CallbackReturn DynamicFootprintLifecycle::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
  cleanup_runtime();
  bond_.reset();
  return CallbackReturn::SUCCESS;
}

DynamicFootprintLifecycle::CallbackReturn DynamicFootprintLifecycle::on_shutdown(
  const rclcpp_lifecycle::State & state)
{
  return on_cleanup(state);
}

DynamicFootprintLifecycle::CallbackReturn DynamicFootprintLifecycle::on_error(
  const rclcpp_lifecycle::State & state)
{
  return on_cleanup(state);
}
}  // namespace nav2_dynamic_footprint

RCLCPP_COMPONENTS_REGISTER_NODE(nav2_dynamic_footprint::DynamicFootprint)
RCLCPP_COMPONENTS_REGISTER_NODE(nav2_dynamic_footprint::DynamicFootprintLifecycle)
