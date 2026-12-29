#include "topographic_planner/action_server.hpp"

#include <cmath>

#include <nav2_util/geometry_utils.hpp>
#include <nav2_util/node_utils.hpp>
#include <nav2_util/robot_utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "topographic_planner/pathfinder.hpp"
#include "topographic_planner/smoother.hpp"

namespace {

constexpr const char* node_name = "topographic_planner_node";
constexpr const char* action_name = "compute_path_to_pose";
constexpr const char* grid_map_topic = "grid_map";
constexpr const char* plan_topic = "plan";
constexpr const char* search_tree_topic = "search_tree";

// ROS param names
constexpr const char* param_weight_grad = "weight_grad";
constexpr const char* param_weight_xy_dist = "weight_xy_dist";
constexpr const char* param_weight_trav = "weight_trav";
constexpr const char* param_weight_heuristic = "weight_heuristic";
constexpr const char* param_max_gradient = "max_gradient";
constexpr const char* param_elev_layer_name = "elevation_layer_name";
constexpr const char* param_trav_layer_name = "traversability_layer_name";
constexpr const char* param_robot_base_frame = "robot_base_frame";
constexpr const char* param_publish_search_tree = "publish_search_tree";

// Smoother ROS param names
constexpr const char* param_smoother_enabled = "smoother.enabled";
constexpr const char* param_smoother_w_data = "smoother.w_data";
constexpr const char* param_smoother_w_smooth = "smoother.w_smooth";
constexpr const char* param_smoother_w_trav = "smoother.w_trav";
constexpr const char* param_smoother_w_slope = "smoother.w_slope";
constexpr const char* param_smoother_max_iterations = "smoother.max_iterations";
constexpr const char* param_smoother_tolerance = "smoother.tolerance";
constexpr const char* param_smoother_max_step_ratio = "smoother.max_step_ratio";
constexpr const char* param_smoother_max_trav_increase =
    "smoother.max_trav_increase";

// ROS param default values
constexpr double default_weight_grad = 1.26;
constexpr double default_weight_xy_dist = 1.34;
constexpr double default_weight_trav = 0.00706;
constexpr double default_weight_heuristic = 3.5;
constexpr double default_max_gradient = 0.577;  // tan(30 deg)
constexpr const char* default_elev_layer_name = "elevation";
constexpr const char* default_trav_layer_name = "traversability";
constexpr const char* default_robot_base_frame = "base_link";
constexpr bool default_publish_search_tree = false;
constexpr bool default_smoother_enabled = true;

constexpr double tf_timeout_sec = 1.0;
constexpr double search_tree_line_width_m = 0.05;

/** Converts `pathfinder::Result` to `ComputePathToPose::Result` */
uint16_t to_action_result(pathfinder::Result result) {
  switch (result) {
    case pathfinder::Result::FoundPath:
      return nav2_msgs::action::ComputePathToPose::Result::NONE;
    case pathfinder::Result::NoPath:
      return nav2_msgs::action::ComputePathToPose::Result::NO_VALID_PATH;
    case pathfinder::Result::StartOutsideMap:
      return nav2_msgs::action::ComputePathToPose::Result::START_OUTSIDE_MAP;
    case pathfinder::Result::StartOccupied:
      return nav2_msgs::action::ComputePathToPose::Result::START_OCCUPIED;
    case pathfinder::Result::GoalOutsideMap:
      return nav2_msgs::action::ComputePathToPose::Result::GOAL_OUTSIDE_MAP;
    case pathfinder::Result::GoalOccupied:
      return nav2_msgs::action::ComputePathToPose::Result::GOAL_OCCUPIED;
    case pathfinder::Result::MissingLayer:
      return nav2_msgs::action::ComputePathToPose::Result::UNKNOWN;
    case pathfinder::Result::Cancelled:
      return nav2_msgs::action::ComputePathToPose::Result::NONE;
    default:
      return nav2_msgs::action::ComputePathToPose::Result::UNKNOWN;
  }
}

/** Converts `pathfinder::Result` to a descriptive error message */
std::string to_error_message(pathfinder::Result result) {
  switch (result) {
    case pathfinder::Result::FoundPath:
    case pathfinder::Result::Cancelled:
      return "";
    case pathfinder::Result::NoPath:
      return "No valid path found from start to goal";
    case pathfinder::Result::StartOutsideMap:
      return "Start pose is outside grid map bounds";
    case pathfinder::Result::StartOccupied:
      return "Start pose is in a lethal or unobserved grid cell";
    case pathfinder::Result::GoalOutsideMap:
      return "Goal pose is outside grid map bounds";
    case pathfinder::Result::GoalOccupied:
      return "Goal pose is in a lethal or unobserved grid cell";
    case pathfinder::Result::MissingLayer:
      return "Grid map is missing required elevation or traversability layer";
    default:
      return "Unknown pathfinding error";
  }
}

/** Samples elevation at a world position (bilinear with nearest-cell fallback) */
double sample_elevation(const grid_map::GridMap& map,
                        const std::string& elev_layer,
                        const grid_map::Position& pos) {
  if (!map.exists(elev_layer) || !map.isInside(pos)) {
    return 0.0;
  }

  float z = map.atPosition(elev_layer, pos,
                           grid_map::InterpolationMethods::INTER_LINEAR);
  if (std::isfinite(z)) {
    return static_cast<double>(z);
  }

  z = map.atPosition(elev_layer, pos,
                     grid_map::InterpolationMethods::INTER_NEAREST);
  return std::isfinite(z) ? static_cast<double>(z) : 0.0;
}

/** Converts a `pathfinder::Path` to `nav_msgs::msg::Path` */
nav_msgs::msg::Path to_ros_path(
    const pathfinder::Path& pf_path, const grid_map::GridMap& map,
    const std::string& elev_layer, const std::string& frame_id,
    const rclcpp::Time& stamp,
    const geometry_msgs::msg::Quaternion& goal_orientation) {
  nav_msgs::msg::Path ros_path;
  ros_path.header.frame_id = frame_id;
  ros_path.header.stamp = stamp;

  for (size_t i = 0; i < pf_path.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = ros_path.header;
    pose.pose.position.x = pf_path[i].x();
    pose.pose.position.y = pf_path[i].y();
    pose.pose.position.z = sample_elevation(map, elev_layer, pf_path[i]);

    if (i < pf_path.size() - 1) {
      double yaw = std::atan2(pf_path[i + 1].y() - pf_path[i].y(),
                              pf_path[i + 1].x() - pf_path[i].x());
      pose.pose.orientation =
          nav2_util::geometry_utils::orientationAroundZAxis(yaw);
    } else {
      pose.pose.orientation = goal_orientation;
    }

    ros_path.poses.push_back(pose);
  }
  return ros_path;
}

}  // namespace

namespace topographic_planner {

TopographicPlannerNode::TopographicPlannerNode(
    const rclcpp::NodeOptions& options)
    : nav2_util::LifecycleNode(node_name, "", options) {}

TopographicPlannerNode::~TopographicPlannerNode() = default;

nav2_util::CallbackReturn TopographicPlannerNode::on_configure(
    const rclcpp_lifecycle::State& /*state*/
) {
  RCLCPP_INFO_STREAM(get_logger(), "Configuring " << node_name << "...");

  auto declare_param = [this](const std::string& name, auto default_value) {
    nav2_util::declare_parameter_if_not_declared(
        this, name, rclcpp::ParameterValue(default_value));
  };

  declare_param(param_weight_grad, default_weight_grad);
  declare_param(param_weight_xy_dist, default_weight_xy_dist);
  declare_param(param_weight_trav, default_weight_trav);
  declare_param(param_weight_heuristic, default_weight_heuristic);
  declare_param(param_max_gradient, default_max_gradient);
  declare_param(param_elev_layer_name, default_elev_layer_name);
  declare_param(param_trav_layer_name, default_trav_layer_name);
  declare_param(param_robot_base_frame, default_robot_base_frame);
  declare_param(param_publish_search_tree, default_publish_search_tree);

  // Reuse smoother::Config's member defaults as the single C++ source of truth
  const smoother::Config default_smoother;
  declare_param(param_smoother_enabled, default_smoother_enabled);
  declare_param(param_smoother_w_data,
                static_cast<double>(default_smoother.w_data));
  declare_param(param_smoother_w_smooth,
                static_cast<double>(default_smoother.w_smooth));
  declare_param(param_smoother_w_trav,
                static_cast<double>(default_smoother.w_trav));
  declare_param(param_smoother_w_slope,
                static_cast<double>(default_smoother.w_slope));
  declare_param(param_smoother_max_iterations,
                static_cast<int>(default_smoother.max_iterations));
  declare_param(param_smoother_tolerance,
                static_cast<double>(default_smoother.tolerance));
  declare_param(param_smoother_max_step_ratio,
                static_cast<double>(default_smoother.max_step_ratio));
  declare_param(param_smoother_max_trav_increase,
                static_cast<double>(default_smoother.max_trav_increase));

  // Retrieves params
  get_parameter(param_weight_grad, config_.weights.grad);
  get_parameter(param_weight_xy_dist, config_.weights.xy_dist);
  get_parameter(param_weight_trav, config_.weights.trav);
  get_parameter(param_weight_heuristic, config_.weights.heuristic);
  get_parameter(param_max_gradient, config_.weights.max_grad);
  get_parameter(param_elev_layer_name, config_.elev_layer);
  get_parameter(param_trav_layer_name, config_.trav_layer);
  get_parameter(param_robot_base_frame, robot_base_frame_);
  get_parameter(param_publish_search_tree, publish_search_tree_);

  int smoother_max_iterations = 0;
  get_parameter(param_smoother_enabled, smoother_enabled_);
  get_parameter(param_smoother_w_data, smoother_config_.w_data);
  get_parameter(param_smoother_w_smooth, smoother_config_.w_smooth);
  get_parameter(param_smoother_w_trav, smoother_config_.w_trav);
  get_parameter(param_smoother_w_slope, smoother_config_.w_slope);
  get_parameter(param_smoother_max_iterations, smoother_max_iterations);
  get_parameter(param_smoother_tolerance, smoother_config_.tolerance);
  get_parameter(param_smoother_max_step_ratio, smoother_config_.max_step_ratio);
  get_parameter(param_smoother_max_trav_increase,
                smoother_config_.max_trav_increase);

  smoother_config_.max_iterations =
      smoother_max_iterations > 0
          ? static_cast<uint32_t>(smoother_max_iterations)
          : 0u;
  smoother_config_.max_grad = config_.weights.max_grad;
  smoother_config_.elev_layer = config_.elev_layer;
  smoother_config_.trav_layer = config_.trav_layer;

  // tf2 buffer and listener for transforming start/goal poses.
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Map subscription
  map_sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
      grid_map_topic, rclcpp::QoS(1).transient_local(),
      std::bind(&TopographicPlannerNode::map_callback, this,
                std::placeholders::_1));

  // Planned path publisher (Nav2 planner_server convention)
  plan_pub_ = create_publisher<nav_msgs::msg::Path>(plan_topic, 1);

  // Search tree debug publisher
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      search_tree_topic, 1);

  // Compute path action
  action_server_ =
      std::make_unique<nav2_util::SimpleActionServer<ComputePathToPose>>(
          this, action_name, std::bind(&TopographicPlannerNode::execute, this));

  // Callback for checking cancellation
  config_.abort_check_callback = [this]() {
    return action_server_->is_cancel_requested() ||
           action_server_->is_preempt_requested();
  };

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn TopographicPlannerNode::on_activate(
    const rclcpp_lifecycle::State& /*state*/
) {
  RCLCPP_INFO_STREAM(get_logger(), "Activating " << node_name << "...");
  plan_pub_->on_activate();
  marker_pub_->on_activate();
  action_server_->activate();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn TopographicPlannerNode::on_deactivate(
    const rclcpp_lifecycle::State& /*state*/
) {
  RCLCPP_INFO_STREAM(get_logger(), "Deactivating " << node_name << "...");
  plan_pub_->on_deactivate();
  marker_pub_->on_deactivate();
  action_server_->deactivate();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn TopographicPlannerNode::on_cleanup(
    const rclcpp_lifecycle::State& /*state*/
) {
  RCLCPP_INFO_STREAM(get_logger(), "Cleaning up " << node_name << "...");
  action_server_.reset();
  map_sub_.reset();
  plan_pub_.reset();
  marker_pub_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();

  std::lock_guard<std::mutex> lock(map_mutex_);
  cached_map_.reset();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn TopographicPlannerNode::on_shutdown(
    const rclcpp_lifecycle::State& /*state*/
) {
  RCLCPP_INFO_STREAM(get_logger(), "Shutting down " << node_name << "...");
  return nav2_util::CallbackReturn::SUCCESS;
}

void TopographicPlannerNode::map_callback(
    const grid_map_msgs::msg::GridMap::SharedPtr msg) {
  // Build a fresh GridMap so stale layers from previous maps are not retained,
  // and keep deserialization outside map_mutex_.
  auto new_map = std::make_shared<grid_map::GridMap>();
  grid_map::GridMapRosConverter::fromMessage(*msg, *new_map);

  std::lock_guard<std::mutex> lock(map_mutex_);
  cached_map_ = std::move(new_map);
  map_frame_id_ = msg->header.frame_id;
}

void TopographicPlannerNode::publish_search_tree_markers(
    const std::vector<geometry_msgs::msg::Point>& edge_points,
    const std::string& frame_id) {
  if (!marker_pub_ || marker_pub_->get_subscription_count() == 0) {
    return;
  }

  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = now();
  marker.ns = search_tree_topic;
  marker.id = 0;

  if (edge_points.empty()) {
    marker.action = visualization_msgs::msg::Marker::DELETE;
  } else {
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = search_tree_line_width_m;
    marker.color.a = 1.0;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;
    marker.points = edge_points;
  }

  marker_array.markers.push_back(std::move(marker));
  marker_pub_->publish(marker_array);
}

bool TopographicPlannerNode::transform_pose_to_frame(
    const geometry_msgs::msg::PoseStamped& input_pose,
    const std::string& target_frame, const std::string& pose_name,
    geometry_msgs::msg::PoseStamped& output_pose) {
  try {
    // Checks if tf is available.
    if (!tf_buffer_->canTransform(target_frame, input_pose.header.frame_id,
                                  tf2::TimePointZero,
                                  tf2::durationFromSec(tf_timeout_sec))) {
      RCLCPP_ERROR_STREAM(get_logger(), "Could not transform "
                                            << pose_name << " to map frame '"
                                            << target_frame << "' from frame '"
                                            << input_pose.header.frame_id
                                            << "'");
      return false;
    }

    // Performs the transformation.
    tf_buffer_->transform(input_pose, output_pose, target_frame);
    return true;

  } catch (const tf2::TransformException& ex) {
    RCLCPP_ERROR_STREAM(get_logger(), "TF exception transforming "
                                          << pose_name << ": " << ex.what());
    return false;
  }
}

void TopographicPlannerNode::execute() {
  auto result = std::make_shared<ComputePathToPose::Result>();
  auto goal = action_server_->get_current_goal();

  // Makes a stable copy of the most recent cached map.
  std::shared_ptr<grid_map::GridMap> map_copy;
  std::string map_frame;
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    if (!cached_map_) {
      RCLCPP_ERROR_STREAM(get_logger(), "No grid map received yet!");
      result->error_code = ComputePathToPose::Result::UNKNOWN;
      result->error_msg = "No grid map received yet";
      action_server_->terminate_current(result);
      return;
    }
    map_copy = std::make_shared<grid_map::GridMap>(*cached_map_);
    map_frame = map_frame_id_;
  }

  // Resolves start pose (explicit goal->start or current robot pose via TF)
  // and transforms goal pose to the map frame.
  geometry_msgs::msg::PoseStamped start_pose, goal_pose;
  if (goal->use_start) {
    if (!transform_pose_to_frame(goal->start, map_frame, "start", start_pose)) {
      result->error_code = ComputePathToPose::Result::TF_ERROR;
      result->error_msg = "Failed to transform start pose to map frame";
      action_server_->terminate_current(result);
      return;
    }
  } else {
    if (!nav2_util::getCurrentPose(start_pose, *tf_buffer_, map_frame,
                                   robot_base_frame_, tf_timeout_sec)) {
      RCLCPP_ERROR_STREAM(get_logger(),
                          "Could not get current robot pose in map frame '"
                              << map_frame << "' from base frame '"
                              << robot_base_frame_ << "'");
      result->error_code = ComputePathToPose::Result::TF_ERROR;
      result->error_msg = "Failed to get current robot pose from TF";
      action_server_->terminate_current(result);
      return;
    }
  }

  if (!transform_pose_to_frame(goal->goal, map_frame, "goal", goal_pose)) {
    result->error_code = ComputePathToPose::Result::TF_ERROR;
    result->error_msg = "Failed to transform goal pose to map frame";
    action_server_->terminate_current(result);
    return;
  }

  // Converts ROS pose to Position for easier maths.
  grid_map::Position start_pos(start_pose.pose.position.x,
                               start_pose.pose.position.y);
  grid_map::Position dest_pos(goal_pose.pose.position.x,
                              goal_pose.pose.position.y);

  // Only attach search-tree callback when explicitly enabled and subscribed,
  // avoiding all debug overhead during normal operation.
  pathfinder::Config search_config = config_;
  std::vector<geometry_msgs::msg::Point> tree_edge_points;
  const bool record_tree = publish_search_tree_ && marker_pub_ &&
                           marker_pub_->get_subscription_count() > 0;
  if (record_tree) {
    search_config.visualization_callback =
        [&tree_edge_points, &map_copy,
         &elev_layer = search_config.elev_layer](const grid_map::Position& p1,
                                                 const grid_map::Position& p2,
                                                 int /*type*/) {
          geometry_msgs::msg::Point pt1;
          pt1.x = p1.x();
          pt1.y = p1.y();
          pt1.z = sample_elevation(*map_copy, elev_layer, p1);

          geometry_msgs::msg::Point pt2;
          pt2.x = p2.x();
          pt2.y = p2.y();
          pt2.z = sample_elevation(*map_copy, elev_layer, p2);

          tree_edge_points.push_back(pt1);
          tree_edge_points.push_back(pt2);
        };
  }

  // Performs search and optional smoothing, timed with a monotonic steady clock
  // so planning_time is unaffected by use_sim_time or system clock jumps.
  const auto plan_start_time = steady_clock_.now();
  pathfinder::Path path;
  pathfinder::Result pf_result =
      pathfinder_.search(*map_copy, search_config, start_pos, dest_pos, path);

  if (record_tree) {
    publish_search_tree_markers(tree_edge_points, map_frame);
  }

  if (pf_result == pathfinder::Result::Cancelled) {
    RCLCPP_INFO_STREAM(get_logger(), "Pathfinder search cancelled.");
    action_server_->terminate_current(result);
    return;
  }

  if (pf_result != pathfinder::Result::FoundPath) {
    if (pf_result == pathfinder::Result::MissingLayer) {
      RCLCPP_ERROR_STREAM(get_logger(),
                          "Grid map is missing required layer '"
                              << config_.elev_layer << "' or '"
                              << config_.trav_layer << "'");
    }
    result->error_code = to_action_result(pf_result);
    result->error_msg = to_error_message(pf_result);
    action_server_->terminate_current(result);
    return;
  }

  // Smooths the path if enabled.
  if (smoother_enabled_ && smoother_config_.max_iterations > 0) {
    smoother::smooth(*map_copy, smoother_config_, path);
  }

  result->planning_time = steady_clock_.now() - plan_start_time;
  result->path = to_ros_path(path, *map_copy, config_.elev_layer, map_frame,
                             now(), goal_pose.pose.orientation);
  if (plan_pub_ && plan_pub_->get_subscription_count() > 0) {
    plan_pub_->publish(result->path);
  }
  action_server_->succeeded_current(result);
}

}  // namespace topographic_planner
