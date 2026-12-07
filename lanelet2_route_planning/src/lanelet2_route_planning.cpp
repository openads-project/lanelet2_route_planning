// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <functional>
#include <limits>
#include <thread>
#include <tuple>
#include <unordered_set>
#include <utility>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <omp.h>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <perception_msgs/msg/ego_data.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <route_planning_msgs_utils/route_access.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_perception_msgs/tf2_perception_msgs.hpp>

#include "lanelet2_route_planning/conversions.hpp"
#include "lanelet2_route_planning/geometry.hpp"
#include "lanelet2_route_planning/lanelet2_route_planning.hpp"
#include "lanelet2_route_planning/utils.hpp"

namespace lanelet2_route_planning {

Lanelet2RoutePlanning::Lanelet2RoutePlanning() : Node("lanelet2_route_planning"), diagnostic_updater_(this) {
  this->declareAndLoadParameter("ll2_map_server_name", ll2_map_server_name_, "Name of lanelet2_map_server node", false, false,
                                true);
  this->declareAndLoadParameter("publish_frequency", publish_frequency_, "Frequency of route publication [Hz]", true, false,
                                false, 0.1, 20.0);
  this->declareAndLoadParameter("publish_frequency_global", publish_frequency_global_,
                                "Frequency of global route publication [Hz]", true, false, false, 0.1, 20.0);
  this->declareAndLoadParameter("action_feedback_frequency", action_feedback_frequency_,
                                "Frequency of action feedback publication [Hz]", true, false, false, 0.1, 20.0);
  this->declareAndLoadParameter("sampling_distance", sampling_distance_, "Distance between resampled points along route [m]",
                                true, false, false, 0.1, 3.0);
  this->declareAndLoadParameter("sampling_max_lateral_error_global", sampling_max_lateral_error_global_,
                                "Maximum lateral error of the adaptively sampled global reference line [m]", true, false, false,
                                0.0, 100.0);
  this->declareAndLoadParameter("project_destination_to_reference_line", project_destination_to_reference_line_,
                                "Whether to project destination to reference line", true, false, false);
  this->declareAndLoadParameter("destination_distance_threshold", destination_distance_threshold_,
                                "Distance to destination where destination is considered reached [m]", true, false, false, 0.1,
                                200.0);
  this->declareAndLoadParameter(
      "required_traveled_distance_proportion", required_traveled_distance_proportion_,
      "Proportion of route length that must have been traveled before considering destination reached [0..1]", true, false, false,
      0.0, 1.0);
  this->declareAndLoadParameter(
      "enrich_route_ahead_ego_distance", enrich_route_ahead_ego_distance_,
      "Distance ahead of ego position where global route is enriched with more information [m] (negative=unlimited)", true, false,
      false, -1.0, 1000.0);
  this->declareAndLoadParameter(
      "enrich_route_behind_ego_distance", enrich_route_behind_ego_distance_,
      "Distance behind ego position where global route is enriched with more information [m] (negative=unlimited)", true, false,
      false, -1.0, 1000.0);
  this->declareAndLoadParameter("route_undershoot_distance", route_undershoot_distance_,
                                "Undershoot route by this distance before ego position [m]", true, false, false, 0.0, 50.0);
  this->declareAndLoadParameter("route_overshoot_distance", route_overshoot_distance_,
                                "Overshoot route by this distance behind destination [m]", true, false, false, 0.0, 100.0);
  this->declareAndLoadParameter("max_drivable_space_radius", max_drivable_space_radius_,
                                "Maximum distance to left/right drivable space bounds, if not otherwise restricted [m]", true,
                                false, false, 3.0, 100.0);
  this->declareAndLoadParameter("max_num_threads", max_num_threads_,
                                "Maximum number of threads for parallel processing (0=max available)", true, false, false, 0,
                                omp_get_max_threads(), 1);
  this->declareAndLoadParameter("transform_timeout", transform_timeout_, "How long to wait for a transform to be available [s]",
                                true, false, false, 0.0, 1.0);
  if (enrich_route_ahead_ego_distance_ < 0.0) {
    enrich_route_ahead_ego_distance_ = std::numeric_limits<double>::infinity();
  }
  if (enrich_route_behind_ego_distance_ < 0.0) {
    enrich_route_behind_ego_distance_ = std::numeric_limits<double>::infinity();
  }
  if (max_num_threads_ <= 0) {
    max_num_threads_ = omp_get_max_threads();
  }
  omp_set_num_threads(max_num_threads_);

  this->declareAndLoadParameter("diagnostic_updater.ego_data_diagnostic.min_frequency", ego_data_diagnostic_config_.min_frequency,
                                "Minimum frequency for incoming ego data topic", false, false, false);
  this->declareAndLoadParameter("diagnostic_updater.ego_data_diagnostic.max_frequency", ego_data_diagnostic_config_.max_frequency,
                                "Maximum frequency for incoming ego data topic", false, false, false);
  this->declareAndLoadParameter("diagnostic_updater.ego_data_diagnostic.min_acceptable_timestamp_delta",
                                ego_data_diagnostic_config_.min_acceptable_timestamp_delta,
                                "Minimum acceptable timestamp delta for incoming ego data topic", false, false, false);
  this->declareAndLoadParameter("diagnostic_updater.ego_data_diagnostic.max_acceptable_timestamp_delta",
                                ego_data_diagnostic_config_.max_acceptable_timestamp_delta,
                                "Maximum acceptable timestamp delta for incoming ego data topic", false, false, false);
  this->declareAndLoadParameter("diagnostic_updater.route_timer_diagnostic.min_frequency",
                                route_timer_diagnostic_config_.min_frequency, "Minimum frequency for route timer", false, false,
                                false);
  this->declareAndLoadParameter("diagnostic_updater.route_timer_diagnostic.max_frequency",
                                route_timer_diagnostic_config_.max_frequency, "Maximum frequency for route timer", false, false,
                                false);
  this->declareAndLoadParameter("diagnostic_updater.global_route_timer_diagnostic.min_frequency",
                                global_route_timer_diagnostic_config_.min_frequency, "Minimum frequency for global route timer",
                                false, false, false);
  this->declareAndLoadParameter("diagnostic_updater.global_route_timer_diagnostic.max_frequency",
                                global_route_timer_diagnostic_config_.max_frequency, "Maximum frequency for global route timer",
                                false, false, false);

  this->setup();
}

template <typename T>
void Lanelet2RoutePlanning::declareAndLoadParameter(const std::string& name,
                                                    T& param,
                                                    const std::string& description,
                                                    const bool add_to_auto_reconfigurable_params,
                                                    const bool is_required,
                                                    const bool read_only,
                                                    const std::optional<double>& from_value,
                                                    const std::optional<double>& to_value,
                                                    const std::optional<double>& step_value,
                                                    const std::string& additional_constraints) {
  rcl_interfaces::msg::ParameterDescriptor param_desc;
  param_desc.description = description;
  param_desc.additional_constraints = additional_constraints;
  param_desc.read_only = read_only;

  auto type = rclcpp::ParameterValue(param).get_type();

  if (from_value.has_value() && to_value.has_value()) {
    if constexpr (std::is_integral_v<T>) {
      rcl_interfaces::msg::IntegerRange range;
      range.set__from_value(static_cast<T>(from_value.value())).set__to_value(static_cast<T>(to_value.value()));
      if (step_value.has_value()) range.set__step(static_cast<T>(step_value.value()));
      param_desc.integer_range = {range};
    } else if constexpr (std::is_floating_point_v<T>) {
      rcl_interfaces::msg::FloatingPointRange range;
      range.set__from_value(static_cast<T>(from_value.value())).set__to_value(static_cast<T>(to_value.value()));
      if (step_value.has_value()) range.set__step(static_cast<T>(step_value.value()));
      param_desc.floating_point_range = {range};
    } else {
      RCLCPP_WARN(this->get_logger(), "Parameter type of parameter '%s' does not support specifying a range", name.c_str());
    }
  }

  this->declare_parameter(name, type, param_desc);

  try {
    param = this->get_parameter(name).get_value<T>();
    std::stringstream ss;
    ss << "Loaded parameter '" << name << "': ";
    if constexpr (is_vector_v<T>) {
      ss << "[";
      for (const auto& element : param) ss << element << (&element != &param.back() ? ", " : "");
      ss << "]";
    } else {
      ss << param;
    }
    RCLCPP_INFO_STREAM(this->get_logger(), ss.str());
  } catch (rclcpp::exceptions::ParameterUninitializedException&) {
    if (is_required) {
      RCLCPP_FATAL_STREAM(this->get_logger(), "Missing required parameter '" << name << "', exiting");
      exit(EXIT_FAILURE);
    } else {
      std::stringstream ss;
      ss << "Missing parameter '" << name << "', using default value: ";
      if constexpr (is_vector_v<T>) {
        ss << "[";
        for (const auto& element : param) ss << element << (&element != &param.back() ? ", " : "");
        ss << "]";
      } else {
        ss << param;
      }
      RCLCPP_WARN_STREAM(this->get_logger(), ss.str());
      this->set_parameters({rclcpp::Parameter(name, rclcpp::ParameterValue(param))});
    }
  }

  if (add_to_auto_reconfigurable_params) {
    std::function<void(const rclcpp::Parameter&)> setter = [&param](const rclcpp::Parameter& p) { param = p.get_value<T>(); };
    auto_reconfigurable_params_.push_back(std::make_tuple(name, setter));
  }
}

rcl_interfaces::msg::SetParametersResult Lanelet2RoutePlanning::parametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
  for (const auto& param : parameters) {
    for (auto& auto_reconfigurable_param : auto_reconfigurable_params_) {
      if (param.get_name() == std::get<0>(auto_reconfigurable_param)) {
        std::get<1>(auto_reconfigurable_param)(param);
        RCLCPP_INFO(this->get_logger(), "Reconfigured parameter '%s'", param.get_name().c_str());
        break;
      }
    }
  }

  // parameter-specific reconfigurations
  for (const auto& param : parameters) {
    if (param.get_name() == "publish_frequency") {
      publish_timer_->cancel();
      publish_timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / publish_frequency_),
                                               std::bind(&Lanelet2RoutePlanning::publishTimerCallback, this));
    } else if (param.get_name() == "publish_frequency_global") {
      global_route_publish_timer_->cancel();
      global_route_publish_timer_ =
          this->create_wall_timer(std::chrono::duration<double>(1.0 / publish_frequency_global_),
                                  std::bind(&Lanelet2RoutePlanning::globalRoutePublishTimerCallback, this));
    }
  }
  if (enrich_route_ahead_ego_distance_ < 0.0) {
    enrich_route_ahead_ego_distance_ = std::numeric_limits<double>::infinity();
  }
  if (enrich_route_behind_ego_distance_ < 0.0) {
    enrich_route_behind_ego_distance_ = std::numeric_limits<double>::infinity();
  }
  if (max_num_threads_ <= 0) {
    max_num_threads_ = omp_get_max_threads();
  }
  omp_set_num_threads(max_num_threads_);

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  return result;
}

bool Lanelet2RoutePlanning::checkMap(bool handle_update) {
  bool map_status = ll2_interface_->map_loaded_;
  // update routing graph on map update
  if (handle_update && ll2_interface_->update_pending_ && ll2_interface_->map_loaded_) {
    if (this->buildRoutingGraph()) {
      ll2_interface_->update_pending_ = false;
    }
    map_status = map_status && !ll2_interface_->update_pending_;
  }
  {
    std::scoped_lock lock(health_kv_mutex_);
    health_kv_["map_loaded"] = map_status ? "true" : "false";
  }
  return map_status;
}

void Lanelet2RoutePlanning::setup() {
  // map interface
  ll2_interface_ = std::make_unique<Lanelet2MapInterface>(*this, ll2_map_server_name_);

  // callback for dynamic parameter configuration
  parameters_callback_ =
      this->add_on_set_parameters_callback(std::bind(&Lanelet2RoutePlanning::parametersCallback, this, std::placeholders::_1));

  // tf transform listener
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // publishers
  publisher_route_ = this->create_publisher<route_planning_msgs::msg::Route>("~/route", 1);
  publisher_global_route_ = this->create_publisher<route_planning_msgs::msg::Route>("~/global_route", 1);
  publish_timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / publish_frequency_),
                                           std::bind(&Lanelet2RoutePlanning::publishTimerCallback, this));
  global_route_publish_timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / publish_frequency_global_),
                                                        std::bind(&Lanelet2RoutePlanning::globalRoutePublishTimerCallback, this));
  is_publishing_route_ = false;
  RCLCPP_INFO(this->get_logger(), "Publishing enriched-only route to '%s'", publisher_route_->get_topic_name());
  RCLCPP_INFO(this->get_logger(), "Publishing non-enriched global route to '%s'", publisher_global_route_->get_topic_name());

  // subscribers
  subscriber_ego_data_ = this->create_subscription<perception_msgs::msg::EgoData>(
      "~/ego_data", 1, std::bind(&Lanelet2RoutePlanning::egoDataCallback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", subscriber_ego_data_->get_topic_name());

  // action server for handling action goal requests
  action_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  action_server_ = rclcpp_action::create_server<route_planning_msgs::action::PlanRoute>(
      this, "~/plan_route",
      std::bind(&Lanelet2RoutePlanning::actionHandleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&Lanelet2RoutePlanning::actionHandleCancel, this, std::placeholders::_1),
      std::bind(&Lanelet2RoutePlanning::actionHandleAccepted, this, std::placeholders::_1),
      rcl_action_server_get_default_options(), action_callback_group_);
  RCLCPP_INFO(this->get_logger(), "Action server started");

  // set up health diagnostic publisher and diagnostic updater for monitoring topic frequencies and timestamps
  health_diagnostic_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 1);
  diagnostic_updater_.setHardwareID("none");
  ego_data_diagnostic_ = std::make_unique<diagnostic_updater::TopicDiagnostic>(
      "~/ego_data", diagnostic_updater_,
      diagnostic_updater::FrequencyStatusParam(&ego_data_diagnostic_config_.min_frequency,
                                               &ego_data_diagnostic_config_.max_frequency, 0.0, 1),
      diagnostic_updater::TimeStampStatusParam(ego_data_diagnostic_config_.min_acceptable_timestamp_delta,
                                               ego_data_diagnostic_config_.max_acceptable_timestamp_delta));
  route_timer_diagnostic_ = std::make_unique<diagnostic_updater::HeaderlessTopicDiagnostic>(
      "route_timer", diagnostic_updater_,
      diagnostic_updater::FrequencyStatusParam(&route_timer_diagnostic_config_.min_frequency,
                                               &route_timer_diagnostic_config_.max_frequency, 0.0, 1));
  global_route_timer_diagnostic_ = std::make_unique<diagnostic_updater::HeaderlessTopicDiagnostic>(
      "global_route_timer", diagnostic_updater_,
      diagnostic_updater::FrequencyStatusParam(&global_route_timer_diagnostic_config_.min_frequency,
                                               &global_route_timer_diagnostic_config_.max_frequency, 0.0, 1));
}

bool Lanelet2RoutePlanning::buildRoutingGraph() {
  if (!this->checkMap(false)) {
    RCLCPP_ERROR(this->get_logger(), "Cannot build routing graph, map not loaded by '%s'", ll2_map_server_name_.c_str());
    return false;
  }

  // build vehicle and other traffic participants' routing graphs using traffic rules
  const auto map = ll2_interface_->getMapPtr();
  vehicle_routing_graph_.traffic_rules = getTrafficRules();
  // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-array-to-pointer-decay)
  bicycle_routing_graph_.traffic_rules = getTrafficRules(lanelet::Participants::Bicycle);
  // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-array-to-pointer-decay)
  pedestrian_routing_graph_.traffic_rules = getTrafficRules(lanelet::Participants::Pedestrian);
  for (auto* participant_graph : {&vehicle_routing_graph_, &bicycle_routing_graph_, &pedestrian_routing_graph_}) {
    participant_graph->graph = lanelet::routing::RoutingGraph::build(*map, *participant_graph->traffic_rules);
    const auto errors = participant_graph->graph->checkValidity();
    if (!errors.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to build routing graph for '%s'",
                   participant_graph->traffic_rules->participant().c_str());
      for (const auto& error : errors) {
        RCLCPP_ERROR_STREAM(this->get_logger(), error);
      }
      if (participant_graph == &vehicle_routing_graph_) {
        return false;
      }
      participant_graph->graph.reset();
    }
  }

  RCLCPP_INFO(this->get_logger(), "Successfully built vehicle routing graph");
  return true;
}

void Lanelet2RoutePlanning::egoDataCallback(const perception_msgs::msg::EgoData::SharedPtr msg) {
  ego_data_diagnostic_->tick(msg->header.stamp);

  if (!this->checkMap(false)) {
    return;
  }

  // transform ego data to map frame
  if (msg->header.frame_id != ll2_interface_->map_frame_id_) {
    try {
      latest_ego_data_ = tf_buffer_->transform(*msg, ll2_interface_->map_frame_id_, tf2::durationFromSec(transform_timeout_));
    } catch (tf2::TransformException& ex) {
      std::stringstream ss;
      ss << "Could not transform ego data from frame '" << msg->header.frame_id << "' to frame '" << ll2_interface_->map_frame_id_
         << "': " << ex.what();
      RCLCPP_ERROR_STREAM(this->get_logger(), ss.str());
      {
        std::scoped_lock lock(health_kv_mutex_);
        health_kv_["latest_error"] = ss.str();
      }
    }
  } else {
    latest_ego_data_ = *msg;
  }

  // recompute local route
  if (is_publishing_route_) {
    auto t0 = std::chrono::steady_clock::now();
    this->buildEnrichedRouteMessage();
    auto t1 = std::chrono::steady_clock::now();
    auto dt = std::chrono::duration_cast<std::chrono::duration<double>>(t1 - t0).count();
    RCLCPP_DEBUG(this->get_logger(), "Recomputed route (%.3fs)", dt);
    {
      std::scoped_lock lock(health_kv_mutex_);
      health_kv_["dt_buildEnrichedRouteMessage"] = std::to_string(dt);
    }
  }
}

void Lanelet2RoutePlanning::publishTimerCallback() {
  route_timer_diagnostic_->tick();
  if (is_publishing_route_ && has_enriched_route_) {
    publisher_route_->publish(latest_route_msg_);
  }

  // check health
  unsigned char health_status = diagnostic_msgs::msg::DiagnosticStatus::OK;
  std::string health_msg = "OK";
  std::map<std::string, std::string> health_kv_snapshot;
  {
    std::scoped_lock lock(health_kv_mutex_);
    health_kv_snapshot = health_kv_;
  }
  if (health_kv_snapshot.count("map_loaded") > 0 && health_kv_snapshot["map_loaded"] == "false") {
    // map not loaded
    health_status = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    health_msg = "Map not loaded";
  } else if (health_kv_snapshot.count("latest_error") > 0) {
    // at least one error
    health_status = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    health_msg = health_kv_snapshot["latest_error"];
  } else if (health_kv_snapshot.count("latest_warning") > 0) {
    // at least one warning
    health_status = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    health_msg = health_kv_snapshot["latest_warning"];
  } else if (health_kv_snapshot.count("dt_buildEnrichedRouteMessage") > 0) {
    // enrichment cannot keep up with ego data
    double dt = std::stod(health_kv_snapshot["dt_buildEnrichedRouteMessage"]);
    double callback_freq = ego_data_diagnostic_config_.max_frequency;
    if (callback_freq > 0.0 && dt > 1.0 / callback_freq) {
      health_status = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      health_msg = "Building enriched route takes longer than ego data frequency allows";
    }
  }

  // publish health diagnostics
  this->publishHealth(health_status, health_msg, this->now());

  // reset latest warning and error
  {
    std::scoped_lock lock(health_kv_mutex_);
    health_kv_.erase("latest_warning");
    health_kv_.erase("latest_error");
  }
}

void Lanelet2RoutePlanning::globalRoutePublishTimerCallback() {
  global_route_timer_diagnostic_->tick();
  if (!is_publishing_route_ || latest_global_route_msg_.route_elements.empty()) {
    return;
  }
  std::vector<Eigen::Vector2d> reference_line;
  reference_line.reserve(latest_global_route_msg_.route_elements.size());
  for (const auto& route_element : latest_global_route_msg_.route_elements) {
    if (route_element.lane_elements.empty()) {
      return;
    }
    reference_line.push_back(toEigen2d(route_element.lane_elements.front().reference_pose.position));
  }
  latest_global_route_msg_.current_route_element_idx =
      matchPointToLineString(reference_line, toEigen2d(egoPosition(latest_ego_data_)), 0, true, true);
  latest_global_route_msg_.header.stamp = latest_ego_data_.header.stamp;
  publisher_global_route_->publish(latest_global_route_msg_);
}

rclcpp_action::GoalResponse Lanelet2RoutePlanning::actionHandleGoal(
    const rclcpp_action::GoalUUID& uuid, route_planning_msgs::action::PlanRoute::Goal::ConstSharedPtr goal) {
  (void)uuid;
  (void)goal;

  const geometry_msgs::msg::PointStamped& destination = goal->destination;
  const std::vector<geometry_msgs::msg::PointStamped>& intermediate_destinations = goal->intermediate_destinations;
  RCLCPP_INFO(this->get_logger(), "Received request to plan route to destination (%.3f, %.3f, %.3f) in frame '%s'",
              destination.point.x, destination.point.y, destination.point.z, destination.header.frame_id.c_str());

  // check for and handle map updates
  if (!this->checkMap(true)) {
    RCLCPP_ERROR(this->get_logger(), "Cannot plan route, map not loaded by '%s'", ll2_map_server_name_.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  // plan route
  auto t0 = std::chrono::steady_clock::now();
  bool success = this->planRoute(destination, intermediate_destinations, goal->excluded_destinations);
  auto t1 = std::chrono::steady_clock::now();
  auto dt = std::chrono::duration_cast<std::chrono::duration<double>>(t1 - t0).count();
  if (!success) {
    RCLCPP_ERROR(this->get_logger(), "Failed to plan route to destination, rejecting request");
    return rclcpp_action::GoalResponse::REJECT;
  }

  // convert route to ROS message
  this->buildGlobalRouteMessage();
  RCLCPP_INFO(this->get_logger(), "Successfully planned route to destination (%.3fs)", dt);

  // abort current action if running
  if (action_goal_handle_ && action_goal_handle_->is_active()) {
    RCLCPP_WARN(this->get_logger(), "Existing action detected, aborting before accepting new goal");
    is_publishing_route_ = false;  // stop publishing route
    action_goal_handle_->abort(action_result_);
    action_goal_handle_.reset();
  }

  // accept action goal request
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse Lanelet2RoutePlanning::actionHandleCancel(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<route_planning_msgs::action::PlanRoute>> goal_handle) {
  (void)goal_handle;

  RCLCPP_INFO(this->get_logger(), "Received request to cancel action goal");
  is_publishing_route_ = false;  // stop publishing route

  return rclcpp_action::CancelResponse::ACCEPT;
}

/**
 * @brief Processes accepted action goal requests
 *
 * @param goal_handle action goal handle
 */
void Lanelet2RoutePlanning::actionHandleAccepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<route_planning_msgs::action::PlanRoute>> goal_handle) {
  action_goal_handle_ = goal_handle;

  {
    std::scoped_lock lock(health_kv_mutex_);
    health_kv_["action_status"] = "accepted";
  }

  // initialize feedback and result
  action_start_time_ = this->now();
  action_feedback_ = std::make_shared<route_planning_msgs::action::PlanRoute::Feedback>();
  action_feedback_->distance_traveled = 0.0;
  action_feedback_->distance_remaining = 0.0;
  action_feedback_->distance_remaining = distanceRemaining(latest_full_route_msg_);
  action_feedback_->time_traveled = rclcpp::Duration::from_seconds(0.0);
  action_feedback_->time_remaining =
      rclcpp::Duration::from_seconds(route_planning_msgs::route_access::estimateRemainingTime(latest_full_route_msg_));
  action_result_ = std::make_shared<route_planning_msgs::action::PlanRoute::Result>();
  action_result_->distance_traveled = 0.0;
  action_result_->time_traveled = rclcpp::Duration::from_seconds(0.0);
  action_result_->destination_reached = false;

  // start publishing route
  is_publishing_route_ = true;

  // execute action in a separate thread to avoid blocking
  std::thread{std::bind(&Lanelet2RoutePlanning::actionExecute, this, std::placeholders::_1), goal_handle}.detach();
}

void Lanelet2RoutePlanning::actionExecute(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<route_planning_msgs::action::PlanRoute>> goal_handle) {
  RCLCPP_INFO(this->get_logger(), "Executing action goal");

  {
    std::scoped_lock lock(health_kv_mutex_);
    health_kv_["action_status"] = "executing";
  }

  rclcpp::Rate feedback_rate(action_feedback_frequency_);
  bool has_reached_destination = false;
  while (goal_handle->is_executing() && !goal_handle->is_canceling() && !has_reached_destination) {
    // update feedback and result
    action_feedback_->distance_traveled = distanceTraveled(latest_full_route_msg_);
    action_feedback_->distance_remaining = distanceRemaining(latest_full_route_msg_);
    action_feedback_->time_traveled = this->now() - action_start_time_;
    action_feedback_->time_remaining =
        rclcpp::Duration::from_seconds(route_planning_msgs::route_access::estimateRemainingTime(latest_full_route_msg_));
    action_result_->distance_traveled = action_feedback_->distance_traveled;
    action_result_->time_traveled = action_feedback_->time_traveled;

    // check if destination reached (criteria: close to destination and some distance traveled)
    double distance_to_destination = (toEigen2d(egoPosition(latest_ego_data_)) - toEigen2d(destination_)).norm();
    double total_route_distance = action_feedback_->distance_traveled + action_feedback_->distance_remaining;
    bool is_close_to_destination = (distance_to_destination <= destination_distance_threshold_);
    // start and destination indices are each rounded by up to one sampling interval
    bool has_traveled_sufficient_distance = (action_feedback_->distance_traveled + 2.0 * sampling_distance_ >=
                                             required_traveled_distance_proportion_ * total_route_distance);
    has_reached_destination = (is_close_to_destination && has_traveled_sufficient_distance);

    // publish feedback
    goal_handle->publish_feedback(action_feedback_);
    if (!has_reached_destination) {
      feedback_rate.sleep();
    }
  }

  // prepare result
  action_result_->distance_traveled = action_feedback_->distance_traveled;
  action_result_->time_traveled = this->now() - action_start_time_;
  action_result_->destination_reached = has_reached_destination;

  // publish result
  if (goal_handle->is_canceling()) {
    goal_handle->canceled(action_result_);
    {
      std::scoped_lock lock(health_kv_mutex_);
      health_kv_["action_status"] = "canceled";
    }
    RCLCPP_INFO(this->get_logger(), "Goal canceled");
  } else if (!goal_handle->is_executing()) {
    {
      std::scoped_lock lock(health_kv_mutex_);
      health_kv_["action_status"] = "aborted";
    }
    RCLCPP_INFO(this->get_logger(), "Goal aborted");
  } else if (rclcpp::ok()) {
    is_publishing_route_ = false;  // stop publishing route
    goal_handle->succeed(action_result_);
    {
      std::scoped_lock lock(health_kv_mutex_);
      health_kv_["action_status"] = "succeeded";
    }
    RCLCPP_INFO(this->get_logger(), "Goal succeeded");
  }
}

std::optional<geometry_msgs::msg::Point> Lanelet2RoutePlanning::transformRoutePointToMap(
    const geometry_msgs::msg::PointStamped& point, const char* description) {
  if (point.header.frame_id == ll2_interface_->map_frame_id_) return point.point;
  try {
    return tf_buffer_->transform(point, ll2_interface_->map_frame_id_, tf2::durationFromSec(transform_timeout_)).point;
  } catch (const tf2::TransformException& ex) {
    std::stringstream ss;
    ss << "Could not transform " << description << " from frame '" << point.header.frame_id << "' to frame '"
       << ll2_interface_->map_frame_id_ << "': " << ex.what();
    RCLCPP_ERROR_STREAM(this->get_logger(), ss.str());
    std::scoped_lock lock(health_kv_mutex_);
    health_kv_["latest_error"] = ss.str();
    return std::nullopt;
  }
}

bool Lanelet2RoutePlanning::planRoute(const geometry_msgs::msg::PointStamped& destination,
                                      const std::vector<geometry_msgs::msg::PointStamped>& intermediate_destinations,
                                      const std::vector<geometry_msgs::msg::PointStamped>& excluded_destinations) {
  if (!this->checkMap(false)) {
    RCLCPP_ERROR(this->get_logger(), "Cannot plan route, map not loaded by '%s'", ll2_map_server_name_.c_str());
    return false;
  }

  const auto destination_in_map = transformRoutePointToMap(destination, "destination");
  if (!destination_in_map) return false;
  const auto& destination_map = *destination_in_map;

  std::vector<geometry_msgs::msg::Point> intermediate_destinations_map;
  for (const auto& intermediate : intermediate_destinations) {
    const auto point = transformRoutePointToMap(intermediate, "intermediate destination");
    if (!point) return false;
    intermediate_destinations_map.push_back(*point);
  }

  const auto map = ll2_interface_->getMapPtr();
  const auto traffic_rules = getTrafficRules();
  std::unordered_set<lanelet::Id> excluded_lanelets;
  for (const auto& excluded : excluded_destinations) {
    const auto point = transformRoutePointToMap(excluded, "excluded destination");
    if (!point) return false;
    const auto position = toEigen2d(*point);
    const auto lane = position.allFinite() ? laneletAtPoint(position, map) : std::nullopt;
    if (!lane) {
      RCLCPP_ERROR(this->get_logger(), "Could not match an excluded destination to a lanelet");
      return false;
    }
    excluded_lanelets.insert(lane->id());
  }

  // check validity of ego data
  const double timeout_ego_data = 1.0;
  if ((this->now() - latest_ego_data_.header.stamp).seconds() > timeout_ego_data) {
    RCLCPP_WARN(this->get_logger(), "Ego data is outdated by %.3fs > %.3fs",
                (this->now() - latest_ego_data_.header.stamp).seconds(), timeout_ego_data);
  }
  if (latest_ego_data_.header.frame_id != ll2_interface_->map_frame_id_) {
    std::stringstream ss;
    ss << "Ego data frame '" << latest_ego_data_.header.frame_id << "' does not match map frame '"
       << ll2_interface_->map_frame_id_ << "'";
    RCLCPP_ERROR_STREAM(this->get_logger(), ss.str());
    {
      std::scoped_lock lock(health_kv_mutex_);
      health_kv_["latest_error"] = ss.str();
    }
    return false;
  }

  // project ego position to lanelet
  lanelet::ConstLanelet ego_ll;
  if (auto result = laneletAtPoint(toEigen2d(egoPosition(latest_ego_data_)), map)) {
    ego_ll = *result;
  } else {
    std::string msg = "Failed to find lanelet at ego position";
    RCLCPP_ERROR_STREAM(this->get_logger(), msg);
    {
      std::scoped_lock lock(health_kv_mutex_);
      health_kv_["latest_error"] = msg;
    }
    return false;
  }
  Eigen::Vector2d ego_ll_position =
      projectPointToLineString(toEigen2d(egoPosition(latest_ego_data_)), toEigen(ego_ll.centerline2d().basicLineString()));

  // project destination to lanelet
  lanelet::ConstLanelet destination_ll;
  if (auto result = laneletAtPoint(toEigen2d(destination_map), map)) {
    destination_ll = *result;
  } else {
    std::string msg = "Failed to find lanelet at destination";
    RCLCPP_ERROR_STREAM(this->get_logger(), msg);
    {
      std::scoped_lock lock(health_kv_mutex_);
      health_kv_["latest_error"] = msg;
    }
    return false;
  }
  Eigen::Vector2d destination_ll_position =
      projectPointToLineString(toEigen2d(destination_map), toEigen(destination_ll.centerline2d().basicLineString()));

  // project intermediate destinations to lanelets
  std::vector<lanelet::ConstLanelet> intermediate_destination_lls;
  std::vector<geometry_msgs::msg::Point> intermediate_destinations_on_route;
  for (const auto& intermediate : intermediate_destinations_map) {
    lanelet::ConstLanelet intermediate_ll;
    if (auto result = laneletAtPoint(toEigen2d(intermediate), map)) {
      intermediate_destination_lls.push_back(*result);
      intermediate_destinations_on_route.push_back(intermediate);
    } else {
      std::stringstream ss;
      ss << "Failed to find lanelet at intermediate point (" << intermediate.x << ", " << intermediate.y << "), skipping";
      RCLCPP_WARN_STREAM(this->get_logger(), ss.str());
      {
        std::scoped_lock lock(health_kv_mutex_);
        health_kv_["latest_warning"] = ss.str();
      }
      continue;  // skip this intermediate if no lanelet found
    }
  }

  lanelet::routing::RoutingGraphUPtr filtered_graph;
  if (!excluded_lanelets.empty()) {
    bool intermediate_excluded = false;
    for (const auto& lane : intermediate_destination_lls) {
      if (excluded_lanelets.count(lane.id()) != 0U) {
        intermediate_excluded = true;
        break;
      }
    }
    if (excluded_lanelets.count(ego_ll.id()) != 0U || excluded_lanelets.count(destination_ll.id()) != 0U ||
        intermediate_excluded) {
      RCLCPP_ERROR(this->get_logger(), "An excluded lanelet contains the vehicle, a waypoint, or the destination");
      return false;
    }

    lanelet::ConstLanelets allowed_lanelets;
    allowed_lanelets.reserve(map->laneletLayer.size() - excluded_lanelets.size());
    for (const auto& lane : map->laneletLayer) {
      if (excluded_lanelets.count(lane.id()) == 0U) allowed_lanelets.push_back(lane);
    }
    try {
      const auto submap = lanelet::utils::createConstSubmap(allowed_lanelets, {});
      filtered_graph = lanelet::routing::RoutingGraph::build(*submap, *traffic_rules);
    } catch (const std::exception& ex) {
      RCLCPP_ERROR(this->get_logger(), "Could not build routing graph with excluded lanelets: %s", ex.what());
      return false;
    }
  }
  const auto& routing_graph = filtered_graph ? filtered_graph : vehicle_routing_graph_.graph;

  // undershoot/overshoot route endpoints to enable context before start position and behind destination
  lanelet::ConstLanelet undershot_ego_ll =
      followLaneletsAlongRoutingGraph(routing_graph, ego_ll, ego_ll_position, -std::abs(route_undershoot_distance_));
  lanelet::ConstLanelet overshot_destination_ll =
      followLaneletsAlongRoutingGraph(routing_graph, destination_ll, destination_ll_position, route_overshoot_distance_);

  // compute route from start to destination along intermediate destinations
  std::vector<lanelet::ConstLanelet> route_lanelets = {undershot_ego_ll};
  route_lanelets.insert(route_lanelets.end(), intermediate_destination_lls.begin(), intermediate_destination_lls.end());
  route_lanelets.push_back(overshot_destination_ll);
  std::optional<lanelet::routing::Route> planned_route = getRoute(routing_graph, route_lanelets);

  if (planned_route) {
    starting_point_ = egoPosition(latest_ego_data_);
    destination_ = destination_map;
    intermediate_destinations_ = intermediate_destinations_on_route;
    intermediate_destination_lls_ = intermediate_destination_lls;
    latest_route_ = std::move(*planned_route);
    filtered_route_graph_ = std::move(filtered_graph);
    if (!excluded_lanelets.empty()) {
      std::vector<lanelet::Id> ids(excluded_lanelets.begin(), excluded_lanelets.end());
      std::sort(ids.begin(), ids.end());
      std::stringstream message;
      message << "Planned route avoiding " << ids.size() << " excluded lanelet(s):";
      for (const auto id : ids) message << ' ' << id;
      RCLCPP_INFO_STREAM(this->get_logger(), message.str());
    }
    return true;
  } else {
    std::stringstream ss;
    ss << "Failed to plan route from lanelet " << ego_ll.id() << " to lanelet " << destination_ll.id();
    if (!excluded_lanelets.empty()) ss << " while avoiding excluded lanelets";
    RCLCPP_ERROR_STREAM(this->get_logger(), ss.str());
    {
      std::scoped_lock lock(health_kv_mutex_);
      health_kv_["latest_error"] = ss.str();
    }
    return false;
  }
}

void Lanelet2RoutePlanning::buildGlobalRouteMessage() {
  // initialize the complete minimal route before deriving local and global views
  route_planning_msgs::msg::Route route_msg;
  route_msg.header.stamp = latest_ego_data_.header.stamp;
  route_msg.header.frame_id = ll2_interface_->map_frame_id_;
  route_msg.destination = destination_;
  route_msg.intermediate_destinations = intermediate_destinations_;

  // resample the shortest path to form the reference line
  const lanelet::routing::LaneletPath shortest_path = latest_route_.shortestPath();
  const auto resampling_result = resampleCenterlinesAlongPath(shortest_path, sampling_distance_, true);
  const std::vector<Eigen::Vector3d>& shortest_path_centerline_3d = resampling_result.centerline;
  const std::vector<Eigen::Vector2d> shortest_path_centerline = to2d(shortest_path_centerline_3d);
  latest_reference_line_ = shortest_path_centerline;
  latest_lanelet_idx_by_reference_line_point_idx_ = resampling_result.lanelet_idx_by_point;

  // create one minimal route element for each reference-line point
  double accumulated_distance = 0.0;
  for (size_t c = 0; c < shortest_path_centerline.size(); ++c) {
    const Eigen::Vector2d& point = shortest_path_centerline[c];
    const Eigen::Vector3d& point_3d = shortest_path_centerline_3d[c];
    const Eigen::Vector2d& prev_point = c > 0 ? shortest_path_centerline[c - 1] : point;
    const Eigen::Vector2d& next_point = c + 1 < shortest_path_centerline.size() ? shortest_path_centerline[c + 1] : point;
    const lanelet::ConstLanelet& lanelet = shortest_path[latest_lanelet_idx_by_reference_line_point_idx_[c]];
    const bool changes_lane_from_prev_point =
        changesLaneFromPointToPoint(prev_point, point, sampling_distance_);  // NOLINT(readability-suspicious-call-argument)
    const bool changes_lane_to_next_point = changesLaneFromPointToPoint(point, next_point, sampling_distance_);
    const Eigen::Vector2d orientation = tangentOfPointAlongLineString(point, changes_lane_from_prev_point ? point : prev_point,
                                                                      changes_lane_to_next_point ? point : next_point);
    accumulated_distance += (point - prev_point).norm();
    route_msg.route_elements.push_back(createMinimalRouteElement(toRos(point_3d), toRosQuaternion(orientation),
                                                                 accumulated_distance, changes_lane_to_next_point,
                                                                 speedLimit(lanelet, point)));
  }

  // A route via intermediate lanelets chains shortest paths, each ending at the first arrival at the next intermediate
  // lanelet. On loops, a position can recur, so locate the start up to the first intermediate lanelet reached after the
  // first route lanelet, which may end behind the ego position, and the destination from the last intermediate lanelet
  // onwards.
  const std::vector<size_t>& lanelet_idx_by_point = latest_lanelet_idx_by_reference_line_point_idx_;
  size_t start_search_end = shortest_path_centerline.size();
  size_t destination_search_start = 0;
  size_t path_idx = 0;
  for (size_t i = 0; i < intermediate_destination_lls_.size(); ++i) {
    while (path_idx < shortest_path.size() && shortest_path[path_idx].id() != intermediate_destination_lls_[i].id()) {
      ++path_idx;
    }
    if (path_idx == shortest_path.size()) {
      break;
    }
    if (path_idx > 0 && start_search_end == shortest_path_centerline.size()) {
      start_search_end = static_cast<size_t>(
          std::upper_bound(lanelet_idx_by_point.begin(), lanelet_idx_by_point.end(), path_idx) - lanelet_idx_by_point.begin());
    }
    const auto via_lanelet_start = std::lower_bound(lanelet_idx_by_point.begin(), lanelet_idx_by_point.end(), path_idx);
    // keep the last sample, as lanelets shorter than the sampling distance can have none
    destination_search_start =
        std::min(static_cast<size_t>(via_lanelet_start - lanelet_idx_by_point.begin()), shortest_path_centerline.size() - 1);
  }
  const std::vector<Eigen::Vector2d> start_centerline(shortest_path_centerline.begin(),
                                                      shortest_path_centerline.begin() + start_search_end);
  const std::vector<Eigen::Vector2d> destination_centerline(shortest_path_centerline.begin() + destination_search_start,
                                                            shortest_path_centerline.end());
  const std::vector<Eigen::Vector3d> destination_centerline_3d(shortest_path_centerline_3d.begin() + destination_search_start,
                                                               shortest_path_centerline_3d.end());

  // optionally align route endpoints with the reference line
  if (project_destination_to_reference_line_) {
    starting_point_ = toRos(projectPointToLineString(toEigen(starting_point_), shortest_path_centerline_3d));
    for (auto& destination : intermediate_destinations_) {
      destination = toRos(projectPointToLineString(toEigen(destination), shortest_path_centerline_3d));
    }
    destination_ = toRos(projectPointToLineString(toEigen(destination_), destination_centerline_3d));
  }
  route_msg.destination = destination_;
  route_msg.intermediate_destinations = intermediate_destinations_;
  // locate the route endpoints in the complete route; the route starts at the ego position
  route_msg.starting_route_element_idx =
      indexOfLineStringPointClosestToPoint(start_centerline, toEigen2d(starting_point_), true, true);
  route_msg.current_route_element_idx = route_msg.starting_route_element_idx;
  route_msg.destination_route_element_idx =
      destination_search_start +
      indexOfLineStringPointClosestToPoint(destination_centerline, toEigen2d(destination_), true, false);

  has_enriched_route_ = false;
  latest_route_msg_ = route_planning_msgs::msg::Route();
  latest_full_route_msg_ = route_planning_msgs::msg::Route();
  latest_global_route_msg_ = route_planning_msgs::msg::Route();
  latest_main_regulatory_elements_by_route_element_.clear();

  const size_t start_idx = route_msg.starting_route_element_idx;
  const size_t destination_idx = route_msg.destination_route_element_idx;
  if (start_idx >= route_msg.route_elements.size() || destination_idx >= route_msg.route_elements.size() ||
      start_idx > destination_idx) {
    RCLCPP_WARN(this->get_logger(), "Invalid start or destination index, not building global route");
    return;
  }

  latest_full_route_msg_ = route_msg;

  // assign regulatory elements along complete route for later enrichment
  latest_main_regulatory_elements_by_route_element_ =
      regulatoryElementsAlongRoute(shortest_path, shortest_path_centerline, latest_lanelet_idx_by_reference_line_point_idx_,
                                   {&vehicle_routing_graph_, &bicycle_routing_graph_, &pedestrian_routing_graph_});

  // retain only the route segment from start to destination for the global route
  std::vector<Eigen::Vector2d> global_reference_line;
  global_reference_line.reserve(destination_idx - start_idx + 1);
  std::vector<size_t> break_after_indices;
  for (size_t c = start_idx; c <= destination_idx; ++c) {
    global_reference_line.push_back(shortest_path_centerline[c]);
    if (c < destination_idx && route_msg.route_elements[c].will_change_suggested_lane) {
      break_after_indices.push_back(c - start_idx);
    }
  }
  // adaptively sample each continuous global-route segment
  const std::vector<size_t> retained_indices =
      adaptivelySampleLineString(global_reference_line, sampling_max_lateral_error_global_, break_after_indices);
  if (retained_indices.empty()) {
    RCLCPP_WARN(this->get_logger(), "Global reference line is empty, not building global route");
    return;
  }

  latest_global_route_msg_ = route_msg;
  latest_global_route_msg_.route_elements.clear();
  latest_global_route_msg_.route_elements.reserve(retained_indices.size());
  for (const size_t retained_idx : retained_indices) {
    latest_global_route_msg_.route_elements.push_back(route_msg.route_elements[start_idx + retained_idx]);
  }
  // the global route contains one lane element per route element, which always continues in lane zero
  for (size_t i = 0; i + 1 < latest_global_route_msg_.route_elements.size(); ++i) {
    auto& lane_element = latest_global_route_msg_.route_elements[i].lane_elements[0];
    lane_element.has_following_lane_idx = true;
    lane_element.following_lane_idx = 0;
  }
  latest_global_route_msg_.route_elements.back().lane_elements[0].has_following_lane_idx = false;

  latest_global_route_msg_.starting_route_element_idx = 0;
  latest_global_route_msg_.destination_route_element_idx = latest_global_route_msg_.route_elements.size() - 1;
  latest_global_route_msg_.current_route_element_idx = 0;
  RCLCPP_INFO(this->get_logger(), "Built global route with %ld/%ld route elements", retained_indices.size(),
              global_reference_line.size());
}

void Lanelet2RoutePlanning::buildEnrichedRouteMessage() {
  if (latest_full_route_msg_.route_elements.empty() || latest_reference_line_.empty()) {
    return;
  }

  // find point of global reference line closest to and behind of ego position
  const Eigen::Vector2d ego_position = toEigen2d(egoPosition(latest_ego_data_));
  const size_t global_closest_point =
      matchPointToLineString(latest_reference_line_, ego_position, latest_full_route_msg_.current_route_element_idx, true, true);
  latest_full_route_msg_.current_route_element_idx = global_closest_point;
  const auto& full_route_elements = latest_full_route_msg_.route_elements;
  LocalRouteWindow local_route_window = extractLocalRouteWindow(
      latest_full_route_msg_, global_closest_point, enrich_route_behind_ego_distance_, enrich_route_ahead_ego_distance_);
  const size_t first_global_idx = local_route_window.first_global_idx;
  route_planning_msgs::msg::Route route_msg = std::move(local_route_window.route);
  std::vector<route_planning_msgs::msg::RouteElement>& route_elements = route_msg.route_elements;
  if (route_elements.empty()) {
    return;
  }

  latest_suggested_turn_signal_distance_ahead_by_route_element_by_lane_element_ =
      std::vector<std::vector<int>>(route_elements.size());
  const lanelet::routing::LaneletPath shortest_path = latest_route_.shortestPath();
  const auto& routing_graph = filtered_route_graph_ ? filtered_route_graph_ : vehicle_routing_graph_.graph;

// parallelize independent geometry, map, and regulatory-element extraction per local route element
#pragma omp parallel for
  for (size_t c = 0; c < route_elements.size(); ++c) {
    const size_t global_c = first_global_idx + c;
    route_planning_msgs::msg::RouteElement& route_element_msg = route_elements[c];
    route_planning_msgs::msg::LaneElement& lane_element_msg =
        route_element_msg.lane_elements[route_element_msg.suggested_lane_idx];

    // get current, previous and next centerline point
    const route_planning_msgs::msg::LaneElement prev_lane_element_msg =
        (global_c > 0) ? route_planning_msgs::route_access::getSuggestedLaneElement(full_route_elements[global_c - 1])
                       : lane_element_msg;
    const route_planning_msgs::msg::LaneElement next_lane_element_msg =
        (global_c + 1 < full_route_elements.size())
            ? route_planning_msgs::route_access::getSuggestedLaneElement(full_route_elements[global_c + 1])
            : lane_element_msg;
    const Eigen::Vector2d point = toEigen2d(lane_element_msg.reference_pose.position);
    const Eigen::Vector2d prev_point = toEigen2d(prev_lane_element_msg.reference_pose.position);
    const Eigen::Vector2d next_point = toEigen2d(next_lane_element_msg.reference_pose.position);
    const double point_z = lane_element_msg.reference_pose.position.z;  // assuming constant z across route elements

    // get lanelet corresponding to centerline point
    const lanelet::ConstLanelet& lanelet = shortest_path[latest_lanelet_idx_by_reference_line_point_idx_[global_c]];

    // identify lane changes
    const bool changes_lane_from_prev_point =
        changesLaneFromPointToPoint(prev_point, point, sampling_distance_);  // NOLINT(readability-suspicious-call-argument)
    const bool changes_lane_to_next_point = changesLaneFromPointToPoint(point, next_point, sampling_distance_);

    // determine neighboring points for projection
    Eigen::Vector2d prev_point_for_projection = changes_lane_from_prev_point ? point : prev_point;
    Eigen::Vector2d next_point_for_projection = changes_lane_to_next_point ? point : next_point;

    // get adjacent lanelets
    std::vector<lanelet::ConstLanelet> adjacent_left_lanelets = adjacentLeftOrRightLanelets(lanelet, routing_graph, true);
    std::vector<lanelet::ConstLanelet> adjacent_right_lanelets = adjacentLeftOrRightLanelets(lanelet, routing_graph, false);
    const int suggested_lane_idx = static_cast<int>(adjacent_left_lanelets.size());
    const int n_lanes = static_cast<int>(adjacent_left_lanelets.size() + 1 + adjacent_right_lanelets.size());
    if (latest_suggested_turn_signal_distance_ahead_by_route_element_by_lane_element_[c].empty()) {
      latest_suggested_turn_signal_distance_ahead_by_route_element_by_lane_element_[c] = std::vector<int>(n_lanes, -1);
    }

    // project centerline point to lanelet and adjacent lanelet centerlines and bounds
    auto lanelet_projected_points =
        projectPointToLaneletLines(point, prev_point_for_projection, next_point_for_projection,
                                   std::vector<lanelet::ConstLanelet>{lanelet}, this->get_logger())[0];
    auto adjacent_left_lanelets_projected_points = projectPointToLaneletLines(
        point, prev_point_for_projection, next_point_for_projection, adjacent_left_lanelets, this->get_logger());
    auto adjacent_right_lanelets_projected_points = projectPointToLaneletLines(
        point, prev_point_for_projection, next_point_for_projection, adjacent_right_lanelets, this->get_logger());

    // compute offset of lane element indices from current to next route element
    const lanelet::ConstLanelet& lanelet_of_next_point =
        (global_c + 1 < full_route_elements.size()) ? shortest_path[latest_lanelet_idx_by_reference_line_point_idx_[global_c + 1]]
                                                    : lanelet;
    int following_lane_idx_offset = 0;
    if (auto result = computeFollowingLaneIdxOffset(lanelet, lanelet_of_next_point, routing_graph)) {
      following_lane_idx_offset = *result;
    } else {
      RCLCPP_ERROR(this->get_logger(),
                   "Failed to find following lane index offset for route element %ld on lanelet %ld, assuming no offset",
                   global_c, lanelet.id());
      following_lane_idx_offset = 0;
    }

    // extract drivable space
    Eigen::Vector2d drivable_space_left, drivable_space_right;
    std::tie(drivable_space_left, drivable_space_right) =
        extractDrivableSpace(ll2_interface_->getMapPtr()->lineStringLayer,
                             {prev_point_for_projection, point, next_point_for_projection}, max_drivable_space_radius_);

    // extract regulatory elements of adjacent lanes
    auto regulatory_element_extraction = extractRegulatoryElements(lanelet, adjacent_left_lanelets, adjacent_right_lanelets,
                                                                   {prev_point, point, next_point}, false);

    // add regulatory elements assigned along main route, reusing entries of identical rules from adjacent lanes
    for (const auto& candidate : latest_main_regulatory_elements_by_route_element_[global_c]) {
      size_t regulatory_element_idx = regulatory_element_extraction.regulatory_element_msgs.size();
      if (!candidate.lanelet_specific_reference_line) {
        const auto existing = std::find(regulatory_element_extraction.regulatory_element_ids.begin(),
                                        regulatory_element_extraction.regulatory_element_ids.end(), candidate.id);
        if (existing != regulatory_element_extraction.regulatory_element_ids.end()) {
          regulatory_element_idx = std::distance(regulatory_element_extraction.regulatory_element_ids.begin(), existing);
        }
      }
      if (regulatory_element_idx == regulatory_element_extraction.regulatory_element_msgs.size()) {
        regulatory_element_extraction.regulatory_element_msgs.push_back(candidate.message);
        regulatory_element_extraction.regulatory_element_ids.push_back(candidate.id);
      }
      regulatory_element_extraction.regulatory_element_idcs.push_back(regulatory_element_idx);
    }

// enrich RouteElement with local route information
#pragma omp critical  // prevent race condition when accessing prev/next suggested lane element set by other threads
    {
      route_element_msg.lane_elements = {};
      route_element_msg.is_enriched = true;
      route_element_msg.left_boundary = toRos(to3d(drivable_space_left, point_z));
      route_element_msg.right_boundary = toRos(to3d(drivable_space_right, point_z));
      route_element_msg.regulatory_elements = regulatory_element_extraction.regulatory_element_msgs;
      route_element_msg.suggested_lane_idx = suggested_lane_idx;
      route_element_msg.will_change_suggested_lane = changes_lane_to_next_point;
      // route_element_msg.s already set in global route
      size_t lane_element_idx = route_element_msg.lane_elements.size();

      // create LaneElements for left adjacent lanes
      for (size_t a = 0; a < adjacent_left_lanelets_projected_points.size(); ++a) {
        route_planning_msgs::msg::LaneElement lane_element_msg;
        lane_element_msg.reference_pose.position =
            toRos(to3d(adjacent_left_lanelets_projected_points[a].centerline_point, point_z));
        // lane_element_msg.reference_pose.orientation computed in postprocessRouteMessage
        lane_element_msg.left_boundary.point = toRos(to3d(adjacent_left_lanelets_projected_points[a].left_bound_point, point_z));
        lane_element_msg.left_boundary.type = laneBoundaryType(adjacent_left_lanelets[a].leftBound2d());
        lane_element_msg.right_boundary.point =
            toRos(to3d(adjacent_left_lanelets_projected_points[a].right_bound_point, point_z));
        lane_element_msg.right_boundary.type = laneBoundaryType(adjacent_left_lanelets[a].rightBound2d());
        lane_element_msg.speed_limit =
            speedLimit(adjacent_left_lanelets[a], adjacent_left_lanelets_projected_points[a].centerline_point);
        lane_element_msg.regulatory_element_idcs = regulatory_element_extraction.adjacent_left_regulatory_element_idcs[a];
        const int computed_following_lane_idx =
            static_cast<int>(route_element_msg.lane_elements.size()) + following_lane_idx_offset;
        lane_element_msg.has_following_lane_idx = (computed_following_lane_idx >= 0 && computed_following_lane_idx < n_lanes);
        if (lane_element_msg.has_following_lane_idx) {
          lane_element_msg.following_lane_idx = computed_following_lane_idx;
        }
        std::tie(lane_element_msg.suggested_turn_signal,
                 latest_suggested_turn_signal_distance_ahead_by_route_element_by_lane_element_[c][lane_element_idx]) =
            suggestedTurnSignal(adjacent_left_lanelets[a], this->get_logger());
        route_element_msg.lane_elements.push_back(lane_element_msg);
        lane_element_idx = route_element_msg.lane_elements.size();
      }

      // create LaneElement for centerline lane
      route_planning_msgs::msg::LaneElement centerline_lane_element_msg;
      centerline_lane_element_msg.reference_pose.position = toRos(to3d(point, point_z));
      // centerline_lane_element_msg.reference_pose.orientation computed in postprocessRouteMessage
      centerline_lane_element_msg.left_boundary.point = toRos(to3d(lanelet_projected_points.left_bound_point, point_z));
      centerline_lane_element_msg.left_boundary.type = laneBoundaryType(lanelet.leftBound2d());
      centerline_lane_element_msg.right_boundary.point = toRos(to3d(lanelet_projected_points.right_bound_point, point_z));
      centerline_lane_element_msg.right_boundary.type = laneBoundaryType(lanelet.rightBound2d());
      centerline_lane_element_msg.speed_limit = speedLimit(lanelet, point);
      centerline_lane_element_msg.regulatory_element_idcs = regulatory_element_extraction.regulatory_element_idcs;
      const int computed_following_lane_idx =
          static_cast<int>(route_element_msg.lane_elements.size()) + following_lane_idx_offset;
      centerline_lane_element_msg.has_following_lane_idx =
          (computed_following_lane_idx >= 0 && computed_following_lane_idx < n_lanes);
      if (centerline_lane_element_msg.has_following_lane_idx) {
        centerline_lane_element_msg.following_lane_idx = computed_following_lane_idx;
      }
      std::tie(centerline_lane_element_msg.suggested_turn_signal,
               latest_suggested_turn_signal_distance_ahead_by_route_element_by_lane_element_[c][lane_element_idx]) =
          suggestedTurnSignal(lanelet, this->get_logger());
      route_element_msg.lane_elements.push_back(centerline_lane_element_msg);
      lane_element_idx = route_element_msg.lane_elements.size();

      // create LaneElements for right adjacent lanes
      for (size_t a = 0; a < adjacent_right_lanelets_projected_points.size(); ++a) {
        route_planning_msgs::msg::LaneElement lane_element_msg;
        lane_element_msg.reference_pose.position =
            toRos(to3d(adjacent_right_lanelets_projected_points[a].centerline_point, point_z));
        // lane_element_msg.reference_pose.orientation computed in postprocessRouteMessage
        lane_element_msg.left_boundary.point = toRos(to3d(adjacent_right_lanelets_projected_points[a].left_bound_point, point_z));
        lane_element_msg.left_boundary.type = laneBoundaryType(adjacent_right_lanelets[a].leftBound2d());
        lane_element_msg.right_boundary.point =
            toRos(to3d(adjacent_right_lanelets_projected_points[a].right_bound_point, point_z));
        lane_element_msg.right_boundary.type = laneBoundaryType(adjacent_right_lanelets[a].rightBound2d());
        lane_element_msg.speed_limit =
            speedLimit(adjacent_right_lanelets[a], adjacent_right_lanelets_projected_points[a].centerline_point);
        lane_element_msg.regulatory_element_idcs = regulatory_element_extraction.adjacent_right_regulatory_element_idcs[a];
        const int computed_following_lane_idx =
            static_cast<int>(route_element_msg.lane_elements.size()) + following_lane_idx_offset;
        lane_element_msg.has_following_lane_idx = (computed_following_lane_idx >= 0 && computed_following_lane_idx < n_lanes);
        if (lane_element_msg.has_following_lane_idx) {
          lane_element_msg.following_lane_idx = computed_following_lane_idx;
        }
        std::tie(lane_element_msg.suggested_turn_signal,
                 latest_suggested_turn_signal_distance_ahead_by_route_element_by_lane_element_[c][lane_element_idx]) =
            suggestedTurnSignal(adjacent_right_lanelets[a], this->get_logger());
        route_element_msg.lane_elements.push_back(lane_element_msg);
        lane_element_idx = route_element_msg.lane_elements.size();
      }
    }
  }

  route_msg.header.stamp = latest_ego_data_.header.stamp;

  // postprocess route message
  postprocessRouteMessage(route_msg, latest_suggested_turn_signal_distance_ahead_by_route_element_by_lane_element_);

  // save as latest route message
  latest_route_msg_ = route_msg;
  has_enriched_route_ = true;
}

void Lanelet2RoutePlanning::publishHealth(const unsigned char status, const std::string& msg, const rclcpp::Time& now) {
  diagnostic_msgs::msg::DiagnosticArray diagnostics;
  diagnostics.header.stamp = now;
  auto& health = diagnostics.status.emplace_back();
  health.name = this->get_fully_qualified_name() + std::string(": health");
  health.hardware_id = "none";
  health.level = status;
  health.message = msg;
  std::map<std::string, std::string> health_kv_snapshot;
  {
    std::scoped_lock lock(health_kv_mutex_);
    health_kv_snapshot = health_kv_;
  }
  for (const auto& [key, value] : health_kv_snapshot) {
    auto& key_value = health.values.emplace_back();
    key_value.key = key;
    key_value.value = value;
  }

  health_diagnostic_pub_->publish(diagnostics);
}

}  // namespace lanelet2_route_planning

/**
 * @brief Starts the ROS node.
 *
 * @param[in] argc number of command-line arguments
 * @param[in] argv command-line arguments
 * @return process exit code
 */
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<lanelet2_route_planning::Lanelet2RoutePlanning>());
  rclcpp::shutdown();

  return 0;
}
