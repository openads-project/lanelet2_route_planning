// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <lanelet2_routing/Route.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_updater/publisher.hpp>
#include <lanelet2_map_interface/lanelet2_map_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <route_planning_msgs/action/plan_route.hpp>
#include <route_planning_msgs/msg/route.hpp>

#include "lanelet2_route_planning/utils.hpp"

namespace lanelet2_route_planning {

template <typename C>
struct is_vector : std::false_type {};

template <typename T, typename A>
struct is_vector<std::vector<T, A>> : std::true_type {};

template <typename C>
inline constexpr bool is_vector_v = is_vector<C>::value;

/**
 * @brief Configuration parameters for topic diagnostics
 */
struct TopicDiagnosticConfig {
  /**
   * @brief Minimum acceptable frequency
   */
  double min_frequency = 0.0;

  /**
   * @brief Maximum acceptable frequency
   */
  double max_frequency = std::numeric_limits<double>::infinity();

  /**
   * @brief Minimum acceptable difference between message timestamp and receipt time (in seconds)
   */
  double min_acceptable_timestamp_delta = 0.0;

  /**
   * @brief Maximum acceptable difference between message timestamp and receipt time (in seconds)
   */
  double max_acceptable_timestamp_delta = std::numeric_limits<double>::infinity();
};

/**
 * @brief Lanelet2 route planning node
 */
class Lanelet2RoutePlanning : public rclcpp::Node {
 public:
  /**
   * @brief Constructor
   */
  Lanelet2RoutePlanning();

 private:
  /**
   * @brief Declares and loads a ROS parameter
   *
   * @param[in] name name
   * @param[in] param parameter variable to load into
   * @param[in] description description
   * @param[in] add_to_auto_reconfigurable_params enable reconfiguration of parameter
   * @param[in] is_required whether failure to load parameter will stop node
   * @param[in] read_only set parameter to read-only
   * @param[in] from_value parameter range minimum
   * @param[in] to_value parameter range maximum
   * @param[in] step_value parameter range step
   * @param[in] additional_constraints additional constraints description
   */
  template <typename T>
  void declareAndLoadParameter(const std::string& name,
                               T& param,
                               const std::string& description,
                               const bool add_to_auto_reconfigurable_params = true,
                               const bool is_required = false,
                               const bool read_only = false,
                               const std::optional<double>& from_value = std::nullopt,
                               const std::optional<double>& to_value = std::nullopt,
                               const std::optional<double>& step_value = std::nullopt,
                               const std::string& additional_constraints = "");

  /**
   * @brief Handles reconfiguration when a parameter value is changed
   *
   * @param[in] parameters parameters
   * @return parameter change result
   */
  rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter>& parameters);

  /**
   * @brief Sets up subscribers, publishers, etc. to configure the node
   */
  void setup();

  /**
   * @brief Checks if map is loaded and handles map updates
   *
   * @param[in] handle_update whether to handle map update
   * @return whether map is loaded (and updated, if supposed to handle update)
   */
  bool checkMap(bool handle_update);

  /**
   * @brief Builds the lanelet2 routing graph based on the current map
   *
   * @return whether successful
   */
  bool buildRoutingGraph();

  /**
   * @brief Callback for EgoData
   *
   * Recomputes the local route if the node is currently publishing a route.
   *
   * @param[in] msg
   */
  void egoDataCallback(const perception_msgs::msg::EgoData::SharedPtr msg);

  /**
   * @brief Callback to periodically publish the route
   */
  void publishTimerCallback();

  /** @brief Callback to periodically publish the adaptively sampled global route. */
  void globalRoutePublishTimerCallback();

  /**
   * @brief Action goal callback: processes a route planning request
   *
   * Plans a global route to the destination before accepting the goal.
   * Aborts any existing running action.
   *
   * @param[in] uuid unique goal identifier
   * @param[in] goal action goal
   * @return goal response
   */
  rclcpp_action::GoalResponse actionHandleGoal(const rclcpp_action::GoalUUID& uuid,
                                               std::shared_ptr<const route_planning_msgs::action::PlanRoute::Goal> goal);

  /**
   * @brief Action cancel callback: cancels a running action
   *
   * Sets a flag to cancel action execution.
   *
   * @param[in] goal_handle action goal handle
   * @return cancel response
   */
  rclcpp_action::CancelResponse actionHandleCancel(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<route_planning_msgs::action::PlanRoute>> goal_handle);

  /**
   * @brief Action accepted callback: starts action execution
   *
   * Initializes action feedback and starts action execution in a separate thread.
   *
   * @param[in] goal_handle action goal handle
   */
  void actionHandleAccepted(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<route_planning_msgs::action::PlanRoute>> goal_handle);

  /**
   * @brief Action execution: continually publishes route progress
   *
   * Periodically publishes route traveling progress.
   * Checks for goal completion or cancellation.
   *
   * @param[in] goal_handle action goal handle
   */
  void actionExecute(const std::shared_ptr<rclcpp_action::ServerGoalHandle<route_planning_msgs::action::PlanRoute>> goal_handle);

  /**
   * @brief Transforms a route point into the Lanelet2 map frame.
   * @param[in] point route point in the source frame
   * @param[in] description point type used in error messages
   * @return the transformed point, or no value if the transform failed
   */
  std::optional<geometry_msgs::msg::Point> transformRoutePointToMap(const geometry_msgs::msg::PointStamped& point,
                                                                    const char* description);

  /**
   * @brief Plans a lanelet route to the destination
   *
   * Planned lanelet route is stored in latest_route_.
   *
   * @param[in] destination destination
   * @param[in] intermediate_destinations points the route must pass through
   * @param[in] excluded_destinations points whose lanelets the route must avoid
   * @return whether route planning was successful
   */
  bool planRoute(const geometry_msgs::msg::PointStamped& destination,
                 const std::vector<geometry_msgs::msg::PointStamped>& intermediate_destinations,
                 const std::vector<geometry_msgs::msg::PointStamped>& excluded_destinations);

  /**
   * @brief Builds a global ROS route message from the latest planned lanelet route
   *
   * The global route message only contains a global reference line along a single lane of the shortest path of the route.
   */
  void buildGlobalRouteMessage();

  /**
   * @brief Builds an enriched ROS route message from the latest planned lanelet route
   *
   * The enriched route message is locally enriched around the ego position.
   * The enriched part contains adjacent lanes, drivable space, and regulatory elements.
   */
  void buildEnrichedRouteMessage();

  /**
   * @brief Publishes health diagnostic
   *
   * @param status status code
   * @param msg status message
   * @param now current time for stamping
   */
  void publishHealth(const unsigned char status, const std::string& msg, const rclcpp::Time& now);

  /**
   * @brief Auto-reconfigurable parameters for dynamic reconfiguration
   */
  std::vector<std::tuple<std::string, std::function<void(const rclcpp::Parameter&)>>> auto_reconfigurable_params_;

  /**
   * @brief Callback handle for dynamic parameter reconfiguration
   */
  OnSetParametersCallbackHandle::SharedPtr parameters_callback_;

  /**
   * @brief Subscriber for ego data
   */
  rclcpp::Subscription<perception_msgs::msg::EgoData>::SharedPtr subscriber_ego_data_;

  /**
   * @brief Publisher for enriched route
   */
  rclcpp::Publisher<route_planning_msgs::msg::Route>::SharedPtr publisher_route_;

  /**
   * @brief Publisher for the adaptively sampled global route
   */
  rclcpp::Publisher<route_planning_msgs::msg::Route>::SharedPtr publisher_global_route_;

  /**
   * @brief Timer for publishing the enriched route
   */
  rclcpp::TimerBase::SharedPtr publish_timer_;

  /**
   * @brief Timer for publishing the global route
   */
  rclcpp::TimerBase::SharedPtr global_route_publish_timer_;

  /**
   * @brief Action server
   */
  rclcpp_action::Server<route_planning_msgs::action::PlanRoute>::SharedPtr action_server_;

  /**
   * @brief Latest action feedback
   */
  route_planning_msgs::action::PlanRoute::Feedback::SharedPtr action_feedback_;

  /**
   * @brief Latest action result
   */
  route_planning_msgs::action::PlanRoute::Result::SharedPtr action_result_;

  /**
   * @brief Latest action goal handle
   */
  std::shared_ptr<rclcpp_action::ServerGoalHandle<route_planning_msgs::action::PlanRoute>> action_goal_handle_;

  /**
   * @brief Callback group for action server
   */
  rclcpp::CallbackGroup::SharedPtr action_callback_group_;

  /**
   * @brief Latest action start time to compute action duration
   */
  rclcpp::Time action_start_time_;

  /**
   * @brief Transform buffer
   */
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  /**
   * @brief Transform listener
   */
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  /**
   * @brief Latest ego data in map frame
   */
  perception_msgs::msg::EgoData latest_ego_data_;

  /**
   * @brief Lanelet2 map interface
   */
  std::unique_ptr<Lanelet2MapInterface> ll2_interface_;

  /**
   * @brief Vehicle graph for ego routing and priority traffic on the current map
   */
  ParticipantRoutingGraph vehicle_routing_graph_;

  /** @brief Vehicle routing graph without the exclusions of the currently planned route. */
  lanelet::routing::RoutingGraphUPtr filtered_route_graph_;

  /**
   * @brief Additional bicycle routing graph used only for priority-traffic traversal
   */
  ParticipantRoutingGraph bicycle_routing_graph_;

  /**
   * @brief Additional pedestrian routing graph used only for priority-traffic traversal
   */
  ParticipantRoutingGraph pedestrian_routing_graph_;

  /**
   * @brief Starting point in map frame
   *
   * This is affected by `project_destination_to_reference_line_`.
   */
  geometry_msgs::msg::Point starting_point_;

  /**
   * @brief Destination point in map frame
   *
   * This is affected by `project_destination_to_reference_line_`.
   */
  geometry_msgs::msg::Point destination_;

  /**
   * @brief Intermediate points in map frame
   *
   * Used for route planning with intermediate waypoints.
   * These are affected by `project_destination_to_reference_line_`.
   */
  std::vector<geometry_msgs::msg::Point> intermediate_destinations_;

  /**
   * @brief Lanelets of the intermediate destinations, in the order the route visits them
   */
  std::vector<lanelet::ConstLanelet> intermediate_destination_lls_;

  /**
   * @brief Latest planned lanelet route
   */
  lanelet::routing::Route latest_route_;

  /**
   * @brief Flag indicating that route has been enriched at least once
   *
   * Useful because the initial non-enriched global route is invalid as traveled and remaining route are not yet split.
   */
  bool has_enriched_route_ = false;

  /**
   * @brief Controlling flag for route publication
   */
  bool is_publishing_route_;

  /**
   * @brief Latest route message to publish
   */
  route_planning_msgs::msg::Route latest_route_msg_;

  /**
   * @brief Latest complete minimal route used internally for progress tracking
   */
  route_planning_msgs::msg::Route latest_full_route_msg_;

  /** @brief Latest adaptively sampled non-enriched global route. */
  route_planning_msgs::msg::Route latest_global_route_msg_;

  /**
   * @brief Latest complete dense reference line in the map frame
   */
  std::vector<Eigen::Vector2d> latest_reference_line_;

  /**
   * @brief Latest mapping between global route reference line and lanelet indices
   *
   * Used to easily find lanelet for a given point on the global reference line.
   * Indexes into latest_route_.shortestPath().
   */
  std::vector<size_t> latest_lanelet_idx_by_reference_line_point_idx_;

  /**
   * @brief Latest regulatory elements on the shortest path by complete route element
   */
  std::vector<std::vector<RegulatoryElementCandidate>> latest_main_regulatory_elements_by_route_element_;

  /**
   * @brief Latest suggested turn signal distance ahead by route element by lane element
   *
   * Used to store the suggested turn signal distances ahead for each lane element,
   * which can only be propagated to preceding lane elements during postprocessing.
   */
  std::vector<std::vector<int>> latest_suggested_turn_signal_distance_ahead_by_route_element_by_lane_element_;

  /**
   * @brief Name of lanelet2_map_server node (parameter)
   */
  std::string ll2_map_server_name_ = "lanelet2_map_server";

  /**
   * @brief Frequency of route publication [Hz] (parameter)
   */
  double publish_frequency_ = 10.0;

  /**
   * @brief Frequency of action feedback publication [Hz] (parameter)
   */
  double action_feedback_frequency_ = 1.0;

  /**
   * @brief Frequency of global route publication [Hz] (parameter)
   */
  double publish_frequency_global_ = 1.0;

  /**
   * @brief Distance between resampled points along route [m] (parameter)
   */
  double sampling_distance_ = 1.0;

  /**
   * @brief Maximum lateral error of the adaptively sampled global reference line [m] (parameter)
   */
  double sampling_max_lateral_error_global_ = 0.5;

  /**
   * @brief Whether to project destination to reference line (parameter)
   */
  bool project_destination_to_reference_line_ = true;

  /**
   * @brief Distance to destination where destination is considered reached [m] (parameter)
   */
  double destination_distance_threshold_ = 1.0;

  /**
   * @brief Proportion of route length that must have been traveled before considering destination reached [0..1] (parameter)
   */
  double required_traveled_distance_proportion_ = 0.5;

  /**
   * @brief Distance ahead of ego position where global route is enriched with more information [m] (negative=unlimited) (parameter)
   */
  double enrich_route_ahead_ego_distance_ = 100.0;

  /**
   * @brief Distance behind ego position where global route is enriched with more information [m] (negative=unlimited) (parameter)
   */
  double enrich_route_behind_ego_distance_ = 10.0;

  /**
   * @brief Undershoot route by this distance before ego position [m] (parameter)
   */
  double route_undershoot_distance_ = 0.0;

  /**
   * @brief Overshoot route by this distance behind destination [m] (parameter)
   */
  double route_overshoot_distance_ = 0.0;

  /**
   * @brief Maximum distance to left/right drivable space bounds, if not otherwise restricted [m] (parameter)
   */
  double max_drivable_space_radius_ = 50.0;

  /**
   * @brief Maximum number of threads for parallel processing (0=max available) (parameter)
   */
  int max_num_threads_ = 0;

  /**
   * @brief How long to wait for a transform to be available [s] (parameter)
   */
  double transform_timeout_ = 0.02;

  /**
   * @brief Health key-value pairs for diagnostic message
   */
  std::map<std::string, std::string> health_kv_;

  /**
   * @brief Mutex protecting health key-value pairs across threads
   */
  mutable std::mutex health_kv_mutex_;

  /**
   * @brief Health diagnostic publisher
   */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr health_diagnostic_pub_;

  /**
   * @brief Diagnostic updater for monitoring topic frequencies and timestamps
   */
  diagnostic_updater::Updater diagnostic_updater_;

  /**
   * @brief Diagnostic to auto-diagnose ego data topic
   */
  std::unique_ptr<diagnostic_updater::TopicDiagnostic> ego_data_diagnostic_;

  /**
   * @brief Diagnostic to auto-diagnose route timer frequency
   */
  std::unique_ptr<diagnostic_updater::HeaderlessTopicDiagnostic> route_timer_diagnostic_;

  /**
   * @brief Diagnostic to auto-diagnose global route timer frequency
   */
  std::unique_ptr<diagnostic_updater::HeaderlessTopicDiagnostic> global_route_timer_diagnostic_;

  /**
   * @brief Configuration for auto-diagnosed ego data topic
   */
  TopicDiagnosticConfig ego_data_diagnostic_config_ = {45.45, 55.55, 0.0, 0.002};

  /**
   * @brief Configuration for auto-diagnosed route timer
   */
  TopicDiagnosticConfig route_timer_diagnostic_config_ = {18.18, 22.22};

  /**
   * @brief Configuration for auto-diagnosed global route timer
   */
  TopicDiagnosticConfig global_route_timer_diagnostic_config_ = {0.91, 1.11};
};

}  // namespace lanelet2_route_planning
