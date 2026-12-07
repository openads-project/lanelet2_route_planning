// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <lanelet2_core/primitives/BasicRegulatoryElements.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/Polygon.h>
#include <lanelet2_routing/LaneletPath.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRules.h>
#include <Eigen/Core>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>
#include <route_planning_msgs/msg/route.hpp>
#include <route_planning_msgs/msg/route_element.hpp>

namespace lanelet2_route_planning {

/**
 * @brief A local route window and its offset in the complete route.
 */
struct LocalRouteWindow {
  route_planning_msgs::msg::Route route;
  size_t first_global_idx = 0;
};

/**
 * @brief Computes a route from start to destination along intermediate destinations.
 *
 * @param[in] routing_graph routing graph
 * @param[in] route_lanelets lanelets to plan along, starting with start lanelet, ending with destination lanelet
 * @return route if found, otherwise std::nullopt
 */
std::optional<lanelet::routing::Route> getRoute(const lanelet::routing::RoutingGraphUPtr& routing_graph,
                                                const std::vector<lanelet::ConstLanelet>& route_lanelets);

/**
 * @brief Extracts a local route window while preserving absolute route data.
 *
 * @param[in] full_route complete route
 * @param[in] current_global_idx current element index in full_route
 * @param[in] distance_behind distance to include behind the current element [m]
 * @param[in] distance_ahead distance to include ahead of the current element [m]
 * @return extracted local route and its global offset
 */
LocalRouteWindow extractLocalRouteWindow(const route_planning_msgs::msg::Route& full_route,
                                         size_t current_global_idx,
                                         double distance_behind,
                                         double distance_ahead);

/**
 * @brief Finds the index of a point in a line string that is closest to another point.
 *
 * If `consider_order`, then only the points behind or ahead of the projection of the given point are considered.
 *
 * @param[in] line_string line string
 * @param[in] point other point
 * @param[in] consider_order whether to consider the order of points in the line string
 * @param[in] behind whether to consider points behind (or ahead of) the given point
 * @param[in] first_idx first point to consider
 * @return index of closest point
 */
size_t indexOfLineStringPointClosestToPoint(const std::vector<Eigen::Vector2d>& line_string,
                                            const Eigen::Vector2d& point,
                                            const bool consider_order = false,
                                            const bool behind = true,
                                            size_t first_idx = 0);

/**
 * @brief Finds the index of a point in a line string that is locally closest to another point.
 *
 * The purpose of this function is not to find the globally closest point, but the locally closest one.
 * By locally, what is meant is that points closer in order to `idx_indication` are preferred over points that may
 * actually be closer in distance.
 *
 * The range of points 10m before and after `idx_indication` is considered.
 * A maximum distance of 10m is used to match to this range of points, otherwise globally closer ones are preferred.
 *
 * If `consider_order`, then only the points behind or ahead of the projection of the given point are considered.
 *
 * @param[in] line_string line string
 * @param[in] point other point
 * @param[in] idx_indication index of point in line string to indicate the range of points to be considered
 * @param[in] consider_order whether to consider the order of points in the line string
 * @param[in] behind whether to consider points behind (or ahead of) the given point
 * @return index of locally closest point
 */
size_t matchPointToLineString(const std::vector<Eigen::Vector2d>& line_string,
                              const Eigen::Vector2d& point,
                              const size_t idx_indication,
                              const bool consider_order = false,
                              const bool behind = true);

/**
 * @brief Takes a closest point in a line string and guarantees that it is behind or ahead of the given point.
 *
 * Behind/ahead is meant physically, not in the order of the line string.
 * The point behind a point at index i is at index i-1.
 *
 * @param[in] line_string line string
 * @param[in] point other point
 * @param[in] idx_closest index of closest point in line string
 * @param[in] behind whether to consider points behind (or ahead of) the given point
 * @return
 */
size_t considerOrderForPointMatchedToLineString(const std::vector<Eigen::Vector2d>& line_string,
                                                const Eigen::Vector2d& point,
                                                const size_t idx_closest,
                                                const bool behind);

/**
 * @brief Identifies a lane change based on the distance between two reference line points.
 *
 * Assumes that the two points are part of an equidistant reference line.
 * If the distance between the two points is greater than the sampling distance, a lane change is assumed.
 *
 * @param[in] point point on reference line
 * @param[in] next_point next point on reference line
 * @param[in] sampling_distance expected distance between points
 * @return whether a lane change is identified
 */
bool changesLaneFromPointToPoint(const Eigen::Vector2d& point, const Eigen::Vector2d& next_point, const double sampling_distance);

/**
 * @brief Finds lanelets adjacent to the left or right of a given lanelet.
 *
 * RelationType::Left and RelationType::AdjacentLeft are used for left adjacent lanelets, right vice versa.
 *
 * @param[in] lanelet lanelet
 * @param[in] routing_graph routing graph
 * @param[in] left whether to find left or right adjacent lanelets
 * @param[in] sort_from_left whether to sort from left to right (true) or right to left (false)
 * @return adjacent lanelets
 */
std::vector<lanelet::ConstLanelet> adjacentLeftOrRightLanelets(const lanelet::ConstLanelet& lanelet,
                                                               const lanelet::routing::RoutingGraphUPtr& routing_graph,
                                                               bool left,
                                                               bool sort_from_left = true);

/**
 * @brief Projected lanelet points.
 */
struct ProjectedLaneletPoints {
  Eigen::Vector2d left_bound_point;   ///< projected left bound point
  Eigen::Vector2d centerline_point;   ///< projected centerline point
  Eigen::Vector2d right_bound_point;  ///< projected right bound point
};

/**
 * @brief Projects a point to the centerline and bounds of a set of lanelets.
 *
 * For projection, projectPointToLineStringAlongNormal is used.
 *
 * @param[in] point point
 * @param[in] prev_point previous point
 * @param[in] next_point next point
 * @param[in] lanelets lanelets
 * @param[in] logger logger (for error logging)
 * @return projected points
 */
std::vector<ProjectedLaneletPoints> projectPointToLaneletLines(
    const Eigen::Vector2d& point,
    const Eigen::Vector2d& prev_point,
    const Eigen::Vector2d& next_point,
    const std::vector<lanelet::ConstLanelet>& lanelets,
    const rclcpp::Logger& logger = rclcpp::get_logger("lanelet2_route_planning"));

/**
 * @brief Computes the offset of lane element indices from current to next route element.
 *
 * The algorithm works as follows:
 * - find adjacent lanelets of current lanelet
 * - find adjacent lanelets of next lanelet (lanelet of next point)
 * - try to match the ID of the lanelet following the current one to the next lanelet and its adjacent lanelets
 * - if no match is found, try to match the ID of the lanelets following adjacent lanelets of the current lanelet to
 *   the next lanelet and its adjacent lanelets
 * - keep following lanelets for up to 3 iterations to account for lanelets that are skipped during sampling
 *
 * If lane element j of the next route element follows on lane element i of the current route element, the returned
 * offset is (j-i).
 *
 * @param[in] lanelet current lanelet
 * @param[in] lanelet_of_next_point lanelet of next point (on next route element)
 * @param[in] routing_graph routing graph
 * @return following lane index offset
 */
std::optional<int> computeFollowingLaneIdxOffset(const lanelet::ConstLanelet& lanelet,
                                                 const lanelet::ConstLanelet& lanelet_of_next_point,
                                                 const lanelet::routing::RoutingGraphUPtr& routing_graph);

/**
 * @brief Create a minimal route element message.
 *
 * A minimal valid route element only has a single lane element with a reference pose.
 *
 * @param[in] position position
 * @param[in] orientation orientation
 * @param[in] s accumulated distance along route
 * @param[in] will_change_suggested_lane whether the lane will change to the next route element
 * @param[in] speed_limit speed limit
 * @return minimal route element
 */
route_planning_msgs::msg::RouteElement createMinimalRouteElement(const geometry_msgs::msg::Point& position,
                                                                 const geometry_msgs::msg::Quaternion& orientation,
                                                                 double s = 0.0,
                                                                 bool will_change_suggested_lane = false,
                                                                 uint8_t speed_limit = 0);

/**
 * @brief Helper type for a sequence of three points.
 */
struct PointSequence {
  Eigen::Vector2d prev;     ///< previous point
  Eigen::Vector2d current;  ///< current point
  Eigen::Vector2d next;     ///< next point

  /**
   * @brief Constructs a point sequence from three consecutive points.
   *
   * @param[in] prev previous point
   * @param[in] current current point
   * @param[in] next next point
   */
  PointSequence(const Eigen::Vector2d& prev, const Eigen::Vector2d& current, const Eigen::Vector2d& next)
      : prev(prev), current(current), next(next) {}
};

/**
 * @brief Extracts drivable space boundaries for a route element.
 *
 * Drivable space is defined as the area around the current point that is physically drivable.
 * To extract it, the intersection of the normal to the current point with all existing map line strings is computed.
 * The outermost intersection point that is not drivable anymore is considered the boundary.
 * If no such point is found, the maximum distance is used.
 *
 * @param[in] line_string_layer map line string layer
 * @param[in] point_sequence point sequence (should be centerline of main lanelet)
 * @param[in] max_distance maximum distance to left/right drivable space bounds, if not otherwise restricted
 * @return left and right drivable space bounds
 */
std::pair<Eigen::Vector2d, Eigen::Vector2d> extractDrivableSpace(const lanelet::LineStringLayer& line_string_layer,
                                                                 const PointSequence& point_sequence,
                                                                 const double max_distance);

/**
 * @brief Checks if lanelet line string has a type that is considered drivable.
 *
 * Drivable in the sense of being able to physically cross it, not whether it is allowed to cross it.
 *
 * The following types are considered drivable:
 * - arrow
 * - bike_marking
 * - centerline
 * - curbstone (only if subtype is 'low')
 * - lane_center
 * - line_thick
 * - line_thin
 * - pedestrian_marking
 * - roadpainting
 * - stop_line
 * - traffic_light
 * - virtual
 * - zebra_marking
 *
 * Additionally, the extra attribute 'HoldingLine' is considered drivable.
 *
 * @param[in] line_string line string
 * @return whether line string is drivable
 */
bool isLineStringDrivable(const lanelet::ConstLineString3d& line_string);

/**
 * @brief Return type of extractRegulatoryElements.
 */
struct ExtractRegulatoryElementsResult {
  std::vector<route_planning_msgs::msg::RegulatoryElement>
      regulatory_element_msgs;                      ///< regulatory element messages for route element
  std::vector<lanelet::Id> regulatory_element_ids;  ///< source IDs, parallel to regulatory_element_msgs
  std::vector<uint8_t> regulatory_element_idcs;     ///< indices of regulatory elements belonging to main lane
  std::vector<std::vector<uint8_t>>
      adjacent_left_regulatory_element_idcs;  ///< indices of regulatory elements belonging to left adjacent lanes
  std::vector<std::vector<uint8_t>>
      adjacent_right_regulatory_element_idcs;  ///< indices of regulatory elements belonging to right adjacent lanes
};

/**
 * @brief Return type of regulatoryElementCandidate.
 */
struct RegulatoryElementCandidate {
  lanelet::Id id;                                       ///< source ID of regulatory element
  route_planning_msgs::msg::RegulatoryElement message;  ///< regulatory element message including effect line
  bool lanelet_specific_reference_line = false;         ///< whether effect line belongs only to the given lanelet
};

/**
 * @brief Routing graph and traffic rules for one kind of traffic participant.
 */
struct ParticipantRoutingGraph {
  lanelet::traffic_rules::TrafficRulesPtr traffic_rules;  ///< traffic rules of participant
  lanelet::routing::RoutingGraphUPtr graph;               ///< routing graph built with traffic rules
};

/**
 * @brief Returns the counterclockwise arc length from the first ring point to the projection of a point onto the ring.
 *
 * The result is independent of the orientation in which the ring is stored, so positions of different points can be
 * compared by their counterclockwise order around the ring. Open and closed rings are supported.
 *
 * @param[in] ring outer ring of an area
 * @param[in] point point to project onto the ring
 * @return counterclockwise position in [0, perimeter), or 0 for degenerate rings
 */
double boundaryPosition(const lanelet::BasicPolygon2d& ring, const lanelet::BasicPoint2d& point);

/**
 * @brief Result of crossesOncoming.
 */
enum class CrossesOncoming {
  Left,      ///< exit lies completely beyond the oncoming entry, i.e. the movement turns left across oncoming traffic
  NotLeft,   ///< exit lies completely before the oncoming entry, i.e. the movement goes straight, turns right, or merges
  Ambiguous  ///< exit and oncoming entry overlap on the boundary, e.g. on a shared bidirectional lanelet
};

/**
 * @brief Determines whether a movement through an intersection Area turns left across the given oncoming traffic.
 *
 * Uses right-hand traffic: walking counterclockwise along the Area boundary from the approach, the exits to the right
 * come first, then the straight exit, the oncoming entry, and finally the exits to the left. Only this order is used,
 * so the result does not depend on turn angles. The exit is the interval between the start points of its bounds and
 * the oncoming entry is the interval between the end points of its bounds.
 *
 * @param[in] approach lanelet entering the Area
 * @param[in] exit first lanelet after the Area reached from approach
 * @param[in] oncoming lanelet entering the Area against the direction of approach
 * @param[in] ring outer ring of the Area
 * @return whether the movement crosses the oncoming entry
 */
CrossesOncoming crossesOncoming(const lanelet::ConstLanelet& approach,
                                const lanelet::ConstLanelet& exit,
                                const lanelet::ConstLanelet& oncoming,
                                const lanelet::BasicPolygon2d& ring);

/**
 * @brief Checks whether a priority lanelet itself has to yield to a lanelet in another RightOfWay of the same Area.
 *
 * Lanelet2 references a RightOfWay at the last lanelet before the intersection. A rule that only applies to left
 * turns (left turns yield to oncoming traffic) therefore appears as two reciprocal RightOfWay relations between
 * opposite approaches of the same Area.
 *
 * @param[in] priority lanelet with right of way over yielding
 * @param[in] yielding lanelet that yields to priority
 * @param[in] intersection_area_id ID of the Area referenced by both RightOfWay relations
 * @return true if a RightOfWay of the Area lists priority as yield and yielding as right_of_way
 */
bool yieldsToApproach(const lanelet::ConstLanelet& priority,
                      const lanelet::ConstLanelet& yielding,
                      lanelet::Id intersection_area_id);

/**
 * @brief Keeps a RightOfWay Yield unless every priority path through its intersection area misses the chosen route.
 *
 * The RightOfWay relation must reference exactly one Area with subtype `intersection` via role `intersection_area`.
 * Its geometry, including inner rings, must be valid and overlap the first route successor. Missing, ambiguous, or
 * invalid areas, dead ends inside the area, missing exits, and search limits retain the Yield rule.
 * Each relevant priority approach and legal direction must reach at least one exit. All reachable lanelets inside
 * the Area and their first exits are checked; loops are visited once, without requiring every branch to exit.
 * Conflicts are intersections, endpoint contacts, or shared segments of complete 2D centerlines, including approaches
 * and first exits. A shared lanelet always counts as a conflict.
 *
 * Reciprocal right of way (left turns yield to oncoming traffic): if a priority approach has to yield to the yielding
 * approach in another RightOfWay of the same Area (see yieldsToApproach) and the route does not turn left across this
 * priority approach (see crossesOncoming), conflicts with priority movements that turn left across the yielding
 * approach are ignored. Ambiguous movements are treated conservatively and retain the Yield rule.
 *
 * @param[in] path selected route through the intersection
 * @param[in] yield_lanelet_idx index of the yielding approach in path
 * @param[in] right_of_way relation that lists the priority approaches and references the intersection area
 * @param[in] priority_routing_graphs participant graphs used to follow all legal priority maneuvers in 2D
 * @return true if Yield must remain in the route message
 */
bool keepYieldForRoute(const lanelet::routing::LaneletPath& path,
                       size_t yield_lanelet_idx,
                       const lanelet::RightOfWay& right_of_way,
                       const std::vector<const ParticipantRoutingGraph*>& priority_routing_graphs);

/**
 * @brief Selects a rule that applies to the given lanelet and determines its effect line.
 *
 * Yield, stop, and traffic-light rules without an explicit line use the end of the affected lanelet.
 * Speed limits require an explicit line to appear as regulatory-element messages; lanelet-wide limits
 * remain available through LaneElement.speed_limit.
 *
 * @param[in] lanelet lanelet affected by the rule
 * @param[in] regulatory_element rule to extract
 * @return rule and effect line, if applicable
 */
std::optional<RegulatoryElementCandidate> regulatoryElementCandidate(
    const lanelet::ConstLanelet& lanelet, const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element);

/**
 * @brief Assigns rules on the shortest path to the route element before their first effect-line crossing.
 *
 * A yield rule is omitted only when keepYieldForRoute confirms that the priority movements do not conflict with
 * the selected route and satisfy its exit and validity checks.
 *
 * @param[in] path shortest path lanelets
 * @param[in] reference_line route centerline points
 * @param[in] lanelet_idx_by_point path index for each reference-line point
 * @param[in] priority_routing_graphs participant graphs used to follow priority maneuvers
 * @return regulatory elements for each reference-line point
 */
std::vector<std::vector<RegulatoryElementCandidate>> regulatoryElementsAlongRoute(
    const lanelet::routing::LaneletPath& path,
    const std::vector<Eigen::Vector2d>& reference_line,
    const std::vector<size_t>& lanelet_idx_by_point,
    const std::vector<const ParticipantRoutingGraph*>& priority_routing_graphs);

/**
 * @brief Extracts regulatory element information for a route element.
 *
 * Regulatory elements are queried from a lanelet and its adjacent lanelets. They are only considered if their reference
 * line intersects with the forward segment of the given point sequence. Adjacent lanes use their own centerlines
 * projected from the given point sequence for this intersection check. The main route uses
 * regulatoryElementsAlongRoute so lines beyond their source lanelet can be found.
 * Right-of-way rules apply only to yielding lanelets. All-way-stop rules use each lanelet's own stop line. For
 * right-of-way, all-way-stop, and traffic-light rules without a stop line, the lanelet end is used.
 *
 * @param[in] lanelet lanelet
 * @param[in] adjacent_left_lanelets left adjacent lanelets
 * @param[in] adjacent_right_lanelets right adjacent lanelets
 * @param[in] point_sequence point sequence (should be centerline of main lanelet)
 * @param[in] include_main_lanelet whether to process the main lanelet (false when route-wide assignments are used)
 * @return regulatory element information
 */
ExtractRegulatoryElementsResult extractRegulatoryElements(const lanelet::ConstLanelet& lanelet,
                                                          const std::vector<lanelet::ConstLanelet>& adjacent_left_lanelets,
                                                          const std::vector<lanelet::ConstLanelet>& adjacent_right_lanelets,
                                                          const PointSequence& point_sequence,
                                                          bool include_main_lanelet = true);

/**
 * @brief Extracts the reference/effect line of a regulatory element.
 *
 * Only the first reference line of the regulatory element is considered.
 * Only the end points of that reference line are considered.
 *
 * @param[in] regulatory_element regulatory element
 * @return reference line
 */
std::optional<std::array<geometry_msgs::msg::Point, 2>> regulatoryElementReferenceLine(
    const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element);

/**
 * @brief Extracts the cancel line of a regulatory element.
 *
 * Only the first cancel line of the regulatory element is considered.
 * Only the end points of that cancel line are considered.
 *
 * @param[in] regulatory_element regulatory element
 * @return cancel line
 */
std::optional<std::array<geometry_msgs::msg::Point, 2>> regulatoryElementCancelLine(
    const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element);

/**
 * @brief Extracts the sign/signal positions of a regulatory element.
 *
 * Only the first point of referenced line strings is considered.
 *
 * @param[in] regulatory_element regulatory element
 * @return positions
 */
std::vector<geometry_msgs::msg::Point> regulatoryElementPositions(
    const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element);

/**
 * @brief Extracts the type and meta value of a regulatory element.
 *
 * https://github.com/fzi-forschungszentrum-informatik/Lanelet2/blob/master/lanelet2_core/doc/RegulatoryElementTagging.md
 *
 * Type and meta value as in route_planning_msgs::msg::RegulatoryElement.
 *
 * @param[in] regulatory_element regulatory element
 * @return type and meta value
 */
std::pair<uint8_t, uint8_t> regulatoryElementType(const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element);

/**
 * @brief Extracts the speed limit of a regulatory element of subtype 'speed_limit'.
 *
 * As defined in route_planning_msgs::msg::RegulatoryElement.
 *
 * @param[in] regulatory_element regulatory element
 * @return speed limit [km/h]
 */
uint8_t regulatoryElementSpeedLimit(const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element);

/**
 * @brief Extracts the lane boundary type of a lanelet line.
 *
 * Lane boundary type as in route_planning_msgs::msg::LaneBoundary.
 *
 * @param[in] line lanelet line
 * @return lane boundary type
 */
uint8_t laneBoundaryType(const lanelet::ConstLineString2d& line);

/**
 * @brief Extracts the speed limit of a lanelet.
 *
 * Uses lanelet traffic rules to determine the speed limit for the whole lanelet.
 *
 * If `consider_regulatory_elements` is true, speed-limit regulatory elements attached to the lanelet may override the
 * lanelet-wide speed limit according to lanelet traffic rules.
 * If `consider_regulatory_elements` is false, only the lanelet's own `speed_limit` and
 * `speed_limit_mandatory` attributes are considered.
 *
 * As defined in route_planning_msgs::msg::RegulatoryElement.
 *
 * @param[in] lanelet lanelet
 * @param[in] consider_regulatory_elements whether to consider regulatory elements related to the lanelet
 * @return speed limit [km/h]
 */
uint8_t speedLimit(const lanelet::ConstLanelet& lanelet, const bool consider_regulatory_elements = true);

/**
 * @brief Extracts the speed limit of a lanelet at a specific position on that lanelet.
 *
 * Speed-limit regulatory elements take precedence over the lanelet-wide speed limit, but only once the given point is
 * behind the regulatory element's reference line and, if present, still before its cancel line.
 *
 * If no applicable speed-limit regulatory element is active at the given point, this falls back to the lanelet-wide
 * speed limit. If the point is still before an intersecting reference line, the fallback ignores regulatory elements
 * and uses only the lanelet's own speed-limit attributes.
 *
 * This implementation considers only the first reference line and first cancel line of a speed-limit regulatory
 * element, using their end points.
 *
 * As defined in route_planning_msgs::msg::RegulatoryElement.
 *
 * @param[in] lanelet lanelet
 * @param[in] point point on or near the lanelet
 * @return speed limit [km/h]
 */
uint8_t speedLimit(const lanelet::ConstLanelet& lanelet, const Eigen::Vector2d& point);

/**
 * @brief Extracts the suggested turn signal of a lanelet.
 *
 * Checks for the attribute `suggested_turn_signal` with values `left`, `right`, or `hazard`.
 * Checks for the attribute `suggested_turn_signal_distance_ahead` to get the suggested distance ahead for the turn signal.
 *
 * @param[in] lanelet lanelet
 * @param[in] logger logger (for error logging)
 * @return suggested turn signal and distance ahead
 */
std::tuple<uint8_t, int> suggestedTurnSignal(const lanelet::ConstLanelet& lanelet, const rclcpp::Logger& logger);

/**
 * @brief Get German traffic rules for the given participant.
 *
 * @param[in] participant traffic participant, defaulting to vehicle
 * @return traffic rules
 */
// NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-array-to-pointer-decay)
lanelet::traffic_rules::TrafficRulesPtr getTrafficRules(const std::string& participant = lanelet::Participants::Vehicle);

/**
 * @brief Find lanelet at arbitrary point.
 *
 * Finds closest passable lanelet within 10m of the given point.
 * Only considers the 5 closest lanelets.
 *
 * @param[in] point point
 * @param[in] map map
 * @param[in] traffic_rules traffic rules
 * @return matching lanelet
 */
std::optional<lanelet::ConstLanelet> laneletAtPoint(
    const Eigen::Vector2d& point,
    const lanelet::LaneletMapConstPtr& map,
    const std::optional<lanelet::traffic_rules::TrafficRulesPtr> traffic_rules = std::nullopt);

/**
 * @brief Follows a lanelet's and following lanelets' centerline for a given distance.
 *
 * If lanelets cannot be followed anymore, returns the last lanelet.
 *
 * @param[in] routing_graph routing graph
 * @param[in] lanelet current lanelet
 * @param[in] position position on current lanelet
 * @param[in] distance distance to follow lanelets (may be negative to follow in opposite direction)
 * @return followed lanelet
 */
lanelet::ConstLanelet followLaneletsAlongRoutingGraph(const lanelet::routing::RoutingGraphUPtr& routing_graph,
                                                      const lanelet::ConstLanelet& lanelet,
                                                      const Eigen::Vector2d& position,
                                                      const double distance);

/**
 * @brief Return type of resampleCenterlinesAlongPath.
 */
struct ResampleCenterlinesAlongPathResult {
  std::vector<Eigen::Vector3d> centerline;   ///< resampled centerline
  std::vector<size_t> lanelet_idx_by_point;  ///< lanelet index in path for each point
};

/**
 * @brief Equidistantly resamples lanelet centerlines along a path to one joint centerline.
 *
 * @param[in] path path
 * @param[in] delta_s sampling distance
 * @param[in] monotonically whether to ensure that the centerline cannot make turns greater than 90 degrees
 * @return resampled centerline and lanelet index by point
 */
ResampleCenterlinesAlongPathResult resampleCenterlinesAlongPath(const lanelet::routing::LaneletPath& path,
                                                                const double delta_s,
                                                                bool monotonically);

/**
 * @brief Computes the traveled distance along the route.
 *
 * Accurate to the level of route elements.
 * Ignores route undershoot.
 *
 * @param[in] route route
 * @return traveled distance [m]
 */
double distanceTraveled(const route_planning_msgs::msg::Route& route);

/**
 * @brief Computes the remaining distance along the route.
 *
 * Accurate to the level of route elements.
 * Ignores route overshoot.
 *
 * @param[in] route route
 * @return remaining distance [m]
 */
double distanceRemaining(const route_planning_msgs::msg::Route& route);

/**
 * @brief Estimate remaining time for a route based on speed limits.
 *
 * @param[in] route route
 * @param[in] reference_speed reference speed if speed limit is not set [m/s]
 * @return estimated remaining time [s]
 */
double estimateRemainingTime(const route_planning_msgs::msg::Route& route, const double reference_speed = 50.0 / 3.6);

/**
 * @brief Postprocesses a route message, filling missing information that can be inferred from other message contents.
 *
 * This includes:
 * - orientation of each lane element's reference pose based on preceding and following points
 * - propagation of suggested turn signals backwards along the route based on distance ahead information
 *
 * @param[in,out] route_msg route message to postprocess
 * @param[in] suggested_turn_signal_distance_ahead_by_route_element_by_lane_element suggested turn signal distances ahead by route element and lane element indices
 */
void postprocessRouteMessage(
    route_planning_msgs::msg::Route& route_msg,
    std::vector<std::vector<int>>& suggested_turn_signal_distance_ahead_by_route_element_by_lane_element);

/**
 * @brief Sorts lanelet candidates by their matching cost for a 2D point.
 *
 * Points inside a lanelet are favored, lateral distance is penalized quadratically, and non-passable lanelets receive
 * an additional penalty if traffic rules are available.
 *
 * Derived simplified implementation from deprecated lanelet2_utilties package.
 *
 * @param[in] point point to match
 * @param[in,out] lanelets_with_distances candidate lanelets from lanelet::geometry::findNearest
 * @param[in] traffic_rules optional traffic rules used to penalize non-passable lanelets
 */
void sortLaneletsByMatchingCost(const lanelet::BasicPoint2d& point,
                                std::vector<std::pair<double, lanelet::ConstLanelet>>& lanelets_with_distances,
                                const std::optional<lanelet::traffic_rules::TrafficRulesPtr>& traffic_rules = std::nullopt);

}  // namespace lanelet2_route_planning
