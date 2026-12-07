// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <regex>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/LaneletMap.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_core/primitives/BasicRegulatoryElements.h>
#include <lanelet2_core/utility/Units.h>
#include <lanelet2_routing/Route.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>
#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/covered_by.hpp>
#include <boost/geometry/algorithms/is_valid.hpp>
#include <boost/geometry/algorithms/relate.hpp>
#include <route_planning_msgs_utils/route_access.hpp>

#include "lanelet2_route_planning/conversions.hpp"
#include "lanelet2_route_planning/geometry.hpp"
#include "lanelet2_route_planning/utils.hpp"

namespace lanelet2_route_planning {

std::optional<lanelet::routing::Route> getRoute(const lanelet::routing::RoutingGraphUPtr& routing_graph,
                                                const std::vector<lanelet::ConstLanelet>& route_lanelets) {
  if (route_lanelets.empty()) {
    return std::nullopt;
  }

  const lanelet::ConstLanelet& start_lanelet = route_lanelets.front();
  std::vector<lanelet::ConstLanelet> intermediate_lanelets(route_lanelets.begin() + 1, route_lanelets.end() - 1);
  const lanelet::ConstLanelet& destination_lanelet = route_lanelets.back();

  // compute default route
  const int routing_cost_id = 0;  // RoutingCostDistance
  const bool with_lane_changes = true;
  auto route =
      routing_graph->getRouteVia(start_lanelet, intermediate_lanelets, destination_lanelet, routing_cost_id, with_lane_changes);

  // compute route alternatives with inverted start/destination lanelets (useful, if they are bidirectional)
  auto route_alternative1 =
      routing_graph->getRouteVia(start_lanelet.invert(), intermediate_lanelets, destination_lanelet, routing_cost_id);
  auto route_alternative2 =
      routing_graph->getRouteVia(start_lanelet, intermediate_lanelets, destination_lanelet.invert(), routing_cost_id);
  auto route_alternative3 =
      routing_graph->getRouteVia(start_lanelet.invert(), intermediate_lanelets, destination_lanelet.invert(), routing_cost_id);
  std::vector<lanelet::routing::Route> route_alternatives;
  if (route) route_alternatives.push_back(std::move(*route));
  if (route_alternative1) route_alternatives.push_back(std::move(*route_alternative1));
  if (route_alternative2) route_alternatives.push_back(std::move(*route_alternative2));
  if (route_alternative3) route_alternatives.push_back(std::move(*route_alternative3));

  // select shortest route
  auto shortest_route_ptr = std::min_element(
      route_alternatives.begin(), route_alternatives.end(),
      [](const lanelet::routing::Route& a, const lanelet::routing::Route& b) { return a.length2d() < b.length2d(); });

  if (shortest_route_ptr == route_alternatives.end()) {
    return std::nullopt;
  }
  auto shortest_route = std::optional<lanelet::routing::Route>(std::move(*shortest_route_ptr));
  return shortest_route;
}

size_t indexOfLineStringPointClosestToPoint(const std::vector<Eigen::Vector2d>& line_string,
                                            const Eigen::Vector2d& point,
                                            const bool consider_order,
                                            const bool behind,
                                            const size_t first_idx) {
  if (line_string.empty()) {
    return 0;
  }

  const size_t search_start = std::min(first_idx, line_string.size() - 1);
  size_t idx_closest = search_start;
  double min_distance = std::numeric_limits<double>::infinity();
  for (size_t i = search_start; i < line_string.size(); ++i) {
    double distance = (line_string[i] - point).norm();
    if (distance < min_distance) {
      min_distance = distance;
      idx_closest = i;
    }
  }

  // if considering order, make sure to return the point behind or ahead of the given point
  if (consider_order) {
    idx_closest = considerOrderForPointMatchedToLineString(line_string, point, idx_closest, behind);
  }

  return std::max(search_start, idx_closest);
}

size_t matchPointToLineString(const std::vector<Eigen::Vector2d>& line_string,
                              const Eigen::Vector2d& point,
                              const size_t idx_indication,
                              const bool consider_order,
                              const bool behind) {
  if (line_string.empty()) {
    return 0;
  }

  // constants
  const double max_delta_s = 10.0;
  const double max_local_distance = 10.0;

  size_t idx_closest = 0;
  double min_distance = std::numeric_limits<double>::infinity();
  const size_t start_idx = std::min(idx_indication, line_string.size() - 1);

  // loop over points in front of and behind the given index
  for (int direction : {1, -1}) {
    double delta_s = 0.0;
    size_t idx = start_idx;
    // only check points within the local range of max_delta_s
    while (delta_s <= max_delta_s && idx < line_string.size()) {
      double distance = (line_string[idx] - point).norm();
      if (distance < min_distance) {
        min_distance = distance;
        idx_closest = idx;
      }
      if (direction == 1) {
        if (idx + 1 >= line_string.size()) break;
        delta_s += (line_string[idx + 1] - line_string[idx]).norm();
      } else {
        if (idx == 0) break;
        delta_s += (line_string[idx] - line_string[idx - 1]).norm();
      }
      idx += direction;
    }
  }

  // check if closest local point is within max distance, else find globally closest point
  if (min_distance > max_local_distance) {
    idx_closest = indexOfLineStringPointClosestToPoint(line_string, point, consider_order, behind);
  } else if (consider_order) {
    // if considering order, make sure to return the point behind or ahead of the given point
    idx_closest = considerOrderForPointMatchedToLineString(line_string, point, idx_closest, behind);
  }

  return idx_closest;
}

size_t considerOrderForPointMatchedToLineString(const std::vector<Eigen::Vector2d>& line_string,
                                                const Eigen::Vector2d& point,
                                                const size_t idx_closest,
                                                const bool behind) {
  if (line_string.empty()) {
    return 0;
  }

  size_t new_idx_closest = idx_closest;
  Eigen::Vector2d closest_point_to_next;
  const Eigen::Vector2d closest_point_to_point = point - line_string[idx_closest];
  if (idx_closest + 1 < line_string.size()) {
    closest_point_to_next = line_string[idx_closest + 1] - line_string[idx_closest];
  } else if (idx_closest > 0) {
    closest_point_to_next = line_string[idx_closest] - line_string[idx_closest - 1];
  } else {
    return idx_closest;
  }

  // use angle to check if closest point is behind or ahead of the given point
  const double angle = angleBetweenVectors(closest_point_to_point, closest_point_to_next);
  if (behind && std::abs(angle) > M_PI_2) {
    new_idx_closest = idx_closest > 0 ? idx_closest - 1 : 0;
  } else if (!behind && std::abs(angle) < M_PI_2) {
    new_idx_closest = idx_closest + 1;
  } else {
    new_idx_closest = idx_closest;
  }
  new_idx_closest = std::clamp(new_idx_closest, size_t{0}, line_string.size() - 1);

  return new_idx_closest;
}

bool changesLaneFromPointToPoint(const Eigen::Vector2d& point,
                                 const Eigen::Vector2d& next_point,
                                 const double sampling_distance) {
  const double epsilon = 1e-6;
  return ((next_point - point).norm() > (sampling_distance + epsilon));
}

std::vector<lanelet::ConstLanelet> adjacentLeftOrRightLanelets(const lanelet::ConstLanelet& lanelet,
                                                               const lanelet::routing::RoutingGraphUPtr& routing_graph,
                                                               bool left,
                                                               bool sort_from_left) {
  std::vector<lanelet::ConstLanelet> adjacent_lanelets;
  const int routing_cost_id = 0;  // RoutingCostDistance
  lanelet::routing::LaneletRelations relations =
      left ? routing_graph->leftRelations(lanelet, routing_cost_id) : routing_graph->rightRelations(lanelet, routing_cost_id);
  for (const auto& relation : relations) {
    if ((left && (relation.relationType == lanelet::routing::RelationType::Left ||
                  relation.relationType == lanelet::routing::RelationType::AdjacentLeft)) ||
        (!left && (relation.relationType == lanelet::routing::RelationType::Right ||
                   relation.relationType == lanelet::routing::RelationType::AdjacentRight))) {
      adjacent_lanelets.push_back(relation.lanelet);
    }
  }

  if ((left && sort_from_left) || (!left && !sort_from_left)) {
    std::reverse(adjacent_lanelets.begin(), adjacent_lanelets.end());
  }

  return adjacent_lanelets;
}

std::vector<ProjectedLaneletPoints> projectPointToLaneletLines(const Eigen::Vector2d& point,
                                                               const Eigen::Vector2d& prev_point,
                                                               const Eigen::Vector2d& next_point,
                                                               const std::vector<lanelet::ConstLanelet>& lanelets,
                                                               const rclcpp::Logger& logger) {
  std::vector<ProjectedLaneletPoints> projected_points_per_lanelet;

  // loop over lanelets
  for (const auto& lanelet : lanelets) {
    ProjectedLaneletPoints projected_points;

    // project point to left bounds
    if (auto result = projectPointToLineStringAlongNormal(point, prev_point, next_point,
                                                          toEigen(lanelet.leftBound2d().basicLineString()))) {
      projected_points.left_bound_point = result->projected_point;
    } else {
      RCLCPP_WARN(logger, "Failed to project point (%.3f, %.3f) to left bounds of lanelet %ld", point.x(), point.y(),
                  lanelet.id());
    }

    // project point to centerline
    if (auto result = projectPointToLineStringAlongNormal(point, prev_point, next_point,
                                                          toEigen(lanelet.centerline2d().basicLineString()))) {
      projected_points.centerline_point = result->projected_point;
    } else {
      RCLCPP_WARN(logger, "Failed to project point (%.3f, %.3f) to centerline of lanelet %ld", point.x(), point.y(),
                  lanelet.id());
    }

    // project point to right bounds
    if (auto result = projectPointToLineStringAlongNormal(point, prev_point, next_point,
                                                          toEigen(lanelet.rightBound2d().basicLineString()))) {
      projected_points.right_bound_point = result->projected_point;
    } else {
      RCLCPP_WARN(logger, "Failed to project point (%.3f, %.3f) to right bounds of lanelet %ld", point.x(), point.y(),
                  lanelet.id());
    }

    projected_points_per_lanelet.push_back(projected_points);
  }

  return projected_points_per_lanelet;
}

std::optional<int> computeFollowingLaneIdxOffset(const lanelet::ConstLanelet& lanelet,
                                                 const lanelet::ConstLanelet& lanelet_of_next_point,
                                                 const lanelet::routing::RoutingGraphUPtr& routing_graph) {
  int following_lane_idx_offset = 0;
  if (lanelet_of_next_point.id() != lanelet.id()) {
    // get adjacent lanelets of current lanelet
    std::vector<lanelet::ConstLanelet> adjacent_left_lanelets = adjacentLeftOrRightLanelets(lanelet, routing_graph, true);
    std::vector<lanelet::ConstLanelet> adjacent_right_lanelets = adjacentLeftOrRightLanelets(lanelet, routing_graph, false);
    const int suggested_lane_idx = static_cast<int>(adjacent_left_lanelets.size());

    // get adjacent lanelets of next lanelet (lanelet of next point)
    std::vector<lanelet::ConstLanelet> adjacent_left_lanelets_of_next_lanelet =
        adjacentLeftOrRightLanelets(lanelet_of_next_point, routing_graph, true);
    std::vector<lanelet::ConstLanelet> adjacent_right_lanelets_of_next_lanelet =
        adjacentLeftOrRightLanelets(lanelet_of_next_point, routing_graph, false);
    std::vector<lanelet::ConstLanelet> adjacent_lanelets_of_next_lanelet = adjacent_left_lanelets_of_next_lanelet;
    adjacent_lanelets_of_next_lanelet.push_back(lanelet_of_next_point);
    adjacent_lanelets_of_next_lanelet.insert(adjacent_lanelets_of_next_lanelet.end(),
                                             adjacent_right_lanelets_of_next_lanelet.begin(),
                                             adjacent_right_lanelets_of_next_lanelet.end());

    // find following lanelet of current lanelet and adjacent lanelets in adjacent lanelets of next lanelet
    std::vector<std::vector<lanelet::ConstLanelet>> lanelet_groups = {{lanelet}, adjacent_left_lanelets, adjacent_right_lanelets};
    std::vector<int> lanelet_group_offset_factors = {0, 1, -1};
    following_lane_idx_offset = std::numeric_limits<int>::max();

    // first try to match following lanelet of current lanelet, then of adjacent left lanelets, then of adjacent right lanelets
    for (size_t group_idx = 0; group_idx < lanelet_groups.size(); ++group_idx) {
      const auto& lanelet_group = lanelet_groups[group_idx];
      int group_offset_factor = lanelet_group_offset_factors[group_idx];

      // loop over all lanelets in group
      for (size_t a = 0; a < lanelet_group.size(); ++a) {
        auto following_lanelets = routing_graph->following(lanelet_group[a], false);
        if (following_lanelets.empty()) {
          continue;
        }
        auto following_lanelet = following_lanelets.front();
        size_t following_lanelet_idx = 0;
        size_t follow_further_idx =
            0;  // counter for following lanelets more than once (e.g., if sampling skipped short lanelets)
        size_t max_follow_further_iterations = 3;  // maximum number of following lanelets to check

        // loop until following lanelet is found in adjacent lanelets of next lanelet
        while (following_lane_idx_offset == std::numeric_limits<int>::max()) {
          // check all adjacent lanelets of next lanelet
          for (size_t l = 0; l < adjacent_lanelets_of_next_lanelet.size(); ++l) {
            if (following_lanelet.id() == adjacent_lanelets_of_next_lanelet[l].id()) {
              following_lane_idx_offset =
                  static_cast<int>(l) - suggested_lane_idx + group_offset_factor * static_cast<int>(a + 1);
              break;
            }
          }

          // check abort conditions
          follow_further_idx++;
          if (follow_further_idx >= max_follow_further_iterations) {
            break;
          }

          // get next following lanelet
          following_lanelet_idx++;
          if (following_lanelet_idx < following_lanelets.size()) {
            following_lanelet = following_lanelets[following_lanelet_idx];
          } else {
            following_lanelets = routing_graph->following(following_lanelet, false);
            if (following_lanelets.empty()) {
              continue;
            }
            following_lanelet = following_lanelets.front();
            following_lanelet_idx = 0;
          }
        }

        if (following_lane_idx_offset != std::numeric_limits<int>::max()) {
          break;
        }
      }

      if (following_lane_idx_offset != std::numeric_limits<int>::max()) {
        break;
      }
    }

    if (following_lane_idx_offset == std::numeric_limits<int>::max()) {
      // could not match following lanelets to adjacent lanelets of lanelet of next point
      return std::nullopt;
    }
  }

  return following_lane_idx_offset;
}

route_planning_msgs::msg::RouteElement createMinimalRouteElement(const geometry_msgs::msg::Point& position,
                                                                 const geometry_msgs::msg::Quaternion& orientation,
                                                                 double s,
                                                                 bool will_change_suggested_lane,
                                                                 uint8_t speed_limit) {
  // create RouteElement
  route_planning_msgs::msg::RouteElement route_element_msg;
  route_element_msg.suggested_lane_idx = 0;
  route_element_msg.will_change_suggested_lane = will_change_suggested_lane;
  route_element_msg.s = s;
  route_element_msg.is_enriched = false;
  // route_element_msg.left_boundary not set in global route
  // route_element_msg.right_boundary not set in global route
  // route_element_msg.regulatory_elements not set in global route

  // create LaneElement
  route_planning_msgs::msg::LaneElement lane_element_msg;
  lane_element_msg.reference_pose.position = position;
  lane_element_msg.reference_pose.orientation = orientation;
  // lane_element_msg.left_boundary not set in global route
  // lane_element_msg.right_boundary not set in global route
  lane_element_msg.speed_limit = speed_limit;
  // lane_element_msg.regulatory_element_idcs not set in global route
  lane_element_msg.following_lane_idx = 0;
  lane_element_msg.has_following_lane_idx = !will_change_suggested_lane;
  route_element_msg.lane_elements.push_back(lane_element_msg);

  return route_element_msg;
}

std::pair<Eigen::Vector2d, Eigen::Vector2d> extractDrivableSpace(const lanelet::LineStringLayer& line_string_layer,
                                                                 const PointSequence& point_sequence,
                                                                 const double max_distance) {
  // find all line strings within max_distance
  const lanelet::BasicLineString2d line_to_search_around = {point_sequence.current, point_sequence.next};
  std::vector<std::pair<double, lanelet::ConstLineString3d>> line_strings_and_distances =
      lanelet::geometry::findWithin2d(line_string_layer, line_to_search_around, max_distance);

  // collect all intersections of the normal through the current point with nearby line strings
  const std::vector<Eigen::Vector2d> normal_line = {
      point_sequence.current,
      point_sequence.current + normalOfPointAlongLineString(point_sequence.current, point_sequence.prev, point_sequence.next)};
  std::vector<std::pair<Eigen::Vector2d, size_t>> projected_points_and_line_string_idcs;
  for (size_t l = 0; l < line_strings_and_distances.size(); ++l) {
    const auto& line_string = line_strings_and_distances[l].second;
    const std::vector<Eigen::Vector2d> line_string_2d = to2d(toEigen(line_string.basicLineString()));
    for (size_t i = 1; i < line_string_2d.size(); ++i) {
      const std::vector<Eigen::Vector2d> line_segment = {line_string_2d[i - 1], line_string_2d[i]};
      auto intersection = intersectionOfLines(normal_line, line_segment);
      if (!intersection || !intersection->intersects_line2) {
        continue;
      }

      const Eigen::Vector2d& projected_point = intersection->intersection;
      if ((projected_point - point_sequence.current).norm() > max_distance) {
        continue;
      }

      projected_points_and_line_string_idcs.emplace_back(projected_point, l);
    }
  }

  // sort projected points by distance to current point
  std::sort(projected_points_and_line_string_idcs.begin(), projected_points_and_line_string_idcs.end(),
            [&point_sequence](const auto& a, const auto& b) {
              return (a.first - point_sequence.current).norm() < (b.first - point_sequence.current).norm();
            });

  // split projected points into those left and those right of current point
  const Eigen::Vector2d tangent = tangentOfPointAlongLineString(point_sequence.current, point_sequence.prev, point_sequence.next);
  std::vector<std::pair<Eigen::Vector2d, size_t>> left_projected_points_and_line_string_idcs,
      right_projected_points_and_line_string_idcs;
  for (const auto& projected_point_and_line_string_idx : projected_points_and_line_string_idcs) {
    // determine left/right based on angle between tangent and vector to projected point
    const Eigen::Vector2d point_to_projected_point = projected_point_and_line_string_idx.first - point_sequence.current;
    const double angle = angleBetweenVectors(tangent, point_to_projected_point);
    if (angle > 0) {
      left_projected_points_and_line_string_idcs.emplace_back(projected_point_and_line_string_idx);
    } else {
      right_projected_points_and_line_string_idcs.emplace_back(projected_point_and_line_string_idx);
    }
  }

  // find drivable space bounds by following projected points until corresponding line string is not passable anymore
  Eigen::Vector2d drivable_space_left, drivable_space_right;
  bool is_drivable_space_left_limited_by_line_strings = false;
  bool is_drivable_space_right_limited_by_line_strings = false;
  for (const auto& projected_point_and_line_string_idx : left_projected_points_and_line_string_idcs) {
    const auto& line_string = line_strings_and_distances[projected_point_and_line_string_idx.second].second;
    if (!isLineStringDrivable(line_string)) {
      drivable_space_left = projected_point_and_line_string_idx.first;
      is_drivable_space_left_limited_by_line_strings = true;
      break;
    }
  }
  for (const auto& projected_point_and_line_string_idx : right_projected_points_and_line_string_idcs) {
    const auto& line_string = line_strings_and_distances[projected_point_and_line_string_idx.second].second;
    if (!isLineStringDrivable(line_string)) {
      drivable_space_right = projected_point_and_line_string_idx.first;
      is_drivable_space_right_limited_by_line_strings = true;
      break;
    }
  }

  // if drivable space is not limited by line strings, use maximum distance
  const Eigen::Vector2d normal = normalOfPointAlongLineString(point_sequence.current, point_sequence.prev, point_sequence.next);
  if (!is_drivable_space_left_limited_by_line_strings) {
    drivable_space_left = point_sequence.current - normal * max_distance;
  }
  if (!is_drivable_space_right_limited_by_line_strings) {
    drivable_space_right = point_sequence.current + normal * max_distance;
  }

  return {drivable_space_left, drivable_space_right};
}

bool isLineStringDrivable(const lanelet::ConstLineString3d& line_string) {
  const std::unordered_set<std::string> drivable_types = {"arrow",        "bike_marking", "centerline",    "curbstone",
                                                          "lane_center",  "line_thick",   "line_thin",     "pedestrian_marking",
                                                          "roadpainting", "stop_line",    "traffic_light", "virtual",
                                                          "zebra_marking"};
  if (line_string.hasAttribute("type")) {
    std::string type = line_string.attribute("type").value();
    if (drivable_types.count(type) > 0) {
      if (type == "curbstone") {
        if (!line_string.hasAttribute("subtype") || line_string.attribute("subtype").value() != "low") {
          return false;
        }
      }
      return true;
    }
    return line_string.hasAttribute("HoldingLine");
  }
  return false;
}

std::optional<RegulatoryElementCandidate> regulatoryElementCandidate(
    const lanelet::ConstLanelet& lanelet, const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element) {
  // only consider right-of-way rules for lanelets that have to yield
  const auto right_of_way = std::dynamic_pointer_cast<const lanelet::RightOfWay>(regulatory_element);
  if (right_of_way && right_of_way->getManeuver(lanelet) != lanelet::ManeuverType::Yield) {
    return std::nullopt;
  }
  const auto all_way_stop = std::dynamic_pointer_cast<const lanelet::AllWayStop>(regulatory_element);
  const auto traffic_light = std::dynamic_pointer_cast<const lanelet::TrafficLight>(regulatory_element);

  // create RegulatoryElement and skip unsupported types
  RegulatoryElementCandidate candidate;
  candidate.id = regulatory_element->id();
  candidate.message.has_validity_stamp = false;
  candidate.message.validity_stamp = builtin_interfaces::msg::Time();
  std::tie(candidate.message.type, candidate.message.meta_value) = regulatoryElementType(regulatory_element);
  if (candidate.message.type != route_planning_msgs::msg::RegulatoryElement::TYPE_YIELD &&
      candidate.message.type != route_planning_msgs::msg::RegulatoryElement::TYPE_STOP &&
      candidate.message.type != route_planning_msgs::msg::RegulatoryElement::TYPE_TRAFFIC_LIGHT &&
      candidate.message.type != route_planning_msgs::msg::RegulatoryElement::TYPE_SPEED_LIMIT) {
    return std::nullopt;
  }

  // extract reference line, using the lanelet-specific stop line for all-way stops
  auto reference_line = regulatoryElementReferenceLine(regulatory_element);
  bool has_stop_line = false;
  if (all_way_stop) {
    const auto participants = all_way_stop->lanelets();
    if (std::find(participants.begin(), participants.end(), lanelet) == participants.end()) {
      return std::nullopt;
    }
    candidate.lanelet_specific_reference_line = true;
    reference_line = std::nullopt;
    if (auto stop_line = all_way_stop->getStopLine(lanelet)) {
      has_stop_line = true;
      if (stop_line->size() < 2) {
        return std::nullopt;
      }
      reference_line =
          std::array<geometry_msgs::msg::Point, 2>{toRos(stop_line->front().basicPoint()), toRos(stop_line->back().basicPoint())};
    }
  } else if (right_of_way) {
    has_stop_line = static_cast<bool>(right_of_way->stopLine());
  } else if (traffic_light) {
    has_stop_line = static_cast<bool>(traffic_light->stopLine());
  }
  if (has_stop_line && !reference_line) {
    return std::nullopt;
  }

  // use lanelet end as reference line for yield, stop, and traffic-light rules without stop line
  if (!has_stop_line && (right_of_way || all_way_stop || traffic_light)) {
    if (lanelet.leftBound().empty() || lanelet.rightBound().empty()) {
      return std::nullopt;
    }
    reference_line = std::array<geometry_msgs::msg::Point, 2>{toRos(lanelet.leftBound().back().basicPoint()),
                                                              toRos(lanelet.rightBound().back().basicPoint())};
    candidate.lanelet_specific_reference_line = true;
  }
  if (!reference_line) {
    return std::nullopt;
  }

  // set reference line and sign positions
  candidate.message.reference_line = *reference_line;
  candidate.message.positions = regulatoryElementPositions(regulatory_element);
  return candidate;
}

double boundaryPosition(const lanelet::BasicPolygon2d& ring, const lanelet::BasicPoint2d& point) {
  if (ring.size() < 2) {
    return 0.0;
  }

  // find closest ring segment and accumulate arc length in stored order
  double perimeter = 0.0;
  double signed_double_area = 0.0;
  double position = 0.0;
  double closest_squared_distance = std::numeric_limits<double>::max();
  for (size_t i = 0; i < ring.size(); ++i) {
    const lanelet::BasicPoint2d& start = ring[i];
    const lanelet::BasicPoint2d& end = ring[(i + 1) % ring.size()];
    const lanelet::BasicPoint2d segment = end - start;
    const double length = segment.norm();
    signed_double_area += start.x() * end.y() - end.x() * start.y();
    const double t = length > 0.0 ? std::clamp((point - start).dot(segment) / (length * length), 0.0, 1.0) : 0.0;
    const double squared_distance = (start + t * segment - point).squaredNorm();
    if (squared_distance < closest_squared_distance) {
      closest_squared_distance = squared_distance;
      position = perimeter + t * length;
    }
    perimeter += length;
  }
  if (perimeter <= 0.0) {
    return 0.0;
  }

  // measure counterclockwise regardless of the stored ring orientation
  if (signed_double_area < 0.0) {
    position = perimeter - position;
  }
  return std::fmod(position, perimeter);
}

CrossesOncoming crossesOncoming(const lanelet::ConstLanelet& approach,
                                const lanelet::ConstLanelet& exit,
                                const lanelet::ConstLanelet& oncoming,
                                const lanelet::BasicPolygon2d& ring) {
  // tolerance for exit and oncoming entry touching at a shared bound point
  constexpr double kContactTolerance = 0.01;
  if (approach.leftBound2d().empty() || approach.rightBound2d().empty() || exit.leftBound2d().empty() ||
      exit.rightBound2d().empty() || oncoming.leftBound2d().empty() || oncoming.rightBound2d().empty()) {
    return CrossesOncoming::Ambiguous;
  }
  double perimeter = 0.0;
  for (size_t i = 0; i < ring.size(); ++i) {
    perimeter += (ring[(i + 1) % ring.size()] - ring[i]).norm();
  }
  if (perimeter <= 0.0) {
    return CrossesOncoming::Ambiguous;
  }

  // counterclockwise distance along the boundary, starting at the approach entry
  const lanelet::BasicPoint2d approach_entry =
      0.5 * (approach.leftBound2d().back().basicPoint() + approach.rightBound2d().back().basicPoint());
  const double approach_position = boundaryPosition(ring, approach_entry);
  const auto distanceFromApproach = [&](const lanelet::ConstPoint2d& point) {
    return std::fmod(boundaryPosition(ring, point.basicPoint()) - approach_position + perimeter, perimeter);
  };
  // initializer lists return values instead of references to temporaries
  const auto [exit_first, exit_last] =
      std::minmax({distanceFromApproach(exit.leftBound2d().front()), distanceFromApproach(exit.rightBound2d().front())});
  const auto [oncoming_first, oncoming_last] =
      std::minmax({distanceFromApproach(oncoming.leftBound2d().back()), distanceFromApproach(oncoming.rightBound2d().back())});

  // compare order of exit and oncoming entry
  if (exit_first >= oncoming_last - kContactTolerance) {
    return CrossesOncoming::Left;
  }
  if (exit_last <= oncoming_first + kContactTolerance) {
    return CrossesOncoming::NotLeft;
  }
  return CrossesOncoming::Ambiguous;
}

bool yieldsToApproach(const lanelet::ConstLanelet& priority,
                      const lanelet::ConstLanelet& yielding,
                      lanelet::Id intersection_area_id) {
  const auto contains = [](const lanelet::ConstLanelets& lanelets, lanelet::Id id) {
    return std::any_of(lanelets.begin(), lanelets.end(), [id](const auto& lanelet) { return lanelet.id() == id; });
  };
  const auto right_of_ways = priority.regulatoryElementsAs<lanelet::RightOfWay>();
  return std::any_of(right_of_ways.begin(), right_of_ways.end(), [&](const auto& right_of_way) {
    const auto areas = right_of_way->template getParameters<lanelet::ConstArea>("intersection_area");
    return areas.size() == 1 && areas.front().id() == intersection_area_id &&
           contains(right_of_way->yieldLanelets(), priority.id()) && contains(right_of_way->rightOfWayLanelets(), yielding.id());
  });
}

bool keepYieldForRoute(const lanelet::routing::LaneletPath& path,
                       size_t yield_lanelet_idx,
                       const lanelet::RightOfWay& right_of_way,
                       const std::vector<const ParticipantRoutingGraph*>& priority_routing_graphs) {
  // lanelets belong to the intersection if their interiors overlap with the intersection area
  const auto overlapsIntersection = [](const lanelet::ConstLanelet& lanelet, const lanelet::BasicPolygonWithHoles2d& polygon) {
    using Mask = boost::geometry::de9im::static_mask<'T', '*', '*', '*', '*', '*', '*', '*', '*'>;
    return boost::geometry::relate(lanelet::CompoundHybridPolygon2d(lanelet.polygon2d()), polygon, Mask());
  };

  // keep yield if inputs are incomplete
  if (priority_routing_graphs.empty() || yield_lanelet_idx >= path.size() || path.size() - yield_lanelet_idx < 2 ||
      std::any_of(priority_routing_graphs.begin(), priority_routing_graphs.end(), [](const auto* participant_graph) {
        return !participant_graph || !participant_graph->traffic_rules || !participant_graph->graph;
      })) {
    return true;
  }

  // get valid intersection area that overlaps with the route after the yielding lanelet
  const auto intersection_areas = right_of_way.getParameters<lanelet::ConstArea>("intersection_area");
  if (intersection_areas.size() != 1) {
    return true;
  }
  const auto& intersection_area = intersection_areas.front();
  if (!intersection_area.hasAttribute("subtype") || intersection_area.attribute("subtype").value() != "intersection") {
    return true;
  }
  auto intersection_polygon = intersection_area.basicPolygonWithHoles2d();
  boost::geometry::correct(intersection_polygon);
  if (!boost::geometry::is_valid(intersection_polygon) ||
      !overlapsIntersection(path[yield_lanelet_idx + 1], intersection_polygon)) {
    return true;
  }

  // collect route lanelets through intersection, including approach and first exit to detect merges at its boundary
  constexpr size_t max_intersection_lanelets = 256;
  std::vector<lanelet::ConstLanelet> route_through_intersection{path[yield_lanelet_idx]};
  size_t route_idx = yield_lanelet_idx + 1;
  while (route_idx < path.size() && overlapsIntersection(path[route_idx], intersection_polygon)) {
    route_through_intersection.push_back(path[route_idx]);
    if (route_through_intersection.size() > max_intersection_lanelets + 1) {
      return true;
    }
    ++route_idx;
  }
  if (route_idx == path.size()) {
    return true;
  }
  route_through_intersection.push_back(path[route_idx]);
  const auto& yield_approach = path[yield_lanelet_idx];
  const auto& route_exit = path[route_idx];

  // get priority lanelets
  const auto priority_lanelets = right_of_way.rightOfWayLanelets();
  if (priority_lanelets.empty()) {
    return true;
  }

  // check whether a priority lanelet shares a lanelet or 2D centerline point with the route through the intersection
  constexpr size_t max_conflict_checks = 8192;
  size_t conflict_checks = 0;
  const auto conflicts_with_route_or_reaches_limit = [&](const lanelet::ConstLanelet& priority_lanelet) {
    const auto priority_centerline = lanelet::traits::toHybrid(priority_lanelet.centerline2d());
    return std::any_of(route_through_intersection.begin(), route_through_intersection.end(), [&](const auto& route_lanelet) {
      return ++conflict_checks > max_conflict_checks || priority_lanelet.id() == route_lanelet.id() ||
             lanelet::geometry::intersects(priority_centerline, lanelet::traits::toHybrid(route_lanelet.centerline2d()));
    });
  };
  const auto reached_conflict_check_limit = [&]() { return conflict_checks > max_conflict_checks; };

  // reciprocal right of way: a priority movement that turns left across the yielding approach yields to the route
  const auto turns_left_across_yield_approach = [&](const lanelet::ConstLanelet& approach, const lanelet::ConstLanelet& exit) {
    return crossesOncoming(approach, exit, yield_approach, intersection_polygon.outer) == CrossesOncoming::Left;
  };

  // check whether all exits reachable from a lanelet inside the intersection turn left across the yielding approach
  const auto only_turns_left_across_yield_approach = [&](const lanelet::ConstLanelet& approach,
                                                         const lanelet::ConstLanelet& start,
                                                         const lanelet::routing::RoutingGraph& graph) {
    std::deque<lanelet::ConstLanelet> pending{start};
    std::set<std::pair<lanelet::Id, bool>> visited;
    bool found_exit = false;
    while (!pending.empty()) {
      const auto current = pending.front();
      pending.pop_front();
      if (!visited.insert({current.id(), current.inverted()}).second) {
        continue;
      }
      const auto successors = graph.following(current, false);
      if (successors.empty() || visited.size() > max_intersection_lanelets) {
        return false;
      }
      for (const auto& successor : successors) {
        if (overlapsIntersection(successor, intersection_polygon)) {
          pending.push_back(successor);
        } else if (turns_left_across_yield_approach(approach, successor)) {
          found_exit = true;
        } else {
          return false;
        }
      }
    }
    return found_exit;
  };

  // loop over priority lanelets, participants, and legal directions
  for (const auto& priority_lanelet : priority_lanelets) {
    bool traversed_priority = false;
    const bool priority_yields_to_route = yieldsToApproach(priority_lanelet, yield_approach, intersection_area.id());
    for (const auto* participant_graph : priority_routing_graphs) {
      for (const auto& approach : {priority_lanelet, priority_lanelet.invert()}) {
        if (!participant_graph->traffic_rules->canPass(approach)) {
          continue;
        }

        // skip directions leading away from the intersection
        const bool approach_in_intersection = overlapsIntersection(approach, intersection_polygon);
        const auto approach_successors = participant_graph->graph->following(approach, false);
        if (!approach_in_intersection &&
            std::none_of(approach_successors.begin(), approach_successors.end(),
                         [&](const auto& successor) { return overlapsIntersection(successor, intersection_polygon); })) {
          continue;
        }
        traversed_priority = true;

        // ignore left turns of this approach only if it yields to the route and the route does not turn left across it
        const bool ignore_left_turns =
            priority_yields_to_route &&
            crossesOncoming(yield_approach, route_exit, approach, intersection_polygon.outer) == CrossesOncoming::NotLeft;

        // traverse all lanelets reachable inside the intersection and check them for conflicts
        std::deque<lanelet::ConstLanelet> pending{approach};
        std::set<std::pair<lanelet::Id, bool>> visited;
        bool exited_intersection = false;
        while (!pending.empty()) {
          const auto current = pending.front();
          pending.pop_front();
          if (!visited.insert({current.id(), current.inverted()}).second) {
            continue;
          }
          if (visited.size() > max_intersection_lanelets) {
            return true;
          }
          if (conflicts_with_route_or_reaches_limit(current) &&
              (reached_conflict_check_limit() || !ignore_left_turns ||
               !only_turns_left_across_yield_approach(approach, current, *participant_graph->graph))) {
            return true;
          }

          // keep yield for dead ends inside the intersection
          const auto successors = participant_graph->graph->following(current, false);
          if (successors.empty()) {
            if (boost::geometry::covered_by(current.centerline2d().back().basicPoint(), intersection_polygon)) {
              return true;
            }
            exited_intersection = true;
            continue;
          }

          // continue with successors inside the intersection and check first exits
          for (const auto& successor : successors) {
            if (overlapsIntersection(successor, intersection_polygon)) {
              pending.push_back(successor);
            } else {
              // keep yield if an approach branch bypasses the intersection
              if (current == approach && !approach_in_intersection) {
                return true;
              }
              exited_intersection = true;
              if (conflicts_with_route_or_reaches_limit(successor) && (reached_conflict_check_limit() || !ignore_left_turns ||
                                                                       !turns_left_across_yield_approach(approach, successor))) {
                return true;
              }
            }
          }
        }

        // keep yield if the intersection is never exited
        if (!exited_intersection) {
          return true;
        }
      }
    }

    // keep yield if no participant enters the intersection from the priority lanelet
    if (!traversed_priority) {
      return true;
    }
  }
  return false;
}

std::vector<std::vector<RegulatoryElementCandidate>> regulatoryElementsAlongRoute(
    const lanelet::routing::LaneletPath& path,
    const std::vector<Eigen::Vector2d>& reference_line,
    const std::vector<size_t>& lanelet_idx_by_point,
    const std::vector<const ParticipantRoutingGraph*>& priority_routing_graphs) {
  // init result
  std::vector<std::vector<RegulatoryElementCandidate>> result(reference_line.size());
  if (reference_line.size() < 2 || reference_line.size() != lanelet_idx_by_point.size()) {
    return result;
  }

  // loop over lanelets of path
  for (size_t lanelet_idx = 0; lanelet_idx < path.size(); ++lanelet_idx) {
    // find first route segment of lanelet, including the segment entering it
    const auto first_point = std::lower_bound(lanelet_idx_by_point.begin(), lanelet_idx_by_point.end(), lanelet_idx);
    if (first_point == lanelet_idx_by_point.end()) {
      break;
    }
    const size_t first_point_idx = std::distance(lanelet_idx_by_point.begin(), first_point);
    const size_t first_segment = first_point_idx > 0 ? first_point_idx - 1 : 0;

    // loop over regulatory elements of lanelet
    const auto& lanelet = path[lanelet_idx];
    for (const auto& regulatory_element : lanelet.regulatoryElements()) {
      auto candidate = regulatoryElementCandidate(lanelet, regulatory_element);
      if (!candidate) {
        continue;
      }

      // omit yield if no priority traffic conflicts with route
      if (candidate->message.type == route_planning_msgs::msg::RegulatoryElement::TYPE_YIELD) {
        const auto right_of_way = std::dynamic_pointer_cast<const lanelet::RightOfWay>(regulatory_element);
        if (right_of_way && !keepYieldForRoute(path, lanelet_idx, *right_of_way, priority_routing_graphs)) {
          continue;
        }
      }

      // assign regulatory element to route element before first intersected route segment, also beyond lanelet end
      const auto& line = candidate->message.reference_line;
      const std::vector<Eigen::Vector2d> effect_line = {toEigen2d(line[0]), toEigen2d(line[1])};
      for (size_t c = first_segment; c + 1 < reference_line.size(); ++c) {
        const std::vector<Eigen::Vector2d> route_segment = {reference_line[c], reference_line[c + 1]};
        const auto intersection = intersectionOfLines(effect_line, route_segment);
        if (!intersection || !intersection->intersects_line1 || !intersection->intersects_line2) {
          continue;
        }
        // check if regulatory element has already been assigned (by another lanelet)
        auto& assigned = result[c];
        const bool already_assigned = !candidate->lanelet_specific_reference_line &&
                                      std::any_of(assigned.begin(), assigned.end(), [&](const auto& existing) {
                                        return existing.id == candidate->id && !existing.lanelet_specific_reference_line;
                                      });
        if (!already_assigned) {
          assigned.push_back(*candidate);
        }
        break;
      }
    }
  }
  return result;
}

ExtractRegulatoryElementsResult extractRegulatoryElements(const lanelet::ConstLanelet& lanelet,
                                                          const std::vector<lanelet::ConstLanelet>& adjacent_left_lanelets,
                                                          const std::vector<lanelet::ConstLanelet>& adjacent_right_lanelets,
                                                          const PointSequence& point_sequence,
                                                          bool include_main_lanelet) {
  // init result
  ExtractRegulatoryElementsResult result;
  result.adjacent_left_regulatory_element_idcs.resize(adjacent_left_lanelets.size());
  result.adjacent_right_regulatory_element_idcs.resize(adjacent_right_lanelets.size());

  // gather lanelets in single vector (left adjacent, current, right adjacent)
  std::vector<lanelet::ConstLanelet> lanelets = adjacent_left_lanelets;
  lanelets.push_back(lanelet);
  lanelets.insert(lanelets.end(), adjacent_right_lanelets.begin(), adjacent_right_lanelets.end());

  // loop over lanelets
  std::unordered_map<lanelet::Id, size_t> regulatory_element_msg_idx_by_id;
  for (size_t l = 0; l < lanelets.size(); ++l) {
    if (!include_main_lanelet && l == adjacent_left_lanelets.size()) {
      continue;
    }
    const auto& current_lanelet = lanelets[l];

    // project point sequence onto centerline of adjacent lanelets
    PointSequence lanelet_point_sequence = point_sequence;
    if (current_lanelet.id() != lanelet.id()) {
      const auto centerline = toEigen(current_lanelet.centerline2d().basicLineString());
      lanelet_point_sequence = {projectPointToLineString(point_sequence.prev, centerline),
                                projectPointToLineString(point_sequence.current, centerline),
                                projectPointToLineString(point_sequence.next, centerline)};
    }

    // loop over regulatory elements of lanelet
    for (const auto& regulatory_element : current_lanelet.regulatoryElements()) {
      auto candidate = regulatoryElementCandidate(current_lanelet, regulatory_element);
      if (!candidate) {
        continue;
      }

      // only consider regulatory element if reference line intersects with forward segment of point sequence
      const auto& line = candidate->message.reference_line;
      const std::vector<Eigen::Vector2d> effect_line = {toEigen2d(line[0]), toEigen2d(line[1])};
      const std::vector<Eigen::Vector2d> route_segment = {lanelet_point_sequence.current, lanelet_point_sequence.next};
      const auto intersection = intersectionOfLines(effect_line, route_segment);
      if (!intersection || !intersection->intersects_line1 || !intersection->intersects_line2) {
        continue;
      }
      // assign intersection at shared endpoint to preceding segment if it also intersects there
      if (intersection->intersection.isApprox(lanelet_point_sequence.current)) {
        const auto previous = intersectionOfLines(effect_line, {lanelet_point_sequence.prev, lanelet_point_sequence.current});
        if (previous && previous->intersects_line1 && previous->intersects_line2) {
          continue;
        }
      }

      // check if regulatory element has already been extracted (by another lanelet)
      size_t regulatory_element_msg_idx = 0;
      if (!candidate->lanelet_specific_reference_line && regulatory_element_msg_idx_by_id.count(candidate->id) > 0) {
        regulatory_element_msg_idx = regulatory_element_msg_idx_by_id[candidate->id];
      } else {
        // add regulatory element to result
        regulatory_element_msg_idx = result.regulatory_element_msgs.size();
        regulatory_element_msg_idx_by_id[candidate->id] = regulatory_element_msg_idx;
        result.regulatory_element_msgs.push_back(candidate->message);
        result.regulatory_element_ids.push_back(candidate->id);
      }

      // assign regulatory element to respective lanelet in result
      if (l < adjacent_left_lanelets.size()) {
        result.adjacent_left_regulatory_element_idcs[l].push_back(regulatory_element_msg_idx);
      } else if (l == adjacent_left_lanelets.size()) {
        result.regulatory_element_idcs.push_back(regulatory_element_msg_idx);
      } else {
        const size_t l_right = l - adjacent_left_lanelets.size() - 1;
        result.adjacent_right_regulatory_element_idcs[l_right].push_back(regulatory_element_msg_idx);
      }
    }
  }

  return result;
}

std::optional<std::array<geometry_msgs::msg::Point, 2>> regulatoryElementReferenceLine(
    const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element) {
  const std::vector<lanelet::ConstLineString3d> reference_lines =
      regulatory_element->getParameters<lanelet::ConstLineString3d>(lanelet::RoleName::RefLine);
  if (reference_lines.empty()) {
    return std::nullopt;
  }
  const std::vector<Eigen::Vector3d> reference_line = reference_lines.front().basicLineString();
  if (reference_line.size() < 2) {
    return std::nullopt;
  }
  std::array<geometry_msgs::msg::Point, 2> reference_line_ros = {toRos(reference_line.front()), toRos(reference_line.back())};
  return reference_line_ros;
}

std::optional<std::array<geometry_msgs::msg::Point, 2>> regulatoryElementCancelLine(
    const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element) {
  const std::vector<lanelet::ConstLineString3d> cancel_lines =
      regulatory_element->getParameters<lanelet::ConstLineString3d>(lanelet::RoleName::CancelLine);
  if (cancel_lines.empty()) {
    return std::nullopt;
  }
  const std::vector<Eigen::Vector3d> cancel_line = cancel_lines.front().basicLineString();
  if (cancel_line.size() < 2) {
    return std::nullopt;
  }
  std::array<geometry_msgs::msg::Point, 2> cancel_line_ros = {toRos(cancel_line.front()), toRos(cancel_line.back())};
  return cancel_line_ros;
}

std::vector<geometry_msgs::msg::Point> regulatoryElementPositions(
    const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element) {
  std::vector<geometry_msgs::msg::Point> positions;
  const std::vector<lanelet::ConstLineString3d> sign_lines =
      regulatory_element->getParameters<lanelet::ConstLineString3d>(lanelet::RoleName::Refers);
  for (const auto& const_sign_line : sign_lines) {
    const std::vector<Eigen::Vector3d> sign_line = const_sign_line.basicLineString();
    if (!sign_line.empty()) {
      positions.push_back(toRos(sign_line.front()));
    }
  }
  return positions;
}

std::pair<uint8_t, uint8_t> regulatoryElementType(const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element) {
  uint8_t type = route_planning_msgs::msg::RegulatoryElement::TYPE_UNKNOWN;
  uint8_t meta_value = 0;

  // https://github.com/fzi-forschungszentrum-informatik/Lanelet2/blob/master/lanelet2_core/doc/RegulatoryElementTagging.md
  if (regulatory_element->hasAttribute("subtype")) {
    std::string subtype = regulatory_element->attribute("subtype").value();
    if (subtype == "traffic_light") {
      type = route_planning_msgs::msg::RegulatoryElement::TYPE_TRAFFIC_LIGHT;
    } else if (subtype == "speed_limit") {
      type = route_planning_msgs::msg::RegulatoryElement::TYPE_SPEED_LIMIT;
      meta_value = regulatoryElementSpeedLimit(regulatory_element);
    } else if (subtype == "right_of_way") {
      type = route_planning_msgs::msg::RegulatoryElement::TYPE_YIELD;
      const auto traffic_signs = regulatory_element->getParameters<lanelet::ConstLineString3d>(lanelet::RoleName::Refers);
      const bool has_stop_sign = std::any_of(traffic_signs.begin(), traffic_signs.end(), [](const auto& traffic_sign) {
        return traffic_sign.hasAttribute("subtype") && traffic_sign.attribute("subtype").value() == "de206";
      });
      if (has_stop_sign) {
        type = route_planning_msgs::msg::RegulatoryElement::TYPE_STOP;
      }
    } else if (subtype == "all_way_stop") {
      type = route_planning_msgs::msg::RegulatoryElement::TYPE_STOP;
    }
  }
  return {type, meta_value};
}

uint8_t regulatoryElementSpeedLimit(const std::shared_ptr<const lanelet::RegulatoryElement>& regulatory_element) {
  uint8_t speed_limit = route_planning_msgs::msg::RegulatoryElement::META_VALUE_SPEED_UNKNOWN;

  // https://github.com/fzi-forschungszentrum-informatik/Lanelet2/blob/master/lanelet2_core/doc/RegulatoryElementTagging.md#speed-limit
  if (regulatory_element->hasAttribute("subtype")) {
    std::string subtype = regulatory_element->attribute("subtype").value();
    if (subtype == "speed_limit") {
      if (regulatory_element->hasAttribute("sign_type")) {
        std::string sign_type = regulatory_element->attribute("sign_type").value();
        std::smatch match;
        std::regex regex("(\\d+)\\s*(km/h|mph|mps)");
        if (std::regex_search(sign_type, match, regex)) {
          int speed = std::stoi(match.str(1));
          if (match.str(2) == "mph") {
            speed = static_cast<int>(speed * 1.60934);  // mph to km/h
          } else if (match.str(2) == "mps") {
            speed = static_cast<int>(speed * 3.6);  // mps to km/h
          }
          speed_limit = static_cast<uint8_t>(speed);
        } else {
          std::regex regex("(\\d+)");  // assume km/h if no unit is specified
          if (std::regex_search(sign_type, match, regex)) {
            speed_limit = static_cast<uint8_t>(std::stoi(match.str(1)));
          }
        }
      }
    }
  }

  uint8_t unlimited = route_planning_msgs::msg::RegulatoryElement::META_VALUE_SPEED_UNLIMITED;
  speed_limit = std::clamp(speed_limit, static_cast<uint8_t>(0), unlimited);

  return speed_limit;
}

uint8_t laneBoundaryType(const lanelet::ConstLineString2d& line) {
  uint8_t lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_UNKNOWN;

  // get type attribute
  lanelet::Attribute type;
  if (line.hasAttribute("type")) {
    type = line.attribute("type");
  } else {
    lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_UNKNOWN;
    return lane_boundary_type;
  }

  // map lanelet type to lane boundary type
  if (type == "road_boarder" || type == "barrier") {
    lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_CROSSING_RESTRICTED;
  } else if (type == "line_thin" || type == "line_thick") {
    lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_UNKNOWN;
    if (line.hasAttribute("subtype")) {
      lanelet::Attribute subtype = line.attribute("subtype");
      if (subtype == "solid" || subtype == "solid_solid") {
        lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_CROSSING_RESTRICTED;
      } else if (subtype == "dashed") {
        lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_CROSSING_ALLOWED;
      } else if (subtype == "dashed_solid") {
        lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_CROSSING_ALLOWED_FROM_LEFT;
      } else if (subtype == "solid_dashed") {
        lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_CROSSING_ALLOWED_FROM_RIGHT;
      }
    }
  } else if (type == "virtual") {
    lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_UNKNOWN;
  } else {
    lane_boundary_type = route_planning_msgs::msg::LaneBoundary::TYPE_UNKNOWN;
  }

  return lane_boundary_type;
}

uint8_t speedLimit(const lanelet::ConstLanelet& lanelet, const bool consider_regulatory_elements) {
  lanelet::traffic_rules::TrafficRulesPtr traffic_rules = getTrafficRules();
  lanelet::traffic_rules::SpeedLimitInformation speed_limit_info;
  if (consider_regulatory_elements) {
    speed_limit_info = traffic_rules->speedLimit(lanelet);
  } else {
    uint8_t unlimited = route_planning_msgs::msg::RegulatoryElement::META_VALUE_SPEED_UNLIMITED;
    if (!lanelet.hasAttribute(lanelet::AttributeName::SpeedLimit)) {
      return unlimited;
    }
    auto speed_limit = lanelet.attribute(lanelet::AttributeName::SpeedLimit).asVelocity();
    if (!speed_limit) {
      return unlimited;
    }
    bool is_mandatory = true;
    const std::string speed_limit_mandatory_attribute =
        lanelet::AttributeNamesString::SpeedLimitMandatory;  // NOLINT(cppcoreguidelines-pro-bounds-array-to-pointer-decay)
    if (lanelet.hasAttribute(speed_limit_mandatory_attribute)) {
      is_mandatory = lanelet.attribute(speed_limit_mandatory_attribute).value() != std::string("no");
    }
    speed_limit_info = lanelet::traffic_rules::SpeedLimitInformation{*speed_limit, is_mandatory};
  }
  uint8_t unlimited = route_planning_msgs::msg::RegulatoryElement::META_VALUE_SPEED_UNLIMITED;
  if (speed_limit_info.isMandatory) {
    int speed_limit = static_cast<int>(std::round(lanelet::units::KmHQuantity(speed_limit_info.speedLimit).value()));
    speed_limit = std::clamp(speed_limit, 0, static_cast<int>(unlimited));
    return static_cast<uint8_t>(speed_limit);
  }
  return unlimited;
}

uint8_t speedLimit(const lanelet::ConstLanelet& lanelet, const Eigen::Vector2d& point) {
  uint8_t speed_limit = route_planning_msgs::msg::RegulatoryElement::META_VALUE_SPEED_UNLIMITED;
  std::vector<Eigen::Vector2d> centerline = toEigen(lanelet.centerline2d().basicLineString());
  double best_reference_arc_length = 0.0;
  bool found_valid_regulatory_element_speed_limit = false;
  bool found_future_reference_line = false;
  bool found_past_cancel_line = false;

  // loop over regulatory elements of lanelet
  const auto regulatory_elements = lanelet.regulatoryElements();
  for (const auto& regulatory_element : regulatory_elements) {
    // extract type and meta value, skip non-speed-limit regulatory elements
    uint8_t regulatory_element_type = route_planning_msgs::msg::RegulatoryElement::TYPE_UNKNOWN;
    uint8_t regulatory_element_meta_value = route_planning_msgs::msg::RegulatoryElement::META_VALUE_UNKNOWN;
    std::tie(regulatory_element_type, regulatory_element_meta_value) = regulatoryElementType(regulatory_element);
    if (regulatory_element_type != route_planning_msgs::msg::RegulatoryElement::TYPE_SPEED_LIMIT) {
      continue;
    }

    // extract reference line
    if (auto reference_line = regulatoryElementReferenceLine(regulatory_element)) {
      std::vector<Eigen::Vector2d> reference_line_2d = {toEigen2d(reference_line->at(0)), toEigen2d(reference_line->at(1))};

      // check if reference line intersects lanelet centerline
      bool reference_line_intersects_centerline = false;
      double reference_arc_length = 0.0;
      for (size_t i = 0; i < centerline.size() - 1; ++i) {
        std::vector<Eigen::Vector2d> centerline_segment = {centerline[i], centerline[i + 1]};
        if (auto result = intersectionOfLines(reference_line_2d, centerline_segment)) {
          if (result->intersects_line1 && result->intersects_line2) {
            reference_arc_length =
                lanelet::geometry::toArcCoordinates(lanelet.centerline2d(), toLanelet(result->intersection)).length;
            reference_line_intersects_centerline = true;
            break;
          }
        }
      }

      // check if cancel line intersects lanelet centerline
      bool cancel_line_intersects_centerline = false;
      double cancel_arc_length = 0.0;
      if (auto cancel_line = regulatoryElementCancelLine(regulatory_element)) {
        std::vector<Eigen::Vector2d> cancel_line_2d = {toEigen2d(cancel_line->at(0)), toEigen2d(cancel_line->at(1))};
        for (size_t i = 0; i < centerline.size() - 1; ++i) {
          std::vector<Eigen::Vector2d> centerline_segment = {centerline[i], centerline[i + 1]};
          if (auto result = intersectionOfLines(cancel_line_2d, centerline_segment)) {
            if (result->intersects_line1 && result->intersects_line2) {
              cancel_arc_length =
                  lanelet::geometry::toArcCoordinates(lanelet.centerline2d(), toLanelet(result->intersection)).length;
              cancel_line_intersects_centerline = true;
              break;
            }
          }
        }
      }

      // if given point is behind reference line and before cancel line, use speed limit of regulatory element
      double point_arc_length = lanelet::geometry::toArcCoordinates(lanelet.centerline2d(), toLanelet(point)).length;
      bool point_is_behind_reference_line = (!reference_line_intersects_centerline || (point_arc_length >= reference_arc_length));
      bool point_is_before_cancel_line = (!cancel_line_intersects_centerline || (point_arc_length < cancel_arc_length));
      if (!point_is_behind_reference_line) {
        found_future_reference_line = true;
      }
      if (!point_is_before_cancel_line) {
        found_past_cancel_line = true;
      }
      if (point_is_behind_reference_line && point_is_before_cancel_line) {
        if (!found_valid_regulatory_element_speed_limit || reference_arc_length > best_reference_arc_length) {
          // only update speed limit if regulatory element is ahead of previously found regulatory element
          // (in case of multiple speed limit regulatory elements on lanelet)
          speed_limit = regulatory_element_meta_value;
          best_reference_arc_length = reference_arc_length;
          found_valid_regulatory_element_speed_limit = true;
        }
      }

    } else {
      continue;
    }
  }

  // if no valid regulatory element speed limit is found, fall back to lanelet speed limit;
  // that function will still yield regulatory-element-based speed limits, if related to the lanelet
  // even though there are no intersecting reference lines
  if (!found_valid_regulatory_element_speed_limit) {
    if (found_future_reference_line || found_past_cancel_line) {
      speed_limit = speedLimit(lanelet, false);
    } else {
      speed_limit = speedLimit(lanelet, true);
    }
  }

  speed_limit =
      std::clamp(speed_limit, static_cast<uint8_t>(0), route_planning_msgs::msg::RegulatoryElement::META_VALUE_SPEED_UNLIMITED);

  return speed_limit;
}

std::tuple<uint8_t, int> suggestedTurnSignal(const lanelet::ConstLanelet& lanelet, const rclcpp::Logger& logger) {
  uint8_t suggested_turn_signal = route_planning_msgs::msg::LaneElement::SUGGESTED_TURN_SIGNAL_NONE;
  int suggested_turn_signal_distance_ahead = -1;

  // parse suggested turn signal attribute
  if (lanelet.hasAttribute("suggested_turn_signal")) {
    std::string suggested_turn_signal_str = lanelet.attribute("suggested_turn_signal").value();
    if (suggested_turn_signal_str == "left") {
      suggested_turn_signal = route_planning_msgs::msg::LaneElement::SUGGESTED_TURN_SIGNAL_LEFT;
    } else if (suggested_turn_signal_str == "right") {
      suggested_turn_signal = route_planning_msgs::msg::LaneElement::SUGGESTED_TURN_SIGNAL_RIGHT;
    } else if (suggested_turn_signal_str == "hazard") {
      suggested_turn_signal = route_planning_msgs::msg::LaneElement::SUGGESTED_TURN_SIGNAL_HAZARD;
    } else {
      suggested_turn_signal = route_planning_msgs::msg::LaneElement::SUGGESTED_TURN_SIGNAL_NONE;
      RCLCPP_ERROR(logger, "Could not parse 'suggested_turn_signal' attribute value of lanelet '%ld': '%s'", lanelet.id(),
                   suggested_turn_signal_str.c_str());
      return std::make_tuple(suggested_turn_signal, suggested_turn_signal_distance_ahead);
    }

    // parse suggested turn signal distance ahead attribute
    if (lanelet.hasAttribute("suggested_turn_signal_distance_ahead")) {
      std::string suggested_turn_signal_distance_ahead_str = lanelet.attribute("suggested_turn_signal_distance_ahead").value();
      try {
        suggested_turn_signal_distance_ahead = std::stoi(suggested_turn_signal_distance_ahead_str);
      } catch (const std::exception&) {
        RCLCPP_ERROR(logger, "Could not parse 'suggested_turn_signal_distance_ahead' attribute value of lanelet '%ld': '%s'",
                     lanelet.id(), suggested_turn_signal_distance_ahead_str.c_str());
        return std::make_tuple(suggested_turn_signal, suggested_turn_signal_distance_ahead);
      }
      if (suggested_turn_signal_distance_ahead < 0) {
        RCLCPP_ERROR(logger,
                     "'suggested_turn_signal_distance_ahead' attribute value of lanelet '%ld' is negative, clamping to 0: %d",
                     lanelet.id(), suggested_turn_signal_distance_ahead);
        suggested_turn_signal_distance_ahead = 0;
      }
    } else {
      RCLCPP_ERROR(logger,
                   "Lanelet '%ld' has 'suggested_turn_signal' attribute but no 'suggested_turn_signal_distance_ahead', ignoring "
                   "suggested turn signal",
                   lanelet.id());
    }
  }
  return std::make_tuple(suggested_turn_signal, suggested_turn_signal_distance_ahead);
}

lanelet::traffic_rules::TrafficRulesPtr getTrafficRules(const std::string& participant) {
  auto location = lanelet::Locations::Germany;  // NOLINT(cppcoreguidelines-pro-bounds-array-to-pointer-decay)
  return lanelet::traffic_rules::TrafficRulesFactory::create(location, participant);
}

std::optional<lanelet::ConstLanelet> laneletAtPoint(const Eigen::Vector2d& point,
                                                    const lanelet::LaneletMapConstPtr& map,
                                                    const std::optional<lanelet::traffic_rules::TrafficRulesPtr> traffic_rules) {
  // parameters for lanelet matching
  const unsigned int number_of_nearest_lanelets = 5;
  const double max_lanelet_matching_distance = 5.0;

  // find nearest lanelets
  std::vector<std::pair<double, lanelet::ConstLanelet>> nearest_lanelets =
      lanelet::geometry::findNearest(map->laneletLayer, point, number_of_nearest_lanelets);

  // find best matching lanelet
  if (traffic_rules) {
    sortLaneletsByMatchingCost(point, nearest_lanelets, traffic_rules);
    for (const auto& nearest_lanelet : nearest_lanelets) {
      if (nearest_lanelet.first <= max_lanelet_matching_distance && traffic_rules.value()->canPass(nearest_lanelet.second)) {
        return nearest_lanelet.second;
      }
    }
  } else if (!nearest_lanelets.empty()) {
    sortLaneletsByMatchingCost(point, nearest_lanelets);
    if (nearest_lanelets[0].first <= max_lanelet_matching_distance) {
      return nearest_lanelets[0].second;
    }
  }

  return std::nullopt;
}

lanelet::ConstLanelet followLaneletsAlongRoutingGraph(const lanelet::routing::RoutingGraphUPtr& routing_graph,
                                                      const lanelet::ConstLanelet& lanelet,
                                                      const Eigen::Vector2d& position,
                                                      const double distance) {
  lanelet::ConstLanelet followed_lanelet = lanelet;
  double remaining_length = 0.0;
  if (distance > 0) {
    remaining_length = static_cast<double>(lanelet::geometry::length(lanelet.centerline2d())) -
                       lanelet::geometry::toArcCoordinates(lanelet.centerline2d(), position).length;
  } else {
    remaining_length = lanelet::geometry::toArcCoordinates(lanelet.centerline2d(), position).length;
  }
  double remaining_distance = std::abs(distance);

  while (remaining_distance > remaining_length) {
    lanelet::ConstLanelets next_lanelets;
    if (distance > 0) {
      next_lanelets = routing_graph->following(followed_lanelet, false);
    } else {
      next_lanelets = routing_graph->previous(followed_lanelet);
    }
    if (next_lanelets.empty()) {
      break;
    }
    followed_lanelet = next_lanelets.front();
    remaining_distance -= remaining_length;
    remaining_length = static_cast<double>(lanelet::geometry::length(followed_lanelet.centerline2d()));
  }

  return followed_lanelet;
}

ResampleCenterlinesAlongPathResult resampleCenterlinesAlongPath(const lanelet::routing::LaneletPath& path,
                                                                const double delta_s,
                                                                bool monotonically) {
  // init variables
  ResampleCenterlinesAlongPathResult result;
  double resampling_offset = 0.0;
  Eigen::Vector2d prev_sampled_point = Eigen::Vector2d(0.0, 0.0);
  Eigen::Vector2d prev_sampled_point_orientation = Eigen::Vector2d(0.0, 0.0);

  // loop over lanelets in path
  for (size_t l = 0; l < path.size(); ++l) {
    // get centerline
    const lanelet::ConstLanelet& lanelet = path[l];
    lanelet::BasicLineString3d centerline = lanelet.centerline().basicLineString();

    // skip point if behind previous sampled point, e.g., if on adjacent lanelet in shortest path due to lane change
    if (monotonically && !result.centerline.empty()) {
      for (auto cit = centerline.begin(); cit != centerline.end();) {
        auto& centerline_point = *cit;
        if ((to2d(centerline_point) - prev_sampled_point).dot(prev_sampled_point_orientation) < 0) {  // angle > 90deg
          cit = centerline.erase(cit);
        } else {
          break;
        }
      }
    }

    // resample lanelet centerline
    std::vector<Eigen::Vector3d> resampled_centerline = resampleLineString(toEigen(centerline), delta_s, resampling_offset);
    result.centerline.insert(result.centerline.end(), resampled_centerline.begin(), resampled_centerline.end());
    result.lanelet_idx_by_point.insert(result.lanelet_idx_by_point.end(), resampled_centerline.size(), l);

    // update information for monotonicity check
    if (monotonically && !resampled_centerline.empty()) {
      if (resampled_centerline.size() > 1) {
        prev_sampled_point = to2d(resampled_centerline[resampled_centerline.size() - 2]);
      }
      const Eigen::Vector2d current_sampled_point = to2d(resampled_centerline.back());
      prev_sampled_point_orientation =
          tangentOfPointAlongLineString(current_sampled_point, prev_sampled_point, current_sampled_point);
      prev_sampled_point = current_sampled_point;
    }
  }

  return result;
}

double distanceTraveled(const route_planning_msgs::msg::Route& route) {
  if (route.current_route_element_idx >= route.route_elements.size() ||
      route.starting_route_element_idx >= route.route_elements.size()) {
    return 0.0;
  }
  double to_current = route.route_elements[route.current_route_element_idx].s;
  double ahead_of_starting_point = route.route_elements[route.starting_route_element_idx].s;
  return std::max(0.0, to_current - ahead_of_starting_point);
}

double distanceRemaining(const route_planning_msgs::msg::Route& route) {
  if (route.current_route_element_idx >= route.route_elements.size() ||
      route.destination_route_element_idx >= route.route_elements.size()) {
    return 0.0;
  }
  double to_current = route.route_elements[route.current_route_element_idx].s;
  double to_destination = route.route_elements[route.destination_route_element_idx].s;
  double remaining = to_destination - to_current;
  return remaining;
}

double estimateRemainingTime(const route_planning_msgs::msg::Route& route, const double reference_speed) {
  double remaining_time = 0.0;
  for (size_t r = route.current_route_element_idx; r < route.route_elements.size() - 1; ++r) {
    const auto& route_element = route.route_elements[r];
    const auto& next_route_element = route.route_elements[r + 1];
    double speed_limit = route_planning_msgs::route_access::getSuggestedLaneElement(route_element).speed_limit;
    if (speed_limit == 0) {
      speed_limit = reference_speed;
    }
    if (speed_limit > 0) {
      remaining_time += (next_route_element.s - route_element.s) / speed_limit;
    }
  }
  return remaining_time;
}

void postprocessRouteMessage(
    route_planning_msgs::msg::Route& route_msg,
    std::vector<std::vector<int>>& suggested_turn_signal_distance_ahead_by_route_element_by_lane_element) {
  // loop over route elements to set orientations and following lane indices
  std::vector<route_planning_msgs::msg::RouteElement>& route_elements = route_msg.route_elements;
  for (size_t r = 0; r < route_elements.size(); ++r) {
    // get current, previous and next route element
    auto& route_element = route_elements[r];
    auto& prev_route_element = (r > 0) ? route_elements[r - 1] : route_element;
    const auto& next_route_element = (r < route_elements.size() - 1) ? route_elements[r + 1] : route_element;

    // fix following lane index at the last non-enriched route element before route elements are enriched
    if (r > 0) {
      if (!prev_route_element.is_enriched) {
        prev_route_element.lane_elements[0].has_following_lane_idx = true;
        prev_route_element.lane_elements[0].following_lane_idx = route_element.suggested_lane_idx;
      }
    }

    // loop over lane elements of current route element
    for (size_t l = 0; l < route_element.lane_elements.size(); ++l) {
      // get current, previous and next lane element
      auto& lane_element = route_element.lane_elements[l];
      const auto prev_lane_element_opt = route_planning_msgs::route_access::getPrecedingLaneElement(l, prev_route_element);
      const auto next_lane_element_opt =
          route_planning_msgs::route_access::getFollowingLaneElement(lane_element, next_route_element);

      // find current, previous and next points to compute orientation
      const auto point = toEigen2d(lane_element.reference_pose.position);
      const bool changes_lane_from_prev_point = prev_route_element.will_change_suggested_lane;
      const bool changes_lane_to_next_point = next_route_element.will_change_suggested_lane;
      const auto prev_point_for_orientation = (changes_lane_from_prev_point || !prev_lane_element_opt)
                                                  ? point
                                                  : toEigen2d(prev_lane_element_opt->reference_pose.position);
      const auto next_point_for_orientation = (changes_lane_to_next_point || !next_lane_element_opt)
                                                  ? point
                                                  : toEigen2d(next_lane_element_opt->reference_pose.position);

      // compute orientation of current point
      const auto orientation = tangentOfPointAlongLineString(point, prev_point_for_orientation, next_point_for_orientation);
      lane_element.reference_pose.orientation = toRosQuaternion(orientation);
    }
  }

  // loop over route elements in reverse to propagate suggested turn signals backwards
  for (int r = static_cast<int>(route_elements.size()) - 1; r >= 0; --r) {
    auto& route_element = route_elements[r];
    if (!route_element.is_enriched) continue;  // only handle turn signal information for enriched route elements

    // loop over lane elements of current route element
    for (size_t l = 0; l < route_element.lane_elements.size(); ++l) {
      auto& lane_element = route_element.lane_elements[l];

      if (suggested_turn_signal_distance_ahead_by_route_element_by_lane_element[r].empty()) continue;
      int suggested_turn_signal_distance_ahead = suggested_turn_signal_distance_ahead_by_route_element_by_lane_element[r][l];

      // get preceding lane element
      if (r <= 0) break;
      int curr_r = r;
      auto* curr_lane_element = &lane_element;
      auto* prev_route_element = &route_elements[r - 1];
      auto prev_lane_element_idx_opt = route_planning_msgs::route_access::getPrecedingLaneElementIdx(l, *prev_route_element);

      // iterate over preceding lane elements within suggested distance to set suggested turn signal
      while (suggested_turn_signal_distance_ahead > 0 && prev_lane_element_idx_opt) {
        auto& prev_lane_element = prev_route_element->lane_elements[*prev_lane_element_idx_opt];
        if (!prev_route_element->is_enriched) break;  // only propagate through enriched route elements

        // stop if preceding lane element has its own suggested turn signal information
        if (!suggested_turn_signal_distance_ahead_by_route_element_by_lane_element[curr_r - 1].empty()) {
          int prev_suggested_turn_signal_distance_ahead =
              suggested_turn_signal_distance_ahead_by_route_element_by_lane_element[curr_r - 1][*prev_lane_element_idx_opt];
          if (prev_suggested_turn_signal_distance_ahead >= 0) {
            break;
          }
        }

        // check distance to preceding lane element
        const auto point = toEigen2d(curr_lane_element->reference_pose.position);
        const auto prev_point = toEigen2d(prev_lane_element.reference_pose.position);
        const double distance_to_prev_point = (point - prev_point).norm();
        if (distance_to_prev_point > suggested_turn_signal_distance_ahead) {
          break;  // stop if distance to preceding point exceeds remaining distance ahead
        }

        // set suggested turn signal of preceding lane element
        prev_lane_element.suggested_turn_signal = lane_element.suggested_turn_signal;

        // update remaining distance and move to next preceding lane element
        suggested_turn_signal_distance_ahead -= static_cast<uint8_t>(std::round(distance_to_prev_point));
        curr_r -= 1;
        if (curr_r <= 0) break;
        curr_lane_element = &prev_lane_element;
        prev_route_element = &route_elements[curr_r - 1];
        prev_lane_element_idx_opt =
            route_planning_msgs::route_access::getPrecedingLaneElementIdx(*prev_lane_element_idx_opt, *prev_route_element);
      }
    }
  }
}

void sortLaneletsByMatchingCost(const lanelet::BasicPoint2d& point,
                                std::vector<std::pair<double, lanelet::ConstLanelet>>& lanelets_with_distances,
                                const std::optional<lanelet::traffic_rules::TrafficRulesPtr>& traffic_rules) {
  struct LaneletMatchingCost {
    std::pair<double, lanelet::ConstLanelet> lanelet_with_distance;
    double cost;
  };

  std::vector<LaneletMatchingCost> lanelet_matching_costs;
  lanelet_matching_costs.reserve(lanelets_with_distances.size());

  // compute the matching cost for each candidate lanelet
  for (const auto& lanelet_with_distance : lanelets_with_distances) {
    const lanelet::ConstLanelet& lanelet = lanelet_with_distance.second;
    const lanelet::ArcCoordinates arc_coordinates = lanelet::geometry::toArcCoordinates(lanelet.centerline2d(), point);
    const bool point_is_inside_lanelet = lanelet::geometry::inside(lanelet, point);

    // favor lanelets containing the point and penalize lateral distance quadratically
    double cost = (point_is_inside_lanelet ? 0.5 : 2.0) * arc_coordinates.distance * arc_coordinates.distance;

    // keep non-passable lanelets as fallback candidates, but rank them lower
    if (traffic_rules && !traffic_rules.value()->canPass(lanelet)) {
      cost *= 2.0;
    }

    lanelet_matching_costs.push_back({lanelet_with_distance, cost});
  }

  // apply the sorted order to the original lanelet-distance pairs
  std::sort(lanelet_matching_costs.begin(), lanelet_matching_costs.end(),
            [](const LaneletMatchingCost& lhs, const LaneletMatchingCost& rhs) { return lhs.cost < rhs.cost; });

  for (size_t i = 0; i < lanelet_matching_costs.size(); ++i) {
    lanelets_with_distances.at(i) = lanelet_matching_costs[i].lanelet_with_distance;
  }
}

LocalRouteWindow extractLocalRouteWindow(const route_planning_msgs::msg::Route& full_route,
                                         const size_t current_global_idx,
                                         const double distance_behind,
                                         const double distance_ahead) {
  LocalRouteWindow result;
  result.route.header = full_route.header;
  result.route.destination = full_route.destination;
  result.route.intermediate_destinations = full_route.intermediate_destinations;
  const auto& full_route_elements = full_route.route_elements;
  if (current_global_idx >= full_route_elements.size()) {
    result.route.route_elements.clear();
    return result;
  }

  // find the route-element bounds by their absolute distances
  const double current_s = full_route_elements[current_global_idx].s;
  const auto first_it = std::lower_bound(
      full_route_elements.begin(), full_route_elements.end(), current_s - distance_behind,
      [](const route_planning_msgs::msg::RouteElement& route_element, const double s) { return route_element.s < s; });
  const auto last_it = std::upper_bound(
      full_route_elements.begin(), full_route_elements.end(), current_s + distance_ahead,
      [](const double s, const route_planning_msgs::msg::RouteElement& route_element) { return s < route_element.s; });
  result.first_global_idx = std::distance(full_route_elements.begin(), first_it);
  const size_t last_global_idx = std::distance(full_route_elements.begin(), last_it);
  result.route.route_elements.assign(first_it, last_it);

  // remap route indices from the complete route to the local window
  const auto remap_global_idx = [first_global_idx = result.first_global_idx, last_global_idx](const uint64_t global_idx) {
    return (global_idx >= first_global_idx && global_idx < last_global_idx)
               ? global_idx - first_global_idx
               : route_planning_msgs::msg::Route::INVALID_ROUTE_ELEMENT_IDX;
  };
  result.route.starting_route_element_idx = remap_global_idx(full_route.starting_route_element_idx);
  result.route.current_route_element_idx = current_global_idx - result.first_global_idx;
  result.route.destination_route_element_idx = remap_global_idx(full_route.destination_route_element_idx);
  return result;
}

}  // namespace lanelet2_route_planning
