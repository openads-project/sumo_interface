// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <cmath>

#include <gtest/gtest.h>

#include <sumo_interface/connected_vehicle_route.hpp>

using route_planning_msgs::msg::LaneBoundary;
using route_planning_msgs::msg::LaneElement;
using route_planning_msgs::msg::RegulatoryElement;
using sumo_interface::EdgeLanes;
using sumo_interface::LanePlanStep;
using sumo_interface::Point2D;
using sumo_interface::Pose2D;

namespace {

/// Edge whose lanes continue straight into the same lanes of the next edge
EdgeLanes straightEdge(int lanes) {
  EdgeLanes edge;
  edge.lane_count = lanes;
  for (int l = 0; l < lanes; ++l) edge.targets.push_back({l});
  return edge;
}

int laneChanges(const std::vector<LanePlanStep>& plan) {
  int changes = 0;
  for (const auto& step : plan) changes += std::abs(step.exit - step.entry);
  return changes;
}

}  // namespace

/**
 * @brief The length of a polyline is the sum of its segment lengths, 0 for a single point.
 */
TEST(Polyline, Length) {
  EXPECT_NEAR(sumo_interface::polylineLength({{0.0, 0.0}, {3.0, 4.0}, {3.0, 10.0}}), 11.0, 1e-9);
  EXPECT_NEAR(sumo_interface::polylineLength({{1.0, 1.0}}), 0.0, 1e-9);
}

/**
 * @brief Poses along a polyline follow its segments and are clamped to its ends.
 */
TEST(Polyline, PoseAlongSegmentsAndClampedAtEnds) {
  const std::vector<Point2D> polyline{{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}};

  const Pose2D middle = sumo_interface::poseOnPolyline(polyline, 5.0);
  EXPECT_NEAR(middle.x, 5.0, 1e-9);
  EXPECT_NEAR(middle.y, 0.0, 1e-9);
  EXPECT_NEAR(middle.yaw, 0.0, 1e-9);

  const Pose2D second = sumo_interface::poseOnPolyline(polyline, 12.0);
  EXPECT_NEAR(second.x, 10.0, 1e-9);
  EXPECT_NEAR(second.y, 2.0, 1e-9);
  EXPECT_NEAR(second.yaw, M_PI / 2, 1e-9);

  const Pose2D before = sumo_interface::poseOnPolyline(polyline, -3.0);
  EXPECT_NEAR(before.x, 0.0, 1e-9);
  EXPECT_NEAR(before.yaw, 0.0, 1e-9);

  const Pose2D after = sumo_interface::poseOnPolyline(polyline, 50.0);
  EXPECT_NEAR(after.x, 10.0, 1e-9);
  EXPECT_NEAR(after.y, 10.0, 1e-9);
  EXPECT_NEAR(after.yaw, M_PI / 2, 1e-9);
}

/**
 * @brief Zero-length segments do not determine the direction of a pose.
 */
TEST(Polyline, IgnoresZeroLengthSegmentsForDirection) {
  const std::vector<Point2D> polyline{{0.0, 0.0}, {0.0, 5.0}, {0.0, 5.0}};
  const Pose2D end = sumo_interface::poseOnPolyline(polyline, 5.0);
  EXPECT_NEAR(end.y, 5.0, 1e-9);
  EXPECT_NEAR(end.yaw, M_PI / 2, 1e-9);
}

/**
 * @brief Poses from cumulative lengths take the segment at vertices and after zero-length segments.
 */
TEST(Polyline, CumulativeLengthsFindSegmentAtVerticesAndAfterZeroLengthSegments) {
  const std::vector<Point2D> polyline{{0.0, 0.0}, {0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}};
  const auto lengths = sumo_interface::cumulativeLengths(polyline);
  ASSERT_EQ(lengths.size(), polyline.size());
  EXPECT_NEAR(lengths.back(), 20.0, 1e-9);

  // At the start, the direction of the first segment that has one
  const Pose2D start = sumo_interface::poseOnPolyline(polyline, lengths, 0.0);
  EXPECT_NEAR(start.x, 0.0, 1e-9);
  EXPECT_NEAR(start.yaw, 0.0, 1e-9);

  // At a vertex, the end of the segment that reaches it
  const Pose2D vertex = sumo_interface::poseOnPolyline(polyline, lengths, 10.0);
  EXPECT_NEAR(vertex.x, 10.0, 1e-9);
  EXPECT_NEAR(vertex.y, 0.0, 1e-9);
  EXPECT_NEAR(vertex.yaw, 0.0, 1e-9);

  const Pose2D after_vertex = sumo_interface::poseOnPolyline(polyline, lengths, 10.5);
  EXPECT_NEAR(after_vertex.y, 0.5, 1e-9);
  EXPECT_NEAR(after_vertex.yaw, M_PI / 2, 1e-9);

  const Pose2D before = sumo_interface::poseOnPolyline(polyline, lengths, -1.0);
  EXPECT_NEAR(before.x, 0.0, 1e-9);
  EXPECT_NEAR(before.yaw, 0.0, 1e-9);
}

/**
 * @brief The planned lane stays the same on a straight road.
 */
TEST(PlanLanes, KeepsLaneOnStraightRoad) {
  const auto plan = sumo_interface::planLanes({straightEdge(2), straightEdge(2), straightEdge(2)}, 1);
  ASSERT_EQ(plan.size(), 3u);
  for (const auto& step : plan) {
    EXPECT_EQ(step.entry, 1);
    EXPECT_EQ(step.exit, 1);
  }
  EXPECT_EQ(plan[0].target, 1);
  EXPECT_EQ(plan[2].target, -1);
}

/**
 * @brief The planned lane changes away from a lane that ends.
 */
TEST(PlanLanes, ChangesLaneBeforeLaneDrop) {
  EdgeLanes two_lanes;
  two_lanes.lane_count = 2;
  two_lanes.targets = {{0}, {}};  // the left lane ends
  const auto plan = sumo_interface::planLanes({two_lanes, straightEdge(1)}, 1);
  ASSERT_EQ(plan.size(), 2u);
  EXPECT_EQ(plan[0].entry, 1);
  EXPECT_EQ(plan[0].exit, 0);
  EXPECT_EQ(plan[0].target, 0);
  EXPECT_EQ(plan[1].entry, 0);
}

/**
 * @brief The planned lane changes over several lanes to the only lane that turns into the next edge.
 */
TEST(PlanLanes, ChangesOverSeveralLanesToTurnLane) {
  EdgeLanes approach;
  approach.lane_count = 3;
  approach.targets = {{}, {}, {0}};  // only the leftmost lane turns into the next edge
  const auto plan = sumo_interface::planLanes({approach, straightEdge(1)}, 0);
  ASSERT_EQ(plan.size(), 2u);
  EXPECT_EQ(plan[0].exit, 2);
  EXPECT_EQ(laneChanges(plan), 2);
}

/**
 * @brief Lane changes are planned on the edge where they are needed, not earlier.
 */
TEST(PlanLanes, DefersLaneChangeToEdgeWhereItIsNeeded) {
  EdgeLanes later;
  later.lane_count = 2;
  later.targets = {{}, {0}};  // on the second edge, only the left lane continues
  const auto plan = sumo_interface::planLanes({straightEdge(2), later, straightEdge(1)}, 0);
  ASSERT_EQ(plan.size(), 3u);
  EXPECT_EQ(plan[0].exit, 0);  // keeps the lane on the first edge
  EXPECT_EQ(plan[1].entry, 0);
  EXPECT_EQ(plan[1].exit, 1);
  EXPECT_EQ(laneChanges(plan), 1);
}

/**
 * @brief Of several targets of a lane, the one that avoids later lane changes is chosen.
 */
TEST(PlanLanes, PrefersTargetThatAvoidsLaneChanges) {
  EdgeLanes split;
  split.lane_count = 1;
  split.targets = {{0, 1}};  // the lane widens into two lanes, the first target is preferred on ties
  EdgeLanes next;
  next.lane_count = 2;
  next.targets = {{}, {0}};  // only the left lane continues
  const auto plan = sumo_interface::planLanes({split, next, straightEdge(1)}, 0);
  ASSERT_EQ(plan.size(), 3u);
  EXPECT_EQ(plan[0].target, 1);
  EXPECT_EQ(plan[0].target_link, 1);
  EXPECT_EQ(laneChanges(plan), 0);

  const auto tie = sumo_interface::planLanes({split, straightEdge(2), straightEdge(2)}, 0);
  ASSERT_EQ(tie.size(), 3u);
  EXPECT_EQ(tie[0].target_link, 0);
}

/**
 * @brief The plan is empty if the route cannot be followed or the entry lane is invalid.
 */
TEST(PlanLanes, EmptyIfRouteCannotBeFollowedOrEntryInvalid) {
  EdgeLanes dead_end;
  dead_end.lane_count = 2;
  dead_end.targets = {{}, {}};
  EXPECT_TRUE(sumo_interface::planLanes({dead_end, straightEdge(1)}, 0).empty());
  EXPECT_TRUE(sumo_interface::planLanes({straightEdge(2)}, 2).empty());
  EXPECT_TRUE(sumo_interface::planLanes({}, 0).empty());
}

/**
 * @brief SUMO link states map to traffic light, right-of-way, yield and stop regulatory elements.
 */
TEST(LinkState, MapsToRegulatoryElements) {
  const auto green = sumo_interface::regulationOfLinkState('G');
  ASSERT_TRUE(green);
  EXPECT_EQ(green->type, RegulatoryElement::TYPE_TRAFFIC_LIGHT);
  EXPECT_EQ(green->meta_value, RegulatoryElement::META_VALUE_MOVEMENT_ALLOWED);
  EXPECT_TRUE(green->is_traffic_light);

  for (const char state : {'r', 'y', 'Y', 'u'}) {
    const auto stop_light = sumo_interface::regulationOfLinkState(state);
    ASSERT_TRUE(stop_light);
    EXPECT_EQ(stop_light->type, RegulatoryElement::TYPE_TRAFFIC_LIGHT);
    EXPECT_EQ(stop_light->meta_value, RegulatoryElement::META_VALUE_MOVEMENT_RESTRICTED);
  }

  EXPECT_EQ(sumo_interface::regulationOfLinkState('M')->type, RegulatoryElement::TYPE_RIGHT_OF_WAY);
  EXPECT_EQ(sumo_interface::regulationOfLinkState('m')->type, RegulatoryElement::TYPE_YIELD);
  EXPECT_EQ(sumo_interface::regulationOfLinkState('=')->type, RegulatoryElement::TYPE_YIELD);
  EXPECT_EQ(sumo_interface::regulationOfLinkState('s')->type, RegulatoryElement::TYPE_STOP);
  EXPECT_FALSE(sumo_interface::regulationOfLinkState('m')->is_traffic_light);
  EXPECT_FALSE(sumo_interface::regulationOfLinkState('O'));
  EXPECT_FALSE(sumo_interface::regulationOfLinkState('\0'));
}

/**
 * @brief SUMO link directions map to the suggested turn signals.
 */
TEST(LinkDirection, MapsToTurnSignal) {
  EXPECT_EQ(sumo_interface::turnSignalOfLinkDirection("l"), LaneElement::SUGGESTED_TURN_SIGNAL_LEFT);
  EXPECT_EQ(sumo_interface::turnSignalOfLinkDirection("t"), LaneElement::SUGGESTED_TURN_SIGNAL_LEFT);
  EXPECT_EQ(sumo_interface::turnSignalOfLinkDirection("R"), LaneElement::SUGGESTED_TURN_SIGNAL_RIGHT);
  EXPECT_EQ(sumo_interface::turnSignalOfLinkDirection("s"), LaneElement::SUGGESTED_TURN_SIGNAL_NONE);
}

/**
 * @brief The lane boundary type follows the lane change permissions in both directions.
 */
TEST(LaneBoundary, TypeFromCrossingPermissions) {
  EXPECT_EQ(sumo_interface::laneBoundaryType(true, true), LaneBoundary::TYPE_CROSSING_ALLOWED);
  EXPECT_EQ(sumo_interface::laneBoundaryType(true, false), LaneBoundary::TYPE_CROSSING_ALLOWED_FROM_LEFT);
  EXPECT_EQ(sumo_interface::laneBoundaryType(false, true), LaneBoundary::TYPE_CROSSING_ALLOWED_FROM_RIGHT);
  EXPECT_EQ(sumo_interface::laneBoundaryType(false, false), LaneBoundary::TYPE_CROSSING_RESTRICTED);
}
