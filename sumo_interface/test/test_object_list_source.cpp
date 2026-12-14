// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <sumo_interface/object_list_source.hpp>

using sumo_interface::defaultEtsiStationId;
using sumo_interface::fromFrame;
using sumo_interface::isValidSourceName;
using sumo_interface::largestStronglyConnectedComponent;
using sumo_interface::PerceptionRegion;
using sumo_interface::Point2D;
using sumo_interface::Pose2D;
using sumo_interface::toEtsiStationId;
using sumo_interface::toFrame;

// Field of view of the RITA roadside sensors (etsi_its_v2x_generation, params.cpm.rita_intersection.yml)
const std::vector<Point2D> RITA_SENSOR_POLYGON{{-14.437, -36.705}, {25.474, -34.216}, {14.893, -2.832}, {14.893, 2.832},
                                               {25.474, 36.705},   {-14.437, 36.705}, {-0.447, 2.832},  {-0.447, -2.832}};

/**
 * @brief Poses are expressed in a rotated and translated frame.
 */
TEST(ToFrame, ExpressesPoseInRotatedAndTranslatedFrame) {
  const Pose2D frame{10.0, 5.0, M_PI / 2};  // x axis of the frame points north

  const Pose2D ahead = toFrame(frame, Pose2D{10.0, 15.0, M_PI / 2});
  EXPECT_NEAR(ahead.x, 10.0, 1e-9);
  EXPECT_NEAR(ahead.y, 0.0, 1e-9);
  EXPECT_NEAR(ahead.yaw, 0.0, 1e-9);

  const Pose2D left = toFrame(frame, Pose2D{0.0, 5.0, 0.0});
  EXPECT_NEAR(left.x, 0.0, 1e-9);
  EXPECT_NEAR(left.y, 10.0, 1e-9);
  EXPECT_NEAR(left.yaw, -M_PI / 2, 1e-9);
}

/**
 * @brief The yaw of a pose in a frame is wrapped to [-pi, pi).
 */
TEST(ToFrame, WrapsYaw) {
  const Pose2D pose = toFrame(Pose2D{0.0, 0.0, 170.0 * M_PI / 180.0}, Pose2D{0.0, 0.0, -170.0 * M_PI / 180.0});
  EXPECT_NEAR(pose.yaw, 20.0 * M_PI / 180.0, 1e-9);
}

/**
 * @brief fromFrame is the inverse of toFrame.
 */
TEST(FromFrame, IsInverseOfToFrame) {
  const Pose2D frame{-20.0, 7.5, -2.3};
  const Point2D point{3.0, -12.0};

  const Point2D in_map = fromFrame(frame, point);
  const Pose2D back = toFrame(frame, Pose2D{in_map.x, in_map.y, 0.0});
  EXPECT_NEAR(back.x, point.x, 1e-9);
  EXPECT_NEAR(back.y, point.y, 1e-9);

  const Point2D ahead = fromFrame(Pose2D{10.0, 5.0, M_PI / 2}, Point2D{10.0, 0.0});  // x axis points north
  EXPECT_NEAR(ahead.x, 10.0, 1e-9);
  EXPECT_NEAR(ahead.y, 15.0, 1e-9);
}

/**
 * @brief The outline of a circular perception region lies on the circle.
 */
TEST(PerceptionRegion, CircularOutlineLiesOnCircle) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::CIRCULAR;
  region.radius = 50.0;
  const auto outline = region.outline();
  ASSERT_GE(outline.size(), 36u);
  for (const auto& point : outline) EXPECT_NEAR(std::hypot(point.x, point.y), 50.0, 1e-9);
  EXPECT_NEAR(outline.front().x, 50.0, 1e-9);  // starts on the x axis
}

/**
 * @brief The outline of a polygonal perception region is its polygon.
 */
TEST(PerceptionRegion, PolygonalOutlineIsPolygon) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::POLYGONAL;
  region.polygon = {{0.0, -10.0}, {60.0, -40.0}, {60.0, 40.0}, {0.0, 10.0}};
  const auto outline = region.outline();
  ASSERT_EQ(outline.size(), 4u);
  for (std::size_t i = 0; i < outline.size(); ++i) {
    EXPECT_EQ(outline[i].x, region.polygon[i].x);
    EXPECT_EQ(outline[i].y, region.polygon[i].y);
  }
}

/**
 * @brief The polygon message of a perception region matches its outline.
 */
TEST(PerceptionRegion, PolygonMsgMatchesOutline) {
  PerceptionRegion polygonal;
  polygonal.shape = PerceptionRegion::Shape::POLYGONAL;
  polygonal.polygon = RITA_SENSOR_POLYGON;
  PerceptionRegion circular;
  circular.shape = PerceptionRegion::Shape::CIRCULAR;
  circular.radius = 75.0;

  for (const auto& region : {polygonal, circular}) {
    const auto outline = region.outline();
    const auto msg = region.toPolygonMsg();
    ASSERT_EQ(msg.points.size(), outline.size());
    for (std::size_t i = 0; i < outline.size(); ++i) {
      EXPECT_NEAR(msg.points[i].x, outline[i].x, 1e-5);
      EXPECT_NEAR(msg.points[i].y, outline[i].y, 1e-5);
      EXPECT_EQ(msg.points[i].z, 0.0f);
    }
  }
}

/**
 * @brief The CPM shape of a circular perception region is a circle centred on the reference position.
 */
TEST(PerceptionRegion, CpmShapeOfCircleIsCentredCircle) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::CIRCULAR;
  region.radius = 75.04;
  const auto shape = region.toCpmShape(1.0);  // a circle does not depend on the orientation
  ASSERT_TRUE(shape.has_value());
  EXPECT_EQ(shape->choice, etsi_its_cpm_ts_msgs::msg::Shape::CHOICE_CIRCULAR);
  EXPECT_EQ(shape->circular.radius.value, 750);                    // dm
  EXPECT_FALSE(shape->circular.shape_reference_point_is_present);  // centred on the CPM reference position

  region.radius = 1000.0;  // beyond the 409.5 m a CPM can carry
  EXPECT_EQ(region.toCpmShape(0.0)->circular.radius.value, etsi_its_cpm_ts_msgs::msg::StandardLength12b::MAX);
}

/**
 * @brief The CPM shape of a polygonal perception region is rotated into the axes of the map.
 */
TEST(PerceptionRegion, CpmShapeOfPolygonIsRotatedIntoMapAxes) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::POLYGONAL;
  region.polygon = {{0.0, -10.0}, {60.0, -40.0}, {60.0, 40.0}, {0.0, 10.0}};

  const auto shape = region.toCpmShape(M_PI / 2);  // source frame x axis points north
  ASSERT_TRUE(shape.has_value());
  EXPECT_EQ(shape->choice, etsi_its_cpm_ts_msgs::msg::Shape::CHOICE_POLYGONAL);
  EXPECT_FALSE(shape->polygonal.shape_reference_point_is_present);
  const auto& nodes = shape->polygonal.polygon.array;
  ASSERT_EQ(nodes.size(), 4u);
  for (std::size_t i = 0; i < nodes.size(); ++i) {  // (x, y) -> (-y, x), in cm
    EXPECT_EQ(nodes[i].x_coordinate.value, static_cast<int16_t>(std::lround(-region.polygon[i].y * 100.0)));
    EXPECT_EQ(nodes[i].y_coordinate.value, static_cast<int16_t>(std::lround(region.polygon[i].x * 100.0)));
    EXPECT_FALSE(nodes[i].z_coordinate_is_present);
  }

  region.polygon = {{0.0, 0.0}, {400.0, 0.0}, {0.0, -400.0}};  // beyond the 327.67 m a CPM can carry
  const auto clamped = region.toCpmShape(0.0)->polygonal.polygon.array;
  EXPECT_EQ(clamped[1].x_coordinate.value, etsi_its_cpm_ts_msgs::msg::CartesianCoordinate::POSITIVE_OUT_OF_RANGE);
  EXPECT_EQ(clamped[2].y_coordinate.value, etsi_its_cpm_ts_msgs::msg::CartesianCoordinate::NEGATIVE_OUT_OF_RANGE);
}

/**
 * @brief Polygons with more nodes than a CPM can carry have no CPM shape.
 */
TEST(PerceptionRegion, CpmShapeOmitsPolygonWithTooManyNodes) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::POLYGONAL;
  for (int i = 0; i < 17; ++i) {
    region.polygon.push_back(Point2D{10.0 * std::cos(2.0 * M_PI * i / 17), 10.0 * std::sin(2.0 * M_PI * i / 17)});
  }
  EXPECT_FALSE(region.toCpmShape(0.0).has_value());
  region.polygon.pop_back();
  EXPECT_TRUE(region.toCpmShape(0.0).has_value());  // 16 nodes are allowed
}

/**
 * @brief A circular perception region contains the points on its boundary.
 */
TEST(PerceptionRegion, CircularIncludesBoundary) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::CIRCULAR;
  region.radius = 50.0;
  EXPECT_TRUE(region.contains(0.0, 0.0));
  EXPECT_TRUE(region.contains(30.0, -40.0));
  EXPECT_FALSE(region.contains(30.0, -40.1));
}

/**
 * @brief A convex polygonal perception region contains exactly the points inside it.
 */
TEST(PerceptionRegion, PolygonalConvex) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::POLYGONAL;
  region.polygon = {{0.0, -5.0}, {10.0, -5.0}, {10.0, 5.0}, {0.0, 5.0}};
  EXPECT_TRUE(region.contains(5.0, 0.0));
  EXPECT_TRUE(region.contains(9.9, 4.9));
  EXPECT_FALSE(region.contains(-0.1, 0.0));
  EXPECT_FALSE(region.contains(5.0, 5.1));
}

/**
 * @brief The non-convex perception region of the RITA roadside units contains exactly the points inside it.
 */
TEST(PerceptionRegion, PolygonalNonConvexRitaSensor) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::POLYGONAL;
  region.polygon = RITA_SENSOR_POLYGON;
  EXPECT_TRUE(region.contains(5.0, 0.0));  // narrow strip along the x axis
  EXPECT_TRUE(region.contains(20.0, 20.0));
  EXPECT_TRUE(region.contains(-5.0, 20.0));
  EXPECT_TRUE(region.contains(20.0, -20.0));
  EXPECT_FALSE(region.contains(20.0, 0.0));  // notch beyond the strip
  EXPECT_FALSE(region.contains(-5.0, 0.0));  // notch behind the strip
  EXPECT_FALSE(region.contains(0.0, 40.0));
  EXPECT_FALSE(region.contains(30.0, 0.0));
}

/**
 * @brief Source names must be usable as frame ID, topic name and SUMO vehicle ID.
 */
TEST(SourceName, MustBeUsableAsFrameTopicAndVehicleId) {
  EXPECT_TRUE(isValidSourceName("srisu1"));
  EXPECT_TRUE(isValidSourceName("connected_vehicle_2"));
  EXPECT_FALSE(isValidSourceName(""));
  EXPECT_FALSE(isValidSourceName("1rsu"));
  EXPECT_FALSE(isValidSourceName("rsu-1"));
  EXPECT_FALSE(isValidSourceName("rsu/1"));
}

/**
 * @brief The default ETSI ITS station ID is a stable hash of the name.
 */
TEST(EtsiStationId, DefaultIsStableHashOfName) {
  EXPECT_EQ(defaultEtsiStationId("srisu1"), defaultEtsiStationId("srisu1"));
  EXPECT_NE(defaultEtsiStationId("srisu1"), defaultEtsiStationId("srisu2"));
  EXPECT_EQ(defaultEtsiStationId("ego"), static_cast<uint32_t>(std::hash<std::string>{}("ego")));
}

/**
 * @brief ETSI ITS station IDs must lie within the range of the standard.
 */
TEST(EtsiStationId, MustLieWithinRangeOfStandard) {
  EXPECT_EQ(toEtsiStationId(0), 0u);
  EXPECT_EQ(toEtsiStationId(1001), 1001u);
  EXPECT_EQ(toEtsiStationId(4294967295), 4294967295u);
  EXPECT_THROW(toEtsiStationId(-1), std::invalid_argument);
  EXPECT_THROW(toEtsiStationId(4294967296), std::invalid_argument);
}

using Graph = std::map<std::string, std::vector<std::string>>;
using Nodes = std::vector<std::string>;

/**
 * @brief The largest strongly connected component excludes map exits and areas reachable only one-way.
 */
TEST(LargestStronglyConnectedComponent, ExcludesMapExitsAndOneWayAreas) {
  // Ring road a-b-c-d with a one-way street into the loop x-y, which only paths (not in the graph) leave, and a road
  // e-f leaving the map; s only leads into the ring
  const Graph graph{{"a", {"b", "e"}}, {"b", {"c"}},         {"c", {"d", "x"}}, {"d", {"a"}}, {"e", {"f"}},
                    {"f", {}},         {"x", {"y", "path"}}, {"y", {"x"}},      {"s", {"a"}}};
  EXPECT_EQ(largestStronglyConnectedComponent(graph), (Nodes{"a", "b", "c", "d"}));
}

/**
 * @brief The largest strongly connected component includes turnarounds and two-way streets.
 */
TEST(LargestStronglyConnectedComponent, IncludesTurnaroundsAndTwoWayStreets) {
  // Two-way street a-b with turnarounds at its ends, connected two-way to the one-way loop c-d-e
  const Graph graph{{"a", {"b", "-a"}}, {"-a", {"a"}}, {"b", {"-b", "c"}}, {"-b", {"-a", "b"}},
                    {"c", {"d"}},       {"d", {"e"}},  {"e", {"c", "-b"}}};
  EXPECT_EQ(largestStronglyConnectedComponent(graph), (Nodes{"-a", "-b", "a", "b", "c", "d", "e"}));
}

/**
 * @brief Of several strongly connected components, the largest is chosen.
 */
TEST(LargestStronglyConnectedComponent, ChoosesLargestComponent) {
  const Graph graph{{"a", {"b"}}, {"b", {"a", "c"}}, {"c", {"d"}}, {"d", {"e"}}, {"e", {"c"}}};
  EXPECT_EQ(largestStronglyConnectedComponent(graph), (Nodes{"c", "d", "e"}));
}

/**
 * @brief Long chains do not overflow the stack, and empty graphs have no component.
 */
TEST(LargestStronglyConnectedComponent, HandlesLongChainsAndEmptyGraphs) {
  Graph ring;  // deep enough to overflow the stack of a recursive search
  constexpr int N = 200000;
  for (int i = 0; i < N; ++i) ring[std::to_string(i)] = {std::to_string((i + 1) % N)};
  EXPECT_EQ(largestStronglyConnectedComponent(ring).size(), static_cast<std::size_t>(N));

  EXPECT_TRUE(largestStronglyConnectedComponent(Graph{}).empty());
  EXPECT_EQ(largestStronglyConnectedComponent(Graph{{"a", {}}}), (Nodes{"a"}));
}
