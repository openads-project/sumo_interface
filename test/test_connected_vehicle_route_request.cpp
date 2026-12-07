#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include <sumo_interface/connected_vehicle_route_request.hpp>

using sumo_interface::Point2D;
using sumo_interface::RouteRequest;

namespace {

geographic_msgs::msg::GeoPoint geoPoint(double latitude, double longitude) {
  geographic_msgs::msg::GeoPoint point;
  point.latitude = latitude;
  point.longitude = longitude;
  return point;
}

RouteRequest waypointRequest(uint8_t mode, const std::vector<float> &wait_times) {
  RouteRequest request;
  request.mode = mode;
  for (std::size_t i = 0; i < wait_times.size(); ++i) {
    request.waypoints.push_back(geoPoint(50.78 + 0.001 * static_cast<double>(i), 6.05));
  }
  request.wait_times = wait_times;
  return request;
}

}  // namespace

TEST(ValidateRouteRequest, AcceptsValidWaypointRequests) {
  EXPECT_FALSE(sumo_interface::validateRouteRequest(waypointRequest(RouteRequest::MODE_ROUTE, {-1.0f, 0.0f, 10.0f})));
  EXPECT_FALSE(sumo_interface::validateRouteRequest(waypointRequest(RouteRequest::MODE_LOOP, {5.0f})));
}

TEST(ValidateRouteRequest, RandomModesIgnoreWaypointsAndWaitTimes) {
  for (const uint8_t mode : {RouteRequest::MODE_RANDOM, RouteRequest::MODE_RANDOM_CONTINUOUS}) {
    RouteRequest request;
    request.mode = mode;
    EXPECT_FALSE(sumo_interface::validateRouteRequest(request));
    request.waypoints.push_back(geoPoint(std::numeric_limits<double>::quiet_NaN(), 6.0));
    EXPECT_FALSE(sumo_interface::validateRouteRequest(request));
  }
}

TEST(ValidateRouteRequest, RejectsUnknownMode) {
  EXPECT_EQ(sumo_interface::validateRouteRequest(waypointRequest(4, {0.0f})), "Unknown route planning mode.");
}

TEST(ValidateRouteRequest, RejectsEmptyOrMismatchedArrays) {
  const std::string message = "Waypoints and wait times must be nonempty arrays of equal length.";
  EXPECT_EQ(sumo_interface::validateRouteRequest(waypointRequest(RouteRequest::MODE_ROUTE, {})), message);
  auto request = waypointRequest(RouteRequest::MODE_LOOP, {-1.0f, 0.0f});
  request.wait_times.pop_back();
  EXPECT_EQ(sumo_interface::validateRouteRequest(request), message);
}

TEST(ValidateRouteRequest, RejectsInvalidCoordinates) {
  auto request = waypointRequest(RouteRequest::MODE_ROUTE, {-1.0f, 0.0f});
  request.waypoints[1].latitude = 91.0;
  EXPECT_EQ(sumo_interface::validateRouteRequest(request), "Waypoint 1 has invalid WGS84 coordinates.");
  request.waypoints[1].latitude = 50.0;
  request.waypoints[0].longitude = -181.0;
  EXPECT_EQ(sumo_interface::validateRouteRequest(request), "Waypoint 0 has invalid WGS84 coordinates.");
}

TEST(ValidateRouteRequest, IgnoresAltitude) {
  auto request = waypointRequest(RouteRequest::MODE_ROUTE, {-1.0f, 0.0f});
  request.waypoints[0].altitude = std::numeric_limits<double>::quiet_NaN();  // unknown altitude
  request.waypoints[1].altitude = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(sumo_interface::validateRouteRequest(request));
}

TEST(ValidateRouteRequest, RejectsInvalidWaitTimes) {
  const std::string message = "Wait times must be -1 (intermediate waypoint) or finite and nonnegative.";
  EXPECT_EQ(sumo_interface::validateRouteRequest(waypointRequest(RouteRequest::MODE_ROUTE, {-0.5f, 0.0f})), message);
  EXPECT_EQ(sumo_interface::validateRouteRequest(
              waypointRequest(RouteRequest::MODE_ROUTE, {std::numeric_limits<float>::infinity(), 0.0f})),
            message);
}

TEST(ValidateRouteRequest, RequiresFinalDestination) {
  EXPECT_EQ(sumo_interface::validateRouteRequest(waypointRequest(RouteRequest::MODE_ROUTE, {0.0f, -1.0f})),
            "The final waypoint must be a destination.");
}

TEST(RouteRequestModeName, NamesAllModes) {
  EXPECT_EQ(sumo_interface::routeRequestModeName(RouteRequest::MODE_ROUTE), "ROUTE");
  EXPECT_EQ(sumo_interface::routeRequestModeName(RouteRequest::MODE_LOOP), "LOOP");
  EXPECT_EQ(sumo_interface::routeRequestModeName(RouteRequest::MODE_RANDOM), "RANDOM");
  EXPECT_EQ(sumo_interface::routeRequestModeName(RouteRequest::MODE_RANDOM_CONTINUOUS), "RANDOM_CONTINUOUS");
  EXPECT_EQ(sumo_interface::routeRequestModeName(7), "UNKNOWN");
}

TEST(ProjectOntoPolyline, ClosestPointAndOffset) {
  const std::vector<Point2D> polyline{{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}};
  auto projection = sumo_interface::projectOntoPolyline(polyline, {4.0, 2.0});
  EXPECT_NEAR(projection.distance, 2.0, 1e-9);
  EXPECT_NEAR(projection.offset, 4.0, 1e-9);
  projection = sumo_interface::projectOntoPolyline(polyline, {13.0, 6.0});
  EXPECT_NEAR(projection.distance, 3.0, 1e-9);
  EXPECT_NEAR(projection.offset, 16.0, 1e-9);
}

TEST(ProjectOntoPolyline, ClampedToEnds) {
  const std::vector<Point2D> polyline{{0.0, 0.0}, {10.0, 0.0}};
  auto projection = sumo_interface::projectOntoPolyline(polyline, {-3.0, 4.0});
  EXPECT_NEAR(projection.distance, 5.0, 1e-9);
  EXPECT_NEAR(projection.offset, 0.0, 1e-9);
  projection = sumo_interface::projectOntoPolyline(polyline, {12.0, 0.0});
  EXPECT_NEAR(projection.distance, 2.0, 1e-9);
  EXPECT_NEAR(projection.offset, 10.0, 1e-9);
}

TEST(ProjectOntoPolyline, DegeneratePolylines) {
  EXPECT_TRUE(std::isinf(sumo_interface::projectOntoPolyline({}, {1.0, 1.0}).distance));
  const auto projection = sumo_interface::projectOntoPolyline({{1.0, 1.0}}, {4.0, 5.0});
  EXPECT_NEAR(projection.distance, 5.0, 1e-9);
  EXPECT_NEAR(projection.offset, 0.0, 1e-9);
  // Repeated points have no direction but still a distance
  EXPECT_NEAR(sumo_interface::projectOntoPolyline({{1.0, 1.0}, {1.0, 1.0}}, {1.0, 3.0}).distance, 2.0, 1e-9);
}

TEST(AppendPath, SharedEdgeBetweenLegsOnce) {
  std::vector<std::string> route{"a", "b"};
  sumo_interface::appendPath(route, {"b", "c", "d"});
  EXPECT_EQ(route, (std::vector<std::string>{"a", "b", "c", "d"}));
}

TEST(AppendPath, LegOnSameEdgeAddsNothing) {
  std::vector<std::string> route{"a", "b"};
  sumo_interface::appendPath(route, {"b"});
  EXPECT_EQ(route, (std::vector<std::string>{"a", "b"}));
}

TEST(AppendPath, LoopBackToSameEdge) {
  std::vector<std::string> route{"a"};
  sumo_interface::appendPath(route, {"a", "b", "c", "a"});
  EXPECT_EQ(route, (std::vector<std::string>{"a", "b", "c", "a"}));
}

TEST(AppendPath, DisjointPathAndEmptyRoute) {
  std::vector<std::string> route;
  sumo_interface::appendPath(route, {"a", "b"});
  EXPECT_EQ(route, (std::vector<std::string>{"a", "b"}));
  sumo_interface::appendPath(route, {"c"});  // e.g. the edge after a junction the vehicle is on
  EXPECT_EQ(route, (std::vector<std::string>{"a", "b", "c"}));
}
