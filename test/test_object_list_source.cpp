#include <cmath>

#include <gtest/gtest.h>

#include <sumo_interface/object_list_source.hpp>

using sumo_interface::fromFrame;
using sumo_interface::isValidSourceName;
using sumo_interface::PerceptionRegion;
using sumo_interface::Point2D;
using sumo_interface::Pose2D;
using sumo_interface::toFrame;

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

TEST(ToFrame, WrapsYaw) {
  const Pose2D pose = toFrame(Pose2D{0.0, 0.0, 170.0 * M_PI / 180.0}, Pose2D{0.0, 0.0, -170.0 * M_PI / 180.0});
  EXPECT_NEAR(pose.yaw, 20.0 * M_PI / 180.0, 1e-9);
}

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

TEST(PerceptionRegion, CircularOutlineLiesOnCircle) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::CIRCULAR;
  region.radius = 50.0;
  const auto outline = region.outline();
  ASSERT_GE(outline.size(), 36u);
  for (const auto &point : outline) EXPECT_NEAR(std::hypot(point.x, point.y), 50.0, 1e-9);
  EXPECT_NEAR(outline.front().x, 50.0, 1e-9);  // starts on the x axis
}

TEST(PerceptionRegion, PolygonalOutlineIsPolygon) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::POLYGONAL;
  region.polygon_x = {0.0, 60.0, 60.0, 0.0};
  region.polygon_y = {-10.0, -40.0, 40.0, 10.0};
  const auto outline = region.outline();
  ASSERT_EQ(outline.size(), 4u);
  for (std::size_t i = 0; i < outline.size(); ++i) {
    EXPECT_EQ(outline[i].x, region.polygon_x[i]);
    EXPECT_EQ(outline[i].y, region.polygon_y[i]);
  }
}

TEST(PerceptionRegion, CircularIncludesBoundary) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::CIRCULAR;
  region.radius = 50.0;
  EXPECT_TRUE(region.contains(0.0, 0.0));
  EXPECT_TRUE(region.contains(30.0, -40.0));
  EXPECT_FALSE(region.contains(30.0, -40.1));
}

TEST(PerceptionRegion, PolygonalConvex) {
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::POLYGONAL;
  region.polygon_x = {0.0, 10.0, 10.0, 0.0};
  region.polygon_y = {-5.0, -5.0, 5.0, 5.0};
  EXPECT_TRUE(region.contains(5.0, 0.0));
  EXPECT_TRUE(region.contains(9.9, 4.9));
  EXPECT_FALSE(region.contains(-0.1, 0.0));
  EXPECT_FALSE(region.contains(5.0, 5.1));
}

TEST(PerceptionRegion, PolygonalNonConvexRitaSensor) {
  // Field of view of the RITA roadside sensors (etsi_its_v2x_generation, params.cpm.rita_intersection.yml)
  PerceptionRegion region;
  region.shape = PerceptionRegion::Shape::POLYGONAL;
  region.polygon_x = {-14.437, 25.474, 14.893, 14.893, 25.474, -14.437, -0.447, -0.447};
  region.polygon_y = {-36.705, -34.216, -2.832, 2.832, 36.705, 36.705, 2.832, -2.832};
  EXPECT_TRUE(region.contains(5.0, 0.0));     // narrow strip along the x axis
  EXPECT_TRUE(region.contains(20.0, 20.0));
  EXPECT_TRUE(region.contains(-5.0, 20.0));
  EXPECT_TRUE(region.contains(20.0, -20.0));
  EXPECT_FALSE(region.contains(20.0, 0.0));   // notch beyond the strip
  EXPECT_FALSE(region.contains(-5.0, 0.0));   // notch behind the strip
  EXPECT_FALSE(region.contains(0.0, 40.0));
  EXPECT_FALSE(region.contains(30.0, 0.0));
}

TEST(SourceName, MustBeUsableAsFrameTopicAndVehicleId) {
  EXPECT_TRUE(isValidSourceName("srisu1"));
  EXPECT_TRUE(isValidSourceName("connected_vehicle_2"));
  EXPECT_FALSE(isValidSourceName(""));
  EXPECT_FALSE(isValidSourceName("1rsu"));
  EXPECT_FALSE(isValidSourceName("rsu-1"));
  EXPECT_FALSE(isValidSourceName("rsu/1"));
}
