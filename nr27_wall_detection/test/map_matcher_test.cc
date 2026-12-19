#include "nr27_wall_detection/map_matcher.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"

namespace nr27_wall_detection {
namespace {

// a -> b の右側が外 (sdf_to_vector_map.py と同じ決まり)
MapLine Line(double ax, double ay, double bx, double by) {
  MapLine line;
  line.a = {ax, ay};
  line.b = {bx, by};
  line.length = std::hypot(bx - ax, by - ay);
  line.normal = {(by - ay) / line.length, -(bx - ax) / line.length};
  return line;
}

// 4 m 四方の部屋の内壁。中にいる機体から見えるよう、外向きの法線を部屋の内側へ向ける
std::vector<MapLine> Room() {
  return {Line(-2, -2, -2, 2), Line(-2, 2, 2, 2), Line(2, 2, 2, -2),
          Line(2, -2, -2, -2)};
}

// 真の位置から見た、地図の線 line の見え方 (WallFitter の出力と同じ形)
WallLine Observe(const MapLine& line, const Pose2D& truth, int inliers = 200) {
  WallLine w;
  w.normal_angle =
      WrapPi(std::atan2(-line.normal.y, -line.normal.x) - truth.yaw);
  w.distance = line.normal.x * (truth.x - line.a.x) +
               line.normal.y * (truth.y - line.a.y);
  w.inlier_count = inliers;
  w.segment_length = line.length;
  const double c = std::cos(truth.yaw);
  const double s = std::sin(truth.yaw);
  const auto to_base = [&](const Point2D& p) {
    const double dx = p.x - truth.x;
    const double dy = p.y - truth.y;
    return Point2D{c * dx + s * dy, -s * dx + c * dy};
  };
  w.endpoint_begin = to_base(line.a);
  w.endpoint_end = to_base(line.b);
  return w;
}

constexpr Pose2D kTruth{0.4, -0.3, DegToRad(20.0)};
constexpr Pose2D kPrior{0.5, -0.35, DegToRad(23.0)};

TEST(MapMatcherTest, RecoversPoseFromTwoNonParallelWalls) {
  const std::vector<MapLine> room = Room();
  MapMatcher matcher(room, MatcherConfig{});
  std::vector<WallLine> walls;
  for (const MapLine& line : room) walls.push_back(Observe(line, kTruth));

  const MatchResult r = matcher.Match(walls, kPrior);
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.matches.size(), 4u);
  EXPECT_EQ(r.position_rank, 2);
  EXPECT_NEAR(r.pose.x, kTruth.x, 1e-9);
  EXPECT_NEAR(r.pose.y, kTruth.y, 1e-9);
  EXPECT_NEAR(r.pose.yaw, kTruth.yaw, 1e-9);
  EXPECT_LT(r.covariance[0], 1e-3);
  EXPECT_LT(r.covariance[4], 1e-3);
}

TEST(MapMatcherTest, OneWallFixesOnlyItsNormalAndYaw) {
  const std::vector<MapLine> room = Room();
  MapMatcher matcher(room, MatcherConfig{});
  // 東の壁 (x = 2) だけ見える: x と向きは決まり、y は事前の値のまま
  const MatchResult r = matcher.Match({Observe(room[2], kTruth)}, kPrior);
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.position_rank, 1);
  EXPECT_NEAR(r.pose.x, kTruth.x, 1e-9);
  EXPECT_NEAR(r.pose.y, kPrior.y, 1e-9);
  EXPECT_NEAR(r.pose.yaw, kTruth.yaw, 1e-9);
  EXPECT_LT(r.covariance[0], 1e-3);  // x は決まった
  EXPECT_GT(r.covariance[4], 1e3);   // y は決まらない
  EXPECT_NEAR(r.covariance[1], 0.0, 1e-6);
}

TEST(MapMatcherTest, ParallelWallsLeaveAlongWallUnobserved) {
  const std::vector<MapLine> room = Room();
  MapMatcher matcher(room, MatcherConfig{});
  const MatchResult r = matcher.Match(
      {Observe(room[0], kTruth), Observe(room[2], kTruth)}, kPrior);
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.position_rank, 1);
  EXPECT_NEAR(r.pose.x, kTruth.x, 1e-9);
  EXPECT_GT(r.covariance[4], 1e3);
}

TEST(MapMatcherTest, SkipsWallWhenTwoParallelLinesAreInTheGate) {
  // 0.3 m 間隔の段。観測は手前の線までの 1.0 m。事前の位置が 0.15 m 奥にずれていると
  // (y = -0.85)、手前の線 (予測 0.85 m) も奥の線 (予測 1.15 m) もゲート 0.2 m に入る
  const std::vector<MapLine> step = {Line(-2, 0.0, 2, 0.0),
                                     Line(-2, 0.3, 2, 0.3)};
  MatcherConfig config;
  config.gate_distance = 0.2;
  MapMatcher matcher(step, config);
  const Pose2D truth{0.0, -1.0, 0.0};
  const Pose2D prior{0.0, -0.85, 0.0};
  const MatchResult r = matcher.Match({Observe(step[0], truth)}, prior);
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.ambiguous_walls.size(), 1u);
}

TEST(MapMatcherTest, IgnoresBackFaces) {
  // 機体は線の裏側 (外向きの法線と反対側) にいる
  // (-2,1)->(2,1) の右側 (y < 1) が外。機体は y = 2 にいる
  const std::vector<MapLine> wall = {Line(-2, 1, 2, 1)};
  MapMatcher matcher(wall, MatcherConfig{});
  WallLine w;
  w.normal_angle = DegToRad(-90.0);
  w.distance = 1.0;
  w.inlier_count = 100;
  w.segment_length = 4.0;
  w.endpoint_begin = {-2, -1};
  w.endpoint_end = {2, -1};
  const MatchResult r = matcher.Match({w}, Pose2D{0.0, 2.0, 0.0});
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.unmatched_walls.size(), 1u);
}

TEST(MapMatcherTest, SplitSegmentsOnOneLineAreNotAmbiguous) {
  // 1 本の壁が 2 つの線分に分かれている (階段で切れた境界など)
  const std::vector<MapLine> split = {Line(2, 2, 2, 0.1), Line(2, -0.1, 2, -2),
                                      Line(-2, 2, 2, 2)};
  MapMatcher matcher(split, MatcherConfig{});
  WallLine east = Observe(Line(2, 2, 2, -2), kTruth);
  const MatchResult r =
      matcher.Match({east, Observe(split[2], kTruth)}, kPrior);
  ASSERT_TRUE(r.valid);
  EXPECT_TRUE(r.ambiguous_walls.empty());
  EXPECT_EQ(r.position_rank, 2);
  EXPECT_NEAR(r.pose.x, kTruth.x, 1e-9);
  EXPECT_NEAR(r.pose.y, kTruth.y, 1e-9);
}

TEST(MapMatcherTest, OutsideTheSegmentIsNotMatched) {
  // 見えた壁が、地図の線分の端から 1 m 以上先にある
  const std::vector<MapLine> lines = {Line(2, 2, 2, 1)};
  MapMatcher matcher(lines, MatcherConfig{});
  WallLine w = Observe(Line(2, -1, 2, -2), kTruth);
  EXPECT_FALSE(matcher.Match({w}, kTruth).valid);
}

TEST(MapMatcherTest, ShortFarWallAngleErrorDoesNotLeakIntoDistance) {
  // 東の長い壁で向きが決まる。南の壁は遠くの 0.3 m だけが見え、当てはめの角度が
  // 3 度ずれている (点が少ないとき)。腕は約 3 m なので、角度のまま d を使うと
  // y が 3 m x tan(3 deg) = 160 mm ずれる。決めた向きで中点から測り直せばずれない
  const std::vector<MapLine> room = Room();
  MapMatcher matcher(room, MatcherConfig{});
  const Pose2D truth{-1.5, 0.0, DegToRad(10.0)};
  const Pose2D prior{-1.45, 0.05, DegToRad(11.0)};
  WallLine east = Observe(room[2], truth);

  // 南の壁 (y = -2) の x = 1.5〜1.8 の部分。中点は正しく、向きだけ 3 度ずらす
  const double c = std::cos(truth.yaw);
  const double s = std::sin(truth.yaw);
  const auto to_base = [&](double x, double y) {
    const double dx = x - truth.x;
    const double dy = y - truth.y;
    return Point2D{c * dx + s * dy, -s * dx + c * dy};
  };
  const Point2D mid = to_base(1.65, -2.0);
  WallLine south = Observe(room[3], truth, 12);
  south.normal_angle += DegToRad(3.0);
  const Point2D t{-std::sin(south.normal_angle), std::cos(south.normal_angle)};
  south.distance = std::cos(south.normal_angle) * mid.x +
                   std::sin(south.normal_angle) * mid.y;
  south.segment_length = 0.3;
  south.endpoint_begin = {mid.x - 0.15 * t.x, mid.y - 0.15 * t.y};
  south.endpoint_end = {mid.x + 0.15 * t.x, mid.y + 0.15 * t.y};

  const MatchResult r = matcher.Match({east, south}, prior);
  ASSERT_TRUE(r.valid);
  ASSERT_EQ(r.matches.size(), 2u);
  EXPECT_EQ(r.position_rank, 2);
  EXPECT_NEAR(r.pose.y, truth.y, 0.005);
  EXPECT_NEAR(r.pose.x, truth.x, 1e-6);
  // 分散も腕の分だけ大きい (自信過剰にならない)
  EXPECT_GT(r.covariance[4], r.covariance[0]);
}

TEST(MapMatcherTest, LoadsCsvWithCommentsAndHeader) {
  const std::string path = ::testing::TempDir() + "/map_matcher_test_lines.csv";
  {
    std::ofstream f(path);
    f << "# comment\nx1,y1,x2,y2,model\n0,0,1,0,field\n1,0,1,1,field\n";
  }
  std::string error;
  const std::vector<MapLine> lines = LoadMapLines(path, &error);
  ASSERT_EQ(lines.size(), 2u) << error;
  EXPECT_NEAR(lines[0].normal.x, 0.0, 1e-12);  // (0,0)->(1,0) の右は -y
  EXPECT_NEAR(lines[0].normal.y, -1.0, 1e-12);
  EXPECT_EQ(lines[0].model, "field");
  std::remove(path.c_str());

  EXPECT_TRUE(LoadMapLines(path, &error).empty());
  EXPECT_FALSE(error.empty());
}

}  // namespace
}  // namespace nr27_wall_detection
