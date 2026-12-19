// 見えた壁を地図の線に対応づけて、機体の位置と向きの補正を出すノード (BR 用)。
//
//   sub  scan                     (LaserScan)
//   tf   map <- base_link         今の推定 (対応づけの事前の値。スキャンの時刻で引く)
//   tf   base_link <- スキャンの frame   LiDAR の取り付け位置
//   pub  wall_localizer/pose      (PoseWithCovarianceStamped, map)
//        壁から求めた位置と向き。決まらない向き (平行な壁しか見えないとき) は
//        事前の値のまま、分散を unobserved_variance にする。混ぜるのは別のノード
//   pub  wall_localizer/markers   (MarkerArray) 対応づけの確認用
//
// 地図は dev_ws の sdf_to_vector_map.py が出す *_lines.csv。LiDAR の高さで切ったものを使う
// (BR は UST-30LX を床から 70 mm。maps/field_2027_ground_z070_lines.csv。床板 10 mm があるので
// --z 0.08、ランプは --skip-tilted で外す。作り方は dev_ws の docs/field.md)。
// 式と考え方は map_matcher.h。

#include <cmath>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nr27_wall_detection/map_matcher.h"
#include "nr27_wall_detection/wall_fitter.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace nr27_wall_detection {
namespace {

constexpr double kUnusedVariance = 1.0e6;  // z・roll・pitch (2D なので使わない)

geometry_msgs::msg::Point P(double x, double y) {
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  p.z = 0.0;
  return p;
}

}  // namespace

class WallLocalizerNode : public rclcpp::Node {
 public:
  WallLocalizerNode() : Node("wall_localizer") {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    const std::string default_map =
        ament_index_cpp::get_package_share_directory("nr27_wall_detection") +
        "/maps/field_2027_ground_z070_lines.csv";
    std::string map_file = declare_parameter<std::string>("map_lines_file", "");
    if (map_file.empty()) map_file = default_map;
    tf_timeout_ = declare_parameter<double>("tf_timeout", 0.05);
    publish_markers_ = declare_parameter<bool>("publish_markers", true);

    scan_config_.upside_down = declare_parameter<bool>("upside_down", false);
    scan_config_.range_min = declare_parameter<double>("range_min", 0.30);
    scan_config_.range_max = declare_parameter<double>("range_max", 12.0);
    scan_config_.fov_half = kPi;  // 全部の向きを使う

    FitterConfig fit;
    fit.ransac_iterations = declare_parameter<int>("ransac_iterations", 200);
    fit.inlier_threshold = declare_parameter<double>("inlier_threshold", 0.04);
    fit.min_inliers = declare_parameter<int>("min_inliers", 15);
    fit.min_inlier_ratio =
        0.0;  // 何枚も見えるので、全体に対する割合では弾かない
    fit.min_segment_length =
        declare_parameter<double>("min_segment_length", 0.30);
    fit.max_candidates = declare_parameter<int>("max_candidates", 8);
    fit.normal_tolerance = kPi;  // 向きでは選ばない
    const int seed = declare_parameter<int>("random_seed", 0);
    fitter_ = std::make_unique<WallFitter>(
        fit, seed == 0 ? std::random_device{}() : static_cast<unsigned>(seed));

    MatcherConfig mc;
    mc.gate_angle = DegToRad(declare_parameter<double>("gate_angle_deg", 8.0));
    mc.gate_distance = declare_parameter<double>("gate_distance", 0.20);
    mc.overlap_margin = declare_parameter<double>("overlap_margin", 0.20);
    mc.sigma_range = declare_parameter<double>("sigma_range", 0.02);
    mc.sigma_map_distance =
        declare_parameter<double>("sigma_map_distance", 0.01);
    mc.sigma_map_angle =
        DegToRad(declare_parameter<double>("sigma_map_angle_deg", 0.3));
    mc.unobserved_variance =
        declare_parameter<double>("unobserved_variance", 1.0e4);

    std::string error;
    std::vector<MapLine> lines = LoadMapLines(map_file, &error);
    if (lines.empty()) {
      RCLCPP_FATAL(get_logger(), "%s", error.c_str());
      throw std::runtime_error(error);
    }
    matcher_ = std::make_unique<MapMatcher>(std::move(lines), mc);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "wall_localizer/pose", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "wall_localizer/markers", 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        declare_parameter<std::string>("scan_topic", "scan"),
        rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan& msg) { OnScan(msg); });

    RCLCPP_INFO(get_logger(), "wall_localizer: 地図の線 %zu 本 (%s)",
                matcher_->lines().size(), map_file.c_str());
  }

 private:
  // target <- source の 2D の姿勢をスキャンの時刻で引く
  bool Lookup(const std::string& target, const std::string& source,
              const rclcpp::Time& stamp, Pose2D* pose) {
    try {
      const auto tf = tf_buffer_->lookupTransform(
          target, source, stamp, rclcpp::Duration::from_seconds(tf_timeout_));
      pose->x = tf.transform.translation.x;
      pose->y = tf.transform.translation.y;
      const auto& q = tf.transform.rotation;
      pose->yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      return true;
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "tf: %s",
                           e.what());
      return false;
    }
  }

  void OnScan(const sensor_msgs::msg::LaserScan& scan) {
    const rclcpp::Time stamp(scan.header.stamp);
    Pose2D mount;
    Pose2D prior;
    if (!Lookup(base_frame_, scan.header.frame_id, stamp, &mount)) return;
    if (!Lookup(map_frame_, base_frame_, stamp, &prior)) return;

    ScanFilterConfig sc = scan_config_;
    sc.mount_x = mount.x;
    sc.mount_y = mount.y;
    sc.mount_yaw = mount.yaw;
    const std::vector<Point2D> points =
        ScanToPoints(scan.angle_min, scan.angle_increment, scan.ranges,
                     scan.range_min, scan.range_max, sc);

    std::vector<WallLine> candidates;
    fitter_->FindWall(points, &candidates);
    std::vector<WallLine> walls;
    for (const WallLine& w : candidates) {
      if (fitter_->RejectReason(w, points.size()).empty()) walls.push_back(w);
    }

    const MatchResult result = matcher_->Match(walls, prior);
    if (publish_markers_)
      PublishMarkers(scan.header.stamp, walls, prior, result);
    if (!result.valid) return;

    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = scan.header.stamp;
    msg.header.frame_id = map_frame_;
    msg.pose.pose.position.x = result.pose.x;
    msg.pose.pose.position.y = result.pose.y;
    msg.pose.pose.orientation.z = std::sin(result.pose.yaw / 2.0);
    msg.pose.pose.orientation.w = std::cos(result.pose.yaw / 2.0);
    auto& c = msg.pose.covariance;  // x y z roll pitch yaw の 6x6
    c.fill(0.0);
    c[0] = result.covariance[0];
    c[1] = result.covariance[1];
    c[6] = result.covariance[3];
    c[7] = result.covariance[4];
    c[14] = c[21] = c[28] = kUnusedVariance;
    c[35] = result.covariance[8];
    pose_pub_->publish(msg);
  }

  // 緑 = 対応づいた地図の線、橙 = 曖昧で使わなかった壁、赤 = 合わなかった壁。
  // 壁は事前の位置で map に置く
  void PublishMarkers(const builtin_interfaces::msg::Time& stamp,
                      const std::vector<WallLine>& walls, const Pose2D& prior,
                      const MatchResult& result) {
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    const auto make = [&](int id, float r, float g, float b) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = stamp;
      m.ns = "wall_localizer";
      m.id = id;
      m.type = visualization_msgs::msg::Marker::LINE_LIST;
      m.scale.x = 0.04;
      m.color.r = r;
      m.color.g = g;
      m.color.b = b;
      m.color.a = 0.9f;
      m.pose.orientation.w = 1.0;
      return m;
    };
    auto matched = make(0, 0.1f, 0.85f, 0.2f);
    for (const WallMatch& m : result.matches) {
      const MapLine& line = matcher_->lines()[m.map_index];
      matched.points.push_back(P(line.a.x, line.a.y));
      matched.points.push_back(P(line.b.x, line.b.y));
    }
    const double c = std::cos(prior.yaw);
    const double s = std::sin(prior.yaw);
    const auto wall_points = [&](const std::vector<int>& index,
                                 visualization_msgs::msg::Marker* m) {
      for (int k : index) {
        for (const Point2D& e :
             {walls[k].endpoint_begin, walls[k].endpoint_end}) {
          m->points.push_back(
              P(prior.x + c * e.x - s * e.y, prior.y + s * e.x + c * e.y));
        }
      }
    };
    auto ambiguous = make(1, 1.0f, 0.6f, 0.0f);
    wall_points(result.ambiguous_walls, &ambiguous);
    auto unmatched = make(2, 0.9f, 0.1f, 0.1f);
    wall_points(result.unmatched_walls, &unmatched);
    for (auto* m : {&matched, &ambiguous, &unmatched}) {
      if (!m->points.empty()) array.markers.push_back(*m);
    }
    marker_pub_->publish(array);
  }

  std::string map_frame_;
  std::string base_frame_;
  double tf_timeout_ = 0.05;
  bool publish_markers_ = true;
  ScanFilterConfig scan_config_;
  std::unique_ptr<WallFitter> fitter_;
  std::unique_ptr<MapMatcher> matcher_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

}  // namespace nr27_wall_detection

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nr27_wall_detection::WallLocalizerNode>());
  rclcpp::shutdown();
  return 0;
}
