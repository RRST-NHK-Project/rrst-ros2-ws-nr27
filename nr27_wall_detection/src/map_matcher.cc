#include "nr27_wall_detection/map_matcher.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <utility>

namespace nr27_wall_detection {
namespace {

constexpr double kEps = 1e-12;

// 外向きの法線 n の直線の、原点からの距離 c (n . x = c)
double LineOffset(const MapLine& line) {
  return line.normal.x * line.a.x + line.normal.y * line.a.y;
}

bool ParseLine(const std::string& text, MapLine* line) {
  std::stringstream ss(text);
  std::string cell;
  double v[4];
  for (double& value : v) {
    if (!std::getline(ss, cell, ',')) return false;
    char* end = nullptr;
    value = std::strtod(cell.c_str(), &end);
    if (end == cell.c_str()) return false;  // 数でない (見出しの行)
  }
  std::getline(ss, line->model);
  line->a = {v[0], v[1]};
  line->b = {v[2], v[3]};
  const double dx = v[2] - v[0];
  const double dy = v[3] - v[1];
  line->length = std::hypot(dx, dy);
  if (line->length < kEps) return false;
  // a -> b の右側が外 (sdf_to_vector_map.py は多角形を反時計回りに並べる)
  line->normal = {dy / line->length, -dx / line->length};
  return true;
}

// 同じ直線に乗る線に同じ番号を振る。
void AssignGroups(std::vector<MapLine>* lines, const MatcherConfig& config) {
  int next = 0;
  for (std::size_t i = 0; i < lines->size(); ++i) {
    MapLine& li = (*lines)[i];
    if (li.group >= 0) continue;
    li.group = next;
    for (std::size_t j = i + 1; j < lines->size(); ++j) {
      MapLine& lj = (*lines)[j];
      if (lj.group >= 0) continue;
      const double dot = li.normal.x * lj.normal.x + li.normal.y * lj.normal.y;
      if (dot < std::cos(config.collinear_angle)) continue;  // 向きが違う
      if (std::abs(LineOffset(li) - LineOffset(lj)) >
          config.collinear_distance) {
        continue;
      }
      lj.group = next;
    }
    ++next;
  }
}

// 2x2 対称行列 [[a, b], [b, c]] の固有値 (小さい順) と固有ベクトル
void Eigen2x2(double a, double b, double c, double values[2],
              Point2D vectors[2]) {
  const double half_trace = 0.5 * (a + c);
  const double det = a * c - b * b;
  const double disc = std::sqrt(std::max(0.0, half_trace * half_trace - det));
  values[0] = half_trace - disc;
  values[1] = half_trace + disc;
  for (int k = 0; k < 2; ++k) {
    // (A - lambda I) v = 0 の解。2 つの書き方のうち長い方を使う
    Point2D v1{b, values[k] - a};
    Point2D v2{values[k] - c, b};
    const double n1 = std::hypot(v1.x, v1.y);
    const double n2 = std::hypot(v2.x, v2.y);
    Point2D v = n1 >= n2 ? v1 : v2;
    double n = std::max(n1, n2);
    if (n < kEps) {  // 対角 (b = 0 で a = c など): 軸をそのまま使う
      v = k == 0 ? Point2D{1.0, 0.0} : Point2D{0.0, 1.0};
      n = 1.0;
    }
    vectors[k] = {v.x / n, v.y / n};
  }
  if (std::abs(b) < kEps && a > c) {  // 対角で a > c なら小さい方は y 軸
    vectors[0] = {0.0, 1.0};
    vectors[1] = {1.0, 0.0};
  }
}

}  // namespace

std::vector<MapLine> LoadMapLines(const std::string& path, std::string* error) {
  std::vector<MapLine> lines;
  std::ifstream file(path);
  if (!file) {
    if (error != nullptr) *error = "地図の線のファイルを開けない: " + path;
    return lines;
  }
  std::string text;
  while (std::getline(file, text)) {
    if (text.empty() || text[0] == '#') continue;
    MapLine line;
    if (ParseLine(text, &line)) lines.push_back(line);
  }
  if (lines.empty() && error != nullptr) {
    *error = "地図の線が 1 本も読めない: " + path;
  }
  return lines;
}

MapMatcher::MapMatcher(std::vector<MapLine> lines, const MatcherConfig& config)
    : lines_(std::move(lines)), config_(config) {
  for (MapLine& line : lines_) line.group = -1;
  AssignGroups(&lines_, config_);
}

int MapMatcher::Associate(const WallLine& wall, const Pose2D& prior,
                          WallMatch* match) const {
  const double c = std::cos(prior.yaw);
  const double s = std::sin(prior.yaw);
  // 見えた壁の端点を map 座標へ
  const auto to_map = [&](const Point2D& p) {
    return Point2D{prior.x + c * p.x - s * p.y, prior.y + s * p.x + c * p.y};
  };
  const Point2D e0 = to_map(wall.endpoint_begin);
  const Point2D e1 = to_map(wall.endpoint_end);

  std::set<int> groups;
  int best = -1;
  double best_score = 0.0;
  WallMatch best_match;
  for (std::size_t i = 0; i < lines_.size(); ++i) {
    const MapLine& line = lines_[i];
    // 外側にいなければ、その面は見えない
    const double d_expected = line.normal.x * (prior.x - line.a.x) +
                              line.normal.y * (prior.y - line.a.y);
    if (d_expected <= 0.0) continue;
    const double alpha_expected =
        std::atan2(-line.normal.y, -line.normal.x) - prior.yaw;
    const double r_angle = WrapPi(wall.normal_angle - alpha_expected);
    const double r_distance = wall.distance - d_expected;
    if (std::abs(r_angle) > config_.gate_angle) continue;
    if (std::abs(r_distance) > config_.gate_distance) continue;

    // 線分の範囲に重なるか (線の向きに射影した区間)
    const Point2D u{(line.b.x - line.a.x) / line.length,
                    (line.b.y - line.a.y) / line.length};
    const double t0 = (e0.x - line.a.x) * u.x + (e0.y - line.a.y) * u.y;
    const double t1 = (e1.x - line.a.x) * u.x + (e1.y - line.a.y) * u.y;
    const double lo = std::max(std::min(t0, t1), -config_.overlap_margin);
    const double hi =
        std::min(std::max(t0, t1), line.length + config_.overlap_margin);
    if (hi <= lo) continue;

    groups.insert(line.group);
    const double overlap = hi - lo;
    if (best < 0 || overlap > best_score) {
      best = static_cast<int>(i);
      best_score = overlap;
      best_match.map_index = best;
      best_match.residual_angle = r_angle;
      best_match.residual_distance = r_distance;
    }
  }
  if (groups.size() > 1) return -2;  // 別々の直線が候補に残った: 決めない
  if (best >= 0 && match != nullptr) *match = best_match;
  return best;
}

MatchResult MapMatcher::Match(const std::vector<WallLine>& walls,
                              const Pose2D& prior) const {
  MatchResult result;
  result.pose = prior;

  // 1 本の直線には 1 本の壁だけ使う (同じ壁が 2 つに割れて重く数えられないよう、
  // 支持点の多い方を残す)
  std::map<int, WallMatch> by_group;
  for (std::size_t k = 0; k < walls.size(); ++k) {
    WallMatch m;
    const int index = Associate(walls[k], prior, &m);
    if (index == -2) {
      result.ambiguous_walls.push_back(static_cast<int>(k));
      continue;
    }
    if (index < 0) {
      result.unmatched_walls.push_back(static_cast<int>(k));
      continue;
    }
    m.wall_index = static_cast<int>(k);
    const int group = lines_[index].group;
    auto it = by_group.find(group);
    if (it == by_group.end() ||
        walls[k].inlier_count > walls[it->second.wall_index].inlier_count) {
      by_group[group] = m;
    }
  }
  for (const auto& entry : by_group) result.matches.push_back(entry.second);
  if (result.matches.empty()) return result;

  // 1. 向き: 観測 alpha = phi - theta なので、残差 r = theta_prior - theta。
  //    壁ごとの角度の分散は、点 n 個・長さ L の直線の傾きの分散 12 sigma^2 / (n L^2)
  const double sr2 = config_.sigma_range * config_.sigma_range;
  const double sma2 = config_.sigma_map_angle * config_.sigma_map_angle;
  double sum_wa = 0.0, sum_wa_ra = 0.0;
  for (const WallMatch& m : result.matches) {
    const WallLine& w = walls[m.wall_index];
    const double n = std::max(1, w.inlier_count);
    const double len = std::max(w.segment_length, 0.05);
    const double wa = 1.0 / (12.0 * sr2 / (n * len * len) + sma2);
    sum_wa += wa;
    sum_wa_ra += wa * m.residual_angle;
  }
  result.pose.yaw = WrapPi(prior.yaw - sum_wa_ra / sum_wa);
  const double var_yaw = 1.0 / sum_wa;

  // 2. 位置: 壁までの距離は、壁ごとの当てはめの角度でなく、全部の壁で決めた向きを使って、
  //    見えた区間の中点から測り直す。短い壁を斜めに遠くから見ると、当てはめの角度の誤差が
  //    垂線の足までの腕の長さ s 倍で距離に乗る (2026-12-02、シムで 5 m 先の境界 12 点から
  //    y が ±140 mm 振れた)。測り直した距離の分散は sigma^2 / n + s^2 (向きの分散)
  //    残差 r_d = n . (p - p_prior)
  double a00 = 0.0, a01 = 0.0, a11 = 0.0, b0 = 0.0, b1 = 0.0;
  for (WallMatch& m : result.matches) {
    const WallLine& w = walls[m.wall_index];
    const MapLine& line = lines_[m.map_index];
    // 機体 -> 壁 の向き (地図の外向きの法線の反対) を、決めた向きで base 座標へ
    const double phi = std::atan2(-line.normal.y, -line.normal.x);
    const double ub = phi - result.pose.yaw;
    const Point2D u{std::cos(ub), std::sin(ub)};
    const Point2D mid{0.5 * (w.endpoint_begin.x + w.endpoint_end.x),
                      0.5 * (w.endpoint_begin.y + w.endpoint_end.y)};
    const double d_measured = u.x * mid.x + u.y * mid.y;
    const double arm = u.x * mid.y - u.y * mid.x;  // 垂線の足から中点まで
    const double d_expected = line.normal.x * (prior.x - line.a.x) +
                              line.normal.y * (prior.y - line.a.y);
    m.residual_distance = d_measured - d_expected;
    const double n = std::max(1, w.inlier_count);
    const double var_d =
        sr2 / n + config_.sigma_map_distance * config_.sigma_map_distance +
        arm * arm * (var_yaw + sma2);
    const double wd = 1.0 / var_d;
    a00 += wd * line.normal.x * line.normal.x;
    a01 += wd * line.normal.x * line.normal.y;
    a11 += wd * line.normal.y * line.normal.y;
    b0 += wd * line.normal.x * m.residual_distance;
    b1 += wd * line.normal.y * m.residual_distance;
  }

  double values[2];
  Point2D vectors[2];
  Eigen2x2(a00, a01, a11, values, vectors);
  double dx = 0.0, dy = 0.0;
  double c00 = 0.0, c01 = 0.0, c11 = 0.0;
  for (int k = 0; k < 2; ++k) {
    const Point2D& v = vectors[k];
    const bool observed =
        values[1] > kEps && values[k] > config_.min_eigen_ratio * values[1];
    double var = config_.unobserved_variance;
    if (observed) {
      const double proj = (v.x * b0 + v.y * b1) / values[k];
      dx += proj * v.x;
      dy += proj * v.y;
      var = 1.0 / values[k];
      ++result.position_rank;
    }
    c00 += var * v.x * v.x;
    c01 += var * v.x * v.y;
    c11 += var * v.y * v.y;
  }
  result.pose.x = prior.x + dx;
  result.pose.y = prior.y + dy;
  result.covariance = {c00, c01, 0.0, c01, c11, 0.0, 0.0, 0.0, var_yaw};
  result.valid = true;
  return result;
}

}  // namespace nr27_wall_detection
