// 見えた壁を地図の線に対応づけて、機体の位置と向きを出す (ROS 非依存)。
//
// 地図の線 (map 座標): 端点 a, b と外向きの単位法線 n (a -> b の右側が外)。
//   壁の外側 (n の側) にいる機体からだけ見える。
// 見えた壁 (base 座標): WallLine の法線角 alpha (機体 -> 壁) と距離 d。
//
// 機体の位置 p・向き theta が正しければ、外向きの法線 n の線について
//   alpha = atan2(-n) - theta,   d = n . (p - a)
// が成り立つ。どちらも (p, theta) に対して線形なので、重み付き最小二乗の
// 1 回で解が決まる (繰り返し不要)。向き → 位置の順に解く。
//
//   向き: theta = prior_theta - sum(w_a r_a) / sum(w_a)
//   位置: (sum w_d n n^T) dp = sum w_d n r_d
//
// 位置の d は、壁ごとの当てはめの法線角でなく、全部の壁で決めた向き theta を使い、
// 見えた区間の中点 m (base) を機体 -> 壁 の向き u に射影して測り直す (d = u . m)。
// 短い壁を遠くから斜めに見ると、当てはめの角度の誤差が垂線の足までの腕 s 倍で
// d に乗るため。分散は sigma^2 / n + sigma_map^2 + s^2 (var_theta + sigma_map_angle^2)。
//
// 位置の 2x2 行列の固有値が小さい向き (平行な壁しか見えないときの、壁に
// 沿う向き) は決まらないので、事前の値のまま大きな分散を付けて返す。

#ifndef NR27_WALL_DETECTION_MAP_MATCHER_H_
#define NR27_WALL_DETECTION_MAP_MATCHER_H_

#include <array>
#include <string>
#include <vector>

#include "nr27_wall_detection/wall_fitter.h"

namespace nr27_wall_detection {

struct MapLine {
  Point2D a;
  Point2D b;
  Point2D normal;  // 外向きの単位法線
  double length = 0.0;
  int group = -1;  // 同じ直線に乗る線は同じ番号 (MapMatcher が振る)
  std::string model;
};

// sdf_to_vector_map.py の *_lines.csv (x1,y1,x2,y2,model) を読む。
// '#' で始まる行と見出しの行は飛ばす。読めなければ空を返し、error に理由を書く。
std::vector<MapLine> LoadMapLines(const std::string& path, std::string* error);

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct MatcherConfig {
  // 対応づけのゲート: 事前の位置から見た「見えるはずの線」との差
  double gate_angle = DegToRad(8.0);  // [rad]
  double gate_distance = 0.20;        // [m]
  // 見えた壁の端点が、地図の線分の範囲からこれだけはみ出してもよい [m]
  double overlap_margin = 0.20;
  // 同じ直線とみなす差 (分かれた線分をまとめる)
  double collinear_angle = DegToRad(1.0);  // [rad]
  double collinear_distance = 0.02;        // [m]
  // 重み: 1 点の距離のばらつき、地図・取り付けの誤差の下限
  double sigma_range = 0.02;               // [m]
  double sigma_map_distance = 0.01;        // [m]
  double sigma_map_angle = DegToRad(0.3);  // [rad]
  // 決まらない向きに付ける分散 [m^2]
  double unobserved_variance = 1.0e4;
  // 位置の行列の固有値の比がこれ未満なら、小さい方の向きは決まらないとみなす
  double min_eigen_ratio = 1.0e-3;
};

struct WallMatch {
  int wall_index = -1;             // 渡した walls の番号
  int map_index = -1;              // 地図の線の番号
  double residual_angle = 0.0;     // 観測 - 予測 [rad]
  double residual_distance = 0.0;  // 観測 - 予測 [m]
};

struct MatchResult {
  bool valid = false;  // 1 本以上対応づいた
  Pose2D pose;         // 補正した位置・向き (map)
  // x, y, yaw の共分散 (行優先 3x3)
  std::array<double, 9> covariance{};
  int position_rank = 0;  // 位置の 2 方向のうち決まった数 (0, 1, 2)
  std::vector<WallMatch> matches;
  std::vector<int> ambiguous_walls;  // 候補が 2 つ以上の直線に掛かった壁
  std::vector<int> unmatched_walls;  // どの線とも合わなかった壁
};

class MapMatcher {
 public:
  MapMatcher(std::vector<MapLine> lines, const MatcherConfig& config);

  // walls は base 座標 (WallFitter の出力)。prior は map 座標の事前の位置。
  MatchResult Match(const std::vector<WallLine>& walls,
                    const Pose2D& prior) const;

  const std::vector<MapLine>& lines() const { return lines_; }
  const MatcherConfig& config() const { return config_; }

 private:
  // 1 本の壁に合う地図の線の番号。合わなければ -1、曖昧なら -2。
  int Associate(const WallLine& wall, const Pose2D& prior,
                WallMatch* match) const;

  std::vector<MapLine> lines_;
  MatcherConfig config_;
};

}  // namespace nr27_wall_detection

#endif  // NR27_WALL_DETECTION_MAP_MATCHER_H_
