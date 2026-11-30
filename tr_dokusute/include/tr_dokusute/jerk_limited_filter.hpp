// 機体速度 (vx, vy, wz) をジャーク制限つきの S 字で目標へ寄せるフィルタ。
// ROS に依存しない。ヘッダだけ・float・動的確保なし・例外なし。
//
// 元は BR の Python 参照実装 tools/swerve_stack/motion_profile.py の
// vector_step / VectorJerkLimitedFilter (式は docs/scurve_prompt.md の §3.4 の追記)。
// test_jerk_limited_filter.cpp で Python 版と同じ値になることを確かめている。
//
// 考え方: 各軸を加速度の上限 A_i で割った「正規化した空間」で、
//   加速度のノルム |a| <= 1、ジャークのノルム <= J_n (= J / A [1/s]) を守る。
// 残りの差 e の向き u = e/|e| に、欲しい加速度の大きさ
//   s = min(1, J_n (-dt/2 + sqrt(dt^2/4 + 2|e|/J_n)))
// をとり、加速度の変化を J_n dt 以下に縮めてから |a| <= 1 の球に収める。
// 目標の向きが一定なら速度の向きは変わらない (斜めに走り出しても曲がらない)。

#ifndef TR_DOKUSUTE__JERK_LIMITED_FILTER_HPP_
#define TR_DOKUSUTE__JERK_LIMITED_FILTER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace tr_dokusute {

using Vec3f = std::array<float, 3>;

namespace jerk_limited_detail {

inline float Norm(const Vec3f& v) {
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

}  // namespace jerk_limited_detail

// 正規化した空間で 1 周期進める。velocity と accel を書き換える。
// jerk_norm = J_n [1/s]、dt [s] はどちらも正にすること。
inline void VectorJerkStep(Vec3f& velocity, Vec3f& accel, const Vec3f& target,
                           float jerk_norm, float dt) {
  using jerk_limited_detail::Norm;
  Vec3f error{};
  for (std::size_t i = 0; i < 3; ++i) error[i] = target[i] - velocity[i];
  const float e_norm = Norm(error);
  const float a_norm = Norm(accel);
  const float step = jerk_norm * dt;

  // 目標の近くでは速度と加速度を目標にそろえる (行き過ぎを繰り返さないため)
  if (e_norm < step * dt && a_norm < step) {
    velocity = target;
    accel = Vec3f{};
    return;
  }

  const float wanted = std::min(
      1.0f, jerk_norm * (-dt / 2.0f + std::sqrt(dt * dt / 4.0f +
                                                2.0f * e_norm / jerk_norm)));
  Vec3f delta{};
  for (std::size_t i = 0; i < 3; ++i) {
    const float direction = e_norm > 0.0f ? error[i] / e_norm : 0.0f;
    delta[i] = wanted * direction - accel[i];
  }
  const float d_norm = Norm(delta);
  const float shrink = d_norm > 0.0f ? std::min(1.0f, step / d_norm) : 1.0f;
  for (std::size_t i = 0; i < 3; ++i) accel[i] += delta[i] * shrink;

  const float n_norm = Norm(accel);
  const float clip = std::max(1.0f, n_norm);
  for (std::size_t i = 0; i < 3; ++i) {
    accel[i] /= clip;
    velocity[i] += accel[i] * dt;
  }
}

// 元の単位で使う包み。
//   accel_max: 各軸の加速度の上限 [m/s^2, m/s^2, rad/s^2] (正)
//   jerk_norm: J_n [1/s] (正)。各軸のジャークの上限は accel_max[i] * J_n
class VectorJerkLimitedFilter {
 public:
  // 値が正でなければ false を返し、設定を変えない。
  bool Configure(const Vec3f& accel_max, float jerk_norm) {
    for (float a : accel_max) {
      if (!(a > 0.0f)) return false;
    }
    if (!(jerk_norm > 0.0f)) return false;
    accel_max_ = accel_max;
    jerk_norm_ = jerk_norm;
    Reset();
    return true;
  }

  // 速度・加速度を 0 に戻す (止まっている所から始め直す)。
  void Reset() {
    velocity_n_ = Vec3f{};
    accel_n_ = Vec3f{};
  }

  // 1 周期 dt [s] 進める。dt が正でなければ何もしない。
  void Update(const Vec3f& target, float dt) {
    if (!(dt > 0.0f)) return;
    Vec3f target_n{};
    for (std::size_t i = 0; i < 3; ++i) target_n[i] = target[i] / accel_max_[i];
    VectorJerkStep(velocity_n_, accel_n_, target_n, jerk_norm_, dt);
  }

  // 今の速度 [m/s, m/s, rad/s]
  Vec3f velocity() const { return Scale(velocity_n_); }
  // 今の加速度 [m/s^2, m/s^2, rad/s^2]。フィードフォワードの参照に使える
  Vec3f accel() const { return Scale(accel_n_); }

 private:
  Vec3f Scale(const Vec3f& n) const {
    return {n[0] * accel_max_[0], n[1] * accel_max_[1], n[2] * accel_max_[2]};
  }

  Vec3f accel_max_{1.0f, 1.0f, 1.0f};
  float jerk_norm_ = 1.0f;
  Vec3f velocity_n_{};
  Vec3f accel_n_{};
};

}  // namespace tr_dokusute

#endif  // TR_DOKUSUTE__JERK_LIMITED_FILTER_HPP_
