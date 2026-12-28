/*
infinite_tools : 独ステ4輪の、ROS に依存しない計算(説明は include/br_swervedrive_extended_edition/infinite_tools.hpp)

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/
#include "br_swervedrive_extended_edition/infinite_tools.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "br_swervedrive_extended_edition/zakinema.h"

namespace infinite_drive {

ChassisCmd stick_to_chassis(double heading, double trans, double rot,
                            double max_mps, double max_radps) {
  ChassisCmd c;
  // heading は右が +(時計回り)。ROS の y は左が + なので符号を変える
  c.vx = trans * max_mps * std::cos(heading);
  c.vy = -trans * max_mps * std::sin(heading);
  // 右に倒すと時計回り = ROS の回転では −
  c.omega = -rot * max_radps;
  return c;
}

Motion decide_motion(bool stick_on, bool r2_on, bool rot_on, double r2,
                     double rot) {
  Motion m;
  m.steer = stick_on || r2_on || rot_on;
  if (rot_on) {
    // 回転の速さは右スティック、進む速さは R2。向きは2つの合成で決まるので、ここで混ぜておく
    m.trans = (stick_on && r2_on) ? r2 : 0.0;
    m.rot = rot;
    m.scale = 1.0;
  } else {
    // 向きだけ先に決められるように、進む量は1のまま、速さは後で掛ける
    m.scale = r2_on ? r2 : 0.0;
  }
  return m;
}

WheelTargets inverse_kinematics(const ChassisCmd &cmd, double wheelbase_m,
                                double track_m, double min_speed) {
  // zakinema の並び(0=左前 1=右前 2=左後 3=右後)は、このパッケージの輪1〜輪4 と同じ
  const std::array<WheelCmd, 4> ik =
      SwerveDrive_IK(cmd.vx, cmd.vy, cmd.omega, wheelbase_m, track_m);
  WheelTargets out;
  for (int i = 0; i < kWheelCount; ++i) {
    out[i].speed = ik[i].speed;
    out[i].valid = out[i].speed >= min_speed;
    // zakinema の向きは左が +(ROS の決まり)。このパッケージの車輪の向きは右が + なので符号を変える
    out[i].heading = out[i].valid ? -ik[i].angle : 0.0;
    if (!out[i].valid) {
      out[i].speed = 0.0;
    }
  }
  return out;
}

double normalize_speeds(WheelTargets &targets, double max_speed) {
  double top = 0.0;
  for (const auto &t : targets) {
    top = std::max(top, t.speed);
  }
  if (max_speed <= 0.0 || top <= max_speed) {
    return 1.0;
  }
  const double scale = max_speed / top;
  for (auto &t : targets) {
    t.speed *= scale;
  }
  return scale;
}

TurnResult decide_turn(double cur, bool reversed, double heading,
                       double threshold) {
  TurnResult r;
  const double travel = cur + (reversed ? M_PI : 0.0);  // 今の進む向き
  double d = std::remainder(heading - travel, 2.0 * M_PI);
  r.request = d;
  r.reversed = reversed;
  if (std::abs(d) > threshold) {
    r.reversed = !reversed;
    r.flipped = true;
    d = std::remainder(d + M_PI,
                       2.0 * M_PI);  // 逆転した後の、進む向きからのずれ
  }
  r.target = cur + d;
  return r;
}

double limit_for_coupling(double drive_target, double coupling, double limit) {
  return std::clamp(drive_target, -limit - coupling, limit - coupling);
}

EdgeSeq decode_edge_seq(int raw) {
  EdgeSeq e;
  if (raw <= 0) {
    return e;
  }
  e.count = raw & 0x3FFF;
  e.on = (raw & 0x4000) != 0;
  e.valid = e.count != 0;
  return e;
}

double unwrap_near(double ref_unwrapped, double ref_raw, double raw,
                   double wrap) {
  return ref_unwrapped + std::remainder(raw - ref_raw, 2.0 * wrap);
}

double ramp(double current, double target, double step) {
  if (target > current + step) {
    return current + step;
  }
  if (target < current - step) {
    return current - step;
  }
  return target;
}

ChassisCmd scaled(const ChassisCmd &c, double k) {
  return {c.vx * k, c.vy * k, c.omega * k};
}

bool JerkLimitedChassis::configure(double accel, double alpha,
                                   double jerk_norm) {
  if (!(accel > 0.0 && alpha > 0.0 && jerk_norm > 0.0)) {
    return false;
  }
  accel_ = accel;
  alpha_ = alpha;
  jerk_norm_ = jerk_norm;
  reset();
  return true;
}

double JerkLimitedChassis::norm(const ChassisCmd &c) const {
  return std::sqrt(c.vx * c.vx / (accel_ * accel_) +
                   c.vy * c.vy / (accel_ * accel_) +
                   c.omega * c.omega / (alpha_ * alpha_));
}

void JerkLimitedChassis::cap(const ChassisCmd &limit) {
  const double n = norm(v_);
  const double lim = norm(limit);
  if (n > lim) {
    v_ = scaled(v_, n > 0.0 ? lim / n : 0.0);
    a_ = {};
  }
}

// 正規化した空間で計算する(TR の VectorJerkStep と同じ手順)
ChassisCmd JerkLimitedChassis::step(const ChassisCmd &target, double dt) {
  if (!(dt > 0.0)) {
    return v_;
  }
  const std::array<double, 3> s{accel_, accel_, alpha_};
  std::array<double, 3> v{v_.vx / s[0], v_.vy / s[1], v_.omega / s[2]};
  std::array<double, 3> a{a_.vx / s[0], a_.vy / s[1], a_.omega / s[2]};
  const std::array<double, 3> g{target.vx / s[0], target.vy / s[1],
                                target.omega / s[2]};
  auto n3 = [](const std::array<double, 3> &x) {
    return std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
  };
  std::array<double, 3> e{g[0] - v[0], g[1] - v[1], g[2] - v[2]};
  const double en = n3(e);
  const double jstep = jerk_norm_ * dt;  // 1周期で変えてよい加速度

  // 目標の近くでは速度と加速度を目標にそろえる(行き過ぎを繰り返さないため)
  if (en < jstep * dt && n3(a) < jstep) {
    v_ = target;
    a_ = {};
    return v_;
  }
  // 今の差にちょうど間に合って止まれる加速度の大きさ(1周期の遅れを入れた形)
  const double want = std::min(
      1.0, jerk_norm_ *
               (-dt / 2.0 + std::sqrt(dt * dt / 4.0 + 2.0 * en / jerk_norm_)));
  std::array<double, 3> d{};
  for (int i = 0; i < 3; ++i) {
    d[i] = want * (en > 0.0 ? e[i] / en : 0.0) - a[i];
  }
  const double dn = n3(d);
  const double shrink = dn > 0.0 ? std::min(1.0, jstep / dn)
                                 : 1.0;  // 加速度の変化を jerk_norm × dt 以下に
  for (int i = 0; i < 3; ++i) {
    a[i] += d[i] * shrink;
  }
  const double clip = std::max(1.0, n3(a));  // 加速度を |a| <= 1 の球に収める
  for (int i = 0; i < 3; ++i) {
    a[i] /= clip;
    v[i] += a[i] * dt;
  }
  v_ = {v[0] * s[0], v[1] * s[1], v[2] * s[2]};
  a_ = {a[0] * s[0], a[1] * s[1], a[2] * s[2]};
  return v_;
}

std::array<WheelPos, kWheelCount> wheel_positions(double wheelbase_m,
                                                  double track_m) {
  const double x = wheelbase_m / 2.0;
  const double y = track_m / 2.0;
  return {{{x, y}, {x, -y}, {-x, y}, {-x, -y}}};
}

double heading_rate(const ChassisCmd &v, const ChassisCmd &a, const WheelPos &w,
                    double min_speed) {
  const double vx = v.vx - v.omega * w.y;
  const double vy = v.vy + v.omega * w.x;
  const double ax = a.vx - a.omega * w.y;
  const double ay = a.vy + a.omega * w.x;
  const double s2 = vx * vx + vy * vy;
  if (s2 < min_speed * min_speed || s2 <= 0.0) {
    return 0.0;
  }
  return -(vx * ay - vy * ax) / s2;
}

double fight_ratio(const std::array<double, kWheelCount> &heading,
                   const std::array<double, kWheelCount> &force,
                   double wheelbase_m, double track_m, double min_force) {
  double fn2 = 0.0;
  for (double f : force) {
    fn2 += f * f;
  }
  if (fn2 < min_force * min_force) {
    return -1.0;
  }
  // B(3×4): 輪 i の列 = 力 1 N が機体に効く [Fx, Fy, Mz]。向きは ROS の決まり(左が +)に直す
  const auto pos = wheel_positions(wheelbase_m, track_m);
  std::array<std::array<double, kWheelCount>, 3> B{};
  for (int i = 0; i < kWheelCount; ++i) {
    const double c = std::cos(-heading[i]);
    const double s = std::sin(-heading[i]);
    B[0][i] = c;
    B[1][i] = s;
    B[2][i] = pos[i].x * s - pos[i].y * c;
  }
  // 機体を動かす成分 = Bᵀ (B Bᵀ)⁻¹ B F(B の行の空間への射影)。4輪が平行だと B Bᵀ
  //   が特異になるので、少しだけ足して解く
  double G[3][3] = {};
  double bf[3] = {};
  double tr = 0.0;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      for (int i = 0; i < kWheelCount; ++i) {
        G[r][c] += B[r][i] * B[c][i];
      }
    }
    for (int i = 0; i < kWheelCount; ++i) {
      bf[r] += B[r][i] * force[i];
    }
    tr += G[r][r];
  }
  const double eps = 1e-9 * tr + 1e-12;
  for (int r = 0; r < 3; ++r) {
    G[r][r] += eps;
  }
  const double det = G[0][0] * (G[1][1] * G[2][2] - G[1][2] * G[2][1]) -
                     G[0][1] * (G[1][0] * G[2][2] - G[1][2] * G[2][0]) +
                     G[0][2] * (G[1][0] * G[2][1] - G[1][1] * G[2][0]);
  double inv[3][3];
  inv[0][0] = (G[1][1] * G[2][2] - G[1][2] * G[2][1]) / det;
  inv[0][1] = (G[0][2] * G[2][1] - G[0][1] * G[2][2]) / det;
  inv[0][2] = (G[0][1] * G[1][2] - G[0][2] * G[1][1]) / det;
  inv[1][0] = (G[1][2] * G[2][0] - G[1][0] * G[2][2]) / det;
  inv[1][1] = (G[0][0] * G[2][2] - G[0][2] * G[2][0]) / det;
  inv[1][2] = (G[0][2] * G[1][0] - G[0][0] * G[1][2]) / det;
  inv[2][0] = (G[1][0] * G[2][1] - G[1][1] * G[2][0]) / det;
  inv[2][1] = (G[0][1] * G[2][0] - G[0][0] * G[2][1]) / det;
  inv[2][2] = (G[0][0] * G[1][1] - G[0][1] * G[1][0]) / det;
  double z[3] = {};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      z[r] += inv[r][c] * bf[c];
    }
  }
  double fight2 = 0.0;
  for (int i = 0; i < kWheelCount; ++i) {
    const double eff = B[0][i] * z[0] + B[1][i] * z[1] + B[2][i] * z[2];
    fight2 += (force[i] - eff) * (force[i] - eff);
  }
  return std::sqrt(fight2 / fn2);
}

double align_scale(double max_err, double tol, bool use_cos) {
  if (!use_cos) {
    return max_err < tol ? 1.0 : 0.0;
  }
  return max_err < M_PI / 2.0 ? std::cos(max_err) : 0.0;
}

WheelTarget module_to_wheel(double delta, double s, double min_speed) {
  WheelTarget t;
  double heading = -delta;
  double speed = s;
  if (speed < 0.0) {
    heading += M_PI;
    speed = -speed;
  }
  t.heading = std::remainder(heading, 2.0 * M_PI);
  t.speed = speed;
  t.valid = speed >= min_speed && std::isfinite(heading);
  return t;
}

double heading_from_delta(double delta) {
  return std::remainder(-delta, 2.0 * M_PI);
}

double heading_to_delta(double heading) {
  return std::remainder(-heading, 2.0 * M_PI);
}

}  // namespace infinite_drive
