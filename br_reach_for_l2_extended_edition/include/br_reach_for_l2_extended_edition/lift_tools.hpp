// 昇降の計算(ROSに依存しない)。gtest は test/test_lift_tools.cpp。
// br_reach_for_l2 から写したもの(中身は同じ)。直す時は両方をそろえる。
//
// 高さ[m]は、脚が縮みきった位置を0、伸びる向きを + とする。
// 角度[deg]は、ピニオン(= AKの出力軸。直結)の回転角。

#pragma once

#include <algorithm>
#include <cmath>

namespace lift_tools {

constexpr double kPi = 3.14159265358979323846;

// 高さ[m] → 角度[deg]。
// pitch_radius は基準ピッチ円の半径(モジュール × 歯数 ÷ 2)。転位歯車でも、1回転で
// ラックが進む距離は 2π × 基準ピッチ円の半径 で変わらないので、転位後の軸間の距離は使わない。
inline double heightToDeg(double height, double pitch_radius) {
    return height * 360.0 / (2.0 * kPi * pitch_radius);
}

// 角度[deg] → 高さ[m]
inline double degToHeight(double deg, double pitch_radius) {
    return deg * (2.0 * kPi * pitch_radius) / 360.0;
}

// 指令する高さを、速度と加速度の上限を守って少しずつ進める。
// AKの位置ループは目標へ一気に動くので、目標のほうをゆっくり動かすために使う。
class LiftProfile {
public:
    LiftProfile(double max_vel, double max_acc)
        : max_vel_(max_vel), max_acc_(max_acc) {}

    // 今の高さを height にして、止まった状態から始め直す
    void reset(double height) {
        height_ = height;
        vel_ = 0.0;
    }

    // 目標 target へ dt[s] 分だけ進める
    void moveTo(double target, double dt) {
        const double error = target - height_;
        const double dv = max_acc_ * dt;
        // 目標のすぐ近くでは目標にそろえる(行き過ぎを繰り返さないため)
        if (std::fabs(error) <= dv * dt && std::fabs(vel_) <= 2.0 * dv) {
            reset(target);
            return;
        }
        // 残りの距離で止まりきれる速さ(周期 dt ごとに動く分も含めた式)
        const double stoppable = dv * (-0.5 + std::sqrt(0.25 + 2.0 * std::fabs(error) / (dv * dt)));
        const double wanted = std::copysign(std::min(stoppable, max_vel_), error);
        advance(wanted, dt);
    }

    // 減速して止まる
    void stop(double dt) { advance(0.0, dt); }

    double height() const { return height_; } // [m]
    double velocity() const { return vel_; }  // [m/s]

private:
    void advance(double wanted_vel, double dt) {
        const double dv = max_acc_ * dt;
        vel_ += std::clamp(wanted_vel - vel_, -dv, dv);
        height_ += vel_ * dt;
    }

    double max_vel_;
    double max_acc_;
    double height_ = 0.0;
    double vel_ = 0.0;
};

} // namespace lift_tools
