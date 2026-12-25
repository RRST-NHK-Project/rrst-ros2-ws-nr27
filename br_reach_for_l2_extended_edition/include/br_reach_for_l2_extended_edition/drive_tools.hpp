// 推進(damiao)を動かしてよいかの判断と、速度のなまし(ROSに依存しない)。
// gtest は test/test_drive_tools.cpp。

#pragma once

#include <algorithm>
#include <cmath>

namespace drive_tools {

// スティック(-1〜1) → 速度[rad/s]。デッドゾーンの端で0から始まるように詰める
inline double stickToVelocity(double stick, double deadzone, double max_vel) {
    const double size = std::fabs(stick);
    if (size <= deadzone) {
        return 0.0;
    }
    const double scaled = std::min((size - deadzone) / (1.0 - deadzone), 1.0);
    return std::copysign(scaled * max_vel, stick);
}

struct DriveInput {
    bool l1 = false;        // L1を押しているか(joyの途絶も「離した」にして渡す)
    bool at_top = false;    // 上がりきって止まっているか
    bool lift_ok = false;   // 昇降に異常が無いか
    double stick_vel = 0.0; // スティックの速度[rad/s](デッドゾーンの内側は0)
    bool motor_ok = false;  // damiaoの返事が届いていて、故障していないか
    double motor_vel = 0.0; // 実際の速度[rad/s]
};

// 上がりきった時だけ動かし、それ以外は減速して止め、止まったら脱力する。
class DriveLogic {
public:
    // max_acc: 加速と減速[rad/s^2]、stop_vel: 止まったとみなす速度[rad/s]、
    // stop_time: 止まったと読めなくても脱力するまでの時間[s]
    DriveLogic(double max_acc, double stop_vel, double stop_time)
        : max_acc_(max_acc), stop_vel_(stop_vel), stop_time_(stop_time) {}

    void update(const DriveInput &in, double dt) {
        // 動かしている間の故障・返事の途絶は、ノードを起動し直すまで動かさない
        if (active_ && !in.motor_ok) {
            fault_ = true;
        }
        if (fault_) {
            disable();
            return;
        }

        const bool allowed = in.l1 && in.at_top && in.lift_ok;
        // 条件がそろった後に、スティックを一度真ん中へ戻すまで受け付けない。
        // (スティックを倒したまま上がりきった瞬間やL1を押した瞬間に、急に走り出さないため)
        if (!allowed) {
            armed_ = false;
        } else if (in.stick_vel == 0.0) {
            armed_ = true;
        }

        const double target = armed_ && in.motor_ok ? in.stick_vel : 0.0;
        if (target != 0.0) {
            active_ = true;
        }
        if (!active_) {
            return;
        }

        if (!in.lift_ok) {
            vel_ = 0.0; // 昇降の異常。なまさず、すぐ速度0にする
        } else {
            const double dv = max_acc_ * dt;
            vel_ += std::clamp(target - vel_, -dv, dv);
        }

        if (target == 0.0 && vel_ == 0.0) {
            stopping_time_ += dt;
            if (std::fabs(in.motor_vel) < stop_vel_ || stopping_time_ >= stop_time_) {
                disable();
            }
        } else {
            stopping_time_ = 0.0;
        }
    }

    bool armed() const { return armed_; }    // スティックの操作を受け付ける状態か
    bool active() const { return active_; }  // true = 速度の指令を送る、false = 脱力
    bool fault() const { return fault_; }    // 故障で止めたまま
    double velocity() const { return vel_; } // 指令する速度[rad/s]

private:
    void disable() {
        active_ = false;
        vel_ = 0.0;
        stopping_time_ = 0.0;
    }

    double max_acc_;
    double stop_vel_;
    double stop_time_;
    bool armed_ = false;
    bool active_ = false;
    bool fault_ = false;
    double vel_ = 0.0;
    double stopping_time_ = 0.0;
};

} // namespace drive_tools
