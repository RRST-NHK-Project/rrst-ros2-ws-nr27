#pragma once
/*
reach_action : 段差昇降の部品(1ユニットの動き)。中身は src/reach_action.cpp
  MotorHandle : damiao 1台分の「リモコン」(指令を送る・状態を受け取る)
  Reach1Unit  : 1ユニット分(昇降の AK + 推進の damiao)。原点・昇降・推進・見張りの「見つける」まで。
                止める判断(4台とも止める)は、ノード本体(src/reach_300mm_complete_node.cpp)が行う。
  Params      : config/reach.yaml の値

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/

#include <array>
#include <chrono>
#include <string>

// ROS
#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/float32_multi_array.hpp>

// ライブラリ
#include "common/Ros2CanCubemarsPacketController.hpp"

// 自作
#include "br_reach_for_l2_complete_edition/reach_tools.hpp"

namespace reach_complete {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

// since から何秒たったか
double sec(Clock::time_point since);

// ---------------------------------------------------------------------
// config/reach.yaml の値(このノードのパラメータ)
// ---------------------------------------------------------------------
struct Params {
    // 4ユニットの並びと番号
    int lift_device_id = 0;
    std::array<int, kUnitCount> lift_slots{};
    std::array<int, kUnitCount> drive_motor_numbers{};
    std::array<double, kUnitCount> lift_signs{};
    std::array<double, kUnitCount> drive_signs{};

    // 昇降
    double lift_m = 0.0;
    double lift_offset_m = 0.0;
    double lift_min_m = 0.0;
    double pitch_radius_m = 0.0;
    double lift_max_mps = 0.0;
    double lift_accel_mps2 = 0.0;

    // 推進
    double drive_max_radps = 0.0;
    double drive_accel_radps2 = 0.0;
    double drive_stop_radps = 0.0;
    double drive_stop_sec = 0.0;
    double pose_tol_m = 0.0;

    // PS4の入力
    double l2_deadzone = 0.0;
    double joy_timeout_sec = 0.0;

    // 見張り
    double lift_rx_timeout_sec = 0.0;
    double drive_rx_timeout_sec = 0.0;
    double height_error_max_m = 0.0;
    double level_error_max_m = 0.0;
    int temp_max_c = 0;

    // 原点
    int reply_count_slot = 0;
    double origin_still_sec = 0.0;
    double origin_still_deg = 0.0;

    // 周期とログ
    double period_sec = 0.0;
    double status_log_period_sec = 0.0;

    // 計算する値
    double lift_top_m = 0.0; // 伸ばした時の高さ = lift_m + lift_offset_m
};

// ---------------------------------------------------------------------
// damiao 1台分の「リモコン」。damiao/motorN/cmd に指令を送り、
// damiao/motorN/state から今の状態を受け取る。
// ---------------------------------------------------------------------
class MotorHandle {
public:
    MotorHandle(rclcpp::Node &node, int number, const Params &p);

    // ---- 指令を決める(実際に送るのは send()) ----
    void set_velocity(double radps) { cmd_ = {0.0f, static_cast<float>(radps), 0.0f}; }
    void set_disable() { cmd_ = {-1.0f, 0.0f, 0.0f}; }

    // 今の指令を送る。タイマーから50回/秒で呼ぶ。
    void send();

    // ---- 今の状態 ----
    double velocity() const { return velocity_; } // 速度[rad/s]
    int state() const { return state_; }          // 0=脱力 1=有効 それ以外=故障(15=止めたまま)
    int number() const { return number_; }
    // モータから返事が届いているか(drive_rx_timeout_sec 以内に届いていて、帰還OK)
    bool ready() const { return feedback_ok_ && sec(last_state_time_) < p_.drive_rx_timeout_sec; }

private:
    int number_;
    const Params &p_;
    std::array<float, 3> cmd_{-1.0f, 0.0f, 0.0f}; // 最初は脱力
    double velocity_{0.0};
    int state_{0};
    bool feedback_ok_{false};
    Clock::time_point last_state_time_{};
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr cmd_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr state_sub_;
};

// ---------------------------------------------------------------------
// 1ユニット分(昇降の AK + 推進の damiao)。動きは br_reach_for_l2_extended_edition と同じ。
// 止める判断(emergency_stop)はノード本体が行い、ここは「何が起きたか」を返すだけにする。
// AK は1枚の基板に4台つながるので、送受信の配列(ctrlPkt)はノード本体が持ち、自分の番号の所だけを使う。
// ---------------------------------------------------------------------
class Reach1Unit {
public:
    Reach1Unit(rclcpp::Node &node, const Params &p, int index, Ros2CanCubemarsPacketController &ctrlPkt);

    std::string name() const { return "ユニット" + std::to_string(index_ + 1); }
    bool is_front() const { return index_ < kFrontUnitCount; }
    int lift_slot() const { return slot_; }

    // ===================================================================
    // 原点
    // ===================================================================
    // 原点を記録できるか。まだなら理由を返す(返事なし・動いている)
    std::string origin_waiting();

    // 今の位置を 0 m として記録する。記録できないなら説明を返す(なければ空)
    std::string define_0mm();

    // ===================================================================
    // 昇降(AK)
    // ===================================================================
    // AKの返事の回数を受け取る。前と違えば、返事が届いている
    void update_reply(int16_t count);

    void set_height(double height); // 目標の高さ[m]。原点を記録した後だけ使う
    void hold_here() { set_height(height()); }
    void stop_lift() { ctrlPkt_.stop(slot_); } // 速度0(原点を記録する前)

    double height() const;                                     // 実際の高さ[m]
    double height_error() const { return target_ - height(); } // 目標 − 実際[m]

    // エラー・返事の途絶・温度・高さの差。止めるべきなら説明を返す(なければ空)
    std::string fault() const;

    std::string lift_status() const;

    // ===================================================================
    // 推進(damiao)
    // ===================================================================
    void set_drive(double radps) { drive_.set_velocity(drive_sign_ * radps); } // 前進が +
    void disable_drive() { drive_.set_disable(); }
    void send_drive() { drive_.send(); }
    double drive_velocity() const { return drive_sign_ * drive_.velocity(); } // 前進が + [rad/s]

    // 故障・返事の途絶なら説明を返す(なければ空)
    std::string drive_fault() const;

private:
    double height_to_motor_deg(double height) const;

    const Params &p_;
    int index_;
    int slot_;
    Ros2CanCubemarsPacketController &ctrlPkt_;
    MotorHandle drive_;
    double lift_sign_;
    double drive_sign_;

    double target_{0.0};     // 目標の高さ[m]
    double origin_deg_{0.0}; // 0 m の時のモータの角度[deg]
    double still_deg_{0.0};
    Clock::time_point still_since_{};
    int16_t reply_count_{0};
    Clock::time_point last_reply_time_{};
};

} // namespace reach_complete
