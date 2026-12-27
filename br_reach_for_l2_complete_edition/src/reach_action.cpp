/*
reach_action : 段差昇降の部品(1ユニットの動き)の中身。
  説明は include/br_reach_for_l2_complete_edition/reach_action.hpp

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/

#include <cmath>
#include <cstdio>

// 自作
#include "br_reach_for_l2_complete_edition/reach_action.hpp"

namespace reach_complete {

static constexpr double kMaxMotorDeg = 3200.0; // 位置の帰還の上限(±3276.7)より少し内側[deg]

double sec(Clock::time_point since) {
    return std::chrono::duration<double>(Clock::now() - since).count();
}

// ---------------------------------------------------------------------
// MotorHandle(damiao 1台分)
// ---------------------------------------------------------------------
MotorHandle::MotorHandle(rclcpp::Node &node, int number, const Params &p)
    : number_(number), p_(p) {
    const std::string prefix = "damiao/motor" + std::to_string(number);
    cmd_pub_ = node.create_publisher<std_msgs::msg::Float32MultiArray>(prefix + "/cmd", 10);
    // data = [位置, 速度, トルク, 状態, 帰還OK, 内部の位置]
    state_sub_ = node.create_subscription<std_msgs::msg::Float32MultiArray>(
        prefix + "/state", 10,
        [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
            if (msg->data.size() >= 6) {
                velocity_ = msg->data[1];
                state_ = static_cast<int>(msg->data[3]);
                feedback_ok_ = msg->data[4] > 0.5f;
                last_state_time_ = Clock::now();
            }
        });
}

// 今の指令を送る。タイマーから50回/秒で呼ぶ。
void MotorHandle::send() {
    std_msgs::msg::Float32MultiArray msg;
    msg.data = {cmd_[0], cmd_[1], cmd_[2]};
    cmd_pub_->publish(msg);
}

// ---------------------------------------------------------------------
// Reach1Unit(1ユニット分)
// ---------------------------------------------------------------------
Reach1Unit::Reach1Unit(rclcpp::Node &node, const Params &p, int index, Ros2CanCubemarsPacketController &ctrlPkt)
    : p_(p), index_(index), slot_(p.lift_slots[index]), ctrlPkt_(ctrlPkt), drive_(node, p.drive_motor_numbers[index], p),
      lift_sign_(p.lift_signs[index]), drive_sign_(p.drive_signs[index]) {}

// 原点を記録できるか。返事が届いていて、origin_still_sec の間止まっていればよい
std::string Reach1Unit::origin_waiting() {
    const double deg = ctrlPkt_.getPosition(slot_);
    const bool replied = sec(last_reply_time_) < p_.lift_rx_timeout_sec;
    if (!replied || std::abs(deg - still_deg_) > p_.origin_still_deg) {
        still_deg_ = deg;
        still_since_ = Clock::now();
    }
    if (!replied) {
        return "返事なし";
    }
    return sec(still_since_) < p_.origin_still_sec ? "止まるのを確認中" : "";
}

std::string Reach1Unit::define_0mm() {
    const int16_t error = ctrlPkt_.getError(slot_);
    if (error != Ros2CanCubemarsPacketController::ERR_NONE) {
        return name() + "のAKのエラー: " + Ros2CanCubemarsPacketController::errorText(error);
    }
    origin_deg_ = ctrlPkt_.getPosition(slot_);
    // 位置の指令と帰還は±約3276度まで。伸ばした先がそこを超えるなら動かさない
    if (std::abs(height_to_motor_deg(p_.lift_top_m)) > kMaxMotorDeg) {
        return name() + "の伸ばした先の角度が範囲を超えます。AKの電源を入れ直してください";
    }
    target_ = 0.0;
    return "";
}

// AKとのCANが切れても、マイコンは最後の値を送り続ける。返事の回数が増えた時だけ「届いた」とみなす
void Reach1Unit::update_reply(int16_t count) {
    if (count != reply_count_) {
        reply_count_ = count;
        last_reply_time_ = Clock::now();
    }
}

void Reach1Unit::set_height(double height) {
    target_ = height;
    ctrlPkt_.setPosition(slot_, height_to_motor_deg(height));
}

double Reach1Unit::height() const {
    return lift_sign_ * deg_to_height(ctrlPkt_.getPosition(slot_) - origin_deg_, p_.pitch_radius_m);
}

double Reach1Unit::height_to_motor_deg(double height) const {
    return origin_deg_ + lift_sign_ * height_to_deg(height, p_.pitch_radius_m);
}

std::string Reach1Unit::fault() const {
    const int16_t error = ctrlPkt_.getError(slot_);
    char b[160];
    if (sec(last_reply_time_) > p_.lift_rx_timeout_sec) {
        return name() + "のAKの返事が途絶えました";
    }
    if (error != Ros2CanCubemarsPacketController::ERR_NONE) {
        return name() + "のAKのエラー: " + Ros2CanCubemarsPacketController::errorText(error);
    }
    if (ctrlPkt_.getTemperature(slot_) > p_.temp_max_c) {
        std::snprintf(b, sizeof(b), "%sのAKの温度が高すぎます(%d℃)", name().c_str(), ctrlPkt_.getTemperature(slot_));
        return b;
    }
    if (std::abs(height_error()) > p_.height_error_max_m) {
        std::snprintf(b, sizeof(b), "%sの目標と実際の高さの差が大きすぎます(目標%.4fm 実際%.4fm)",
                      name().c_str(), target_, height());
        return b;
    }
    return "";
}

std::string Reach1Unit::lift_status() const {
    char b[96];
    std::snprintf(b, sizeof(b), "%d:%.4fm %.2fA %d℃", index_ + 1, height(), ctrlPkt_.getCurrent(slot_),
                  ctrlPkt_.getTemperature(slot_));
    return b;
}

// 状態: 0 = 脱力、1 = 有効。それ以外は故障か、止めたまま
std::string Reach1Unit::drive_fault() const {
    if (drive_.ready() && (drive_.state() == 0 || drive_.state() == 1)) {
        return "";
    }
    return name() + "(motor" + std::to_string(drive_.number()) + " 状態" + std::to_string(drive_.state()) +
           (drive_.ready() ? "" : " 返事なし") + ")";
}

} // namespace reach_complete
