/*
reach_300mm_complete_node : BRの段差昇降(L2)4ユニットをPS4で動かすノード(ノード名・実行ファイル名は reach_300mm_complete)
  このファイルはノード本体(入力・4ユニットの足並み・止める判断)。1ユニットの動き(原点・昇降・推進・見張り)は
  部品 src/reach_action.cpp(Reach1Unit)、脚の順番と推進の判断は src/reach_tools.cpp にある。
  1ユニット = 昇降 AK(位置制御。ラック・アンド・ピニオン)+ 推進 damiao S2325(速度制御)。
  ユニット1=左前 2=右前 3=左後 4=右後。1ユニットの動きは br_reach_for_l2_extended_edition で確かめたものと同じ。
  値はすべて config/reach.yaml(このノードのパラメータ)。

■ 使い方(ros2can を先に起動しておく)
  ros2 launch br_reach_for_l2_complete_edition reach_300mm_complete.launch.py
    → damiao_driver_node(211)・joy_node・reach_300mm_complete をまとめて起動する
  必ず、4本とも縮みきった状態で起動する(その位置が 0 m になる)。モータの電源を入れ直した時も同じ。

■ 操作
  L1を押している間だけ動く。○・十字キーは1回押せば、L1を離すまで動き続ける
  ○     : 押した回数で、脚を順番に動かす
    0回 : 4本とも下がったまま
    1回 : 4本とも伸ばす(lift_m + lift_offset_m まで)
    2回 : 前の2本を縮める
    3回 : 後ろの2本を縮める(4本とも下がった状態に戻る。次の○は1回目と同じ)
    ・動いている途中に押しても、回数は進まない(連打で順番を飛ばさないため)
    ・途中でL1を離して止めた時は、次の○で同じ動きの続きをする
  UP    : やり直し。4本とも伸ばし直す(1回目に戻る)
  DOWN  : やめる。4本そろえて縮める(0回に戻る。前後の高さが同じ時だけ)
  L2    : 推進(前進だけ)。押し込むほど速い(最大 drive_max_radps)
    ・4本とも伸ばしきって止まっている時は4輪、前を縮めきった後は後ろの2輪だけで進む
    ・脚が止まった後に、一度離してから押す(押したままでは走り出さない)
    ・離すと減速して止まり、そのあと脱力する。止まるまでは脚の操作を受け付けない
  L1を離す: 脚は減速して止まり、その場で保持する。推進は減速して止まる

■ 登る順番
  ○ → L2(前輪が段の上に来るまで)→ ○ → L2(後輪が段の上に来るまで)→ ○
  ※前が段の上に乗っているかは、このノードには分からない。乗る前に2回目の○を押すと機体が前に倒れる。
    必ず人が見て確かめる。間違えたら、すぐL1を離し、UPで伸ばし直す(後ろ → 前の順に伸びる)。

■ 4ユニットへの広げ方
  ・前の2本・後ろの2本は、それぞれ1つの目標の高さで動かす(LegSequence)。倒れる順番は受け付けない
  ・推進は使う輪に同じ速さを送る。どれか1輪でも故障・返事の途絶なら、4輪とも止める

■ 安全のための決まり
  ・昇降: どれか1台でもエラー・温度・返事の途絶・目標と実際の高さの差、または4台の間のずれが上限を超えたら、
    4台とも今の高さで止め、推進も止める。脱力すると機体が落ちるので、ノードは終えずに保持し続ける
    (起動し直すまで動かさない)
  ・返事の途絶は、ファーム(soki_ak_210)が入れる返事の回数で見つける
  ・推進だけの異常では、推進だけを起動し直すまで止める(脚は使える)
  ・PS4 の途絶(joy_timeout_sec)・/joy の送り手が2つ以上なら、L1を離したのと同じ
  ・終わる時・Ctrl+C の時は、AK に速度0、damiao に脱力を送る

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

// ROS
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include <std_msgs/msg/int16_multi_array.hpp>

// 自作
#include "br_reach_for_l2_complete_edition/reach_action.hpp" // 部品(1ユニット分: Reach1Unit・MotorHandle)と Params
#include "br_reach_for_l2_complete_edition/reach_tools.hpp"  // 計算と判断(脚の順番・推進)

// 以下マイコンに合わせて設定
// DEVICE_ID・モータの番号・向き・速さ・見張りのしきい値などの値は、すべて config/reach.yaml にある。

namespace reach_complete {

// ---------------------------------------------------------------------
// ノード本体
// ---------------------------------------------------------------------
class Reach300mmComplete : public rclcpp::Node {
public:
    Reach300mmComplete()
        : Node("reach_300mm_complete") {
        load_params(); // 値が足りない・範囲の外なら例外で止まる
        legs_ = std::make_unique<LegSequence>(p_.lift_max_mps, p_.lift_accel_mps2, p_.lift_top_m, p_.lift_min_m);
        drive_ = std::make_unique<DriveLogic>(p_.drive_accel_radps2, p_.drive_stop_radps, p_.drive_stop_sec);

        // 4ユニット(damiao の送受信は Reach1Unit の中)
        for (int i = 0; i < kUnitCount; ++i) {
            units_.push_back(std::make_unique<Reach1Unit>(*this, p_, i, ctrlPkt_));
        }

        // joyノードのSubscribe
        joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "joy", 10,
            std::bind(&Reach300mmComplete::ps4_listener_callback, this, std::placeholders::_1));

        // ros2canへpublish・ros2canからSubscribe(AK。4台とも1枚の ESP32)
        publisher_ = this->create_publisher<std_msgs::msg::Int16MultiArray>(
            "serial_tx_" + std::to_string(p_.lift_device_id), 10);
        sensor_sub_ = this->create_subscription<std_msgs::msg::Int16MultiArray>(
            "serial_rx_" + std::to_string(p_.lift_device_id), 10,
            std::bind(&Reach300mmComplete::sensor_callback, this, std::placeholders::_1));

        // timer_callbackを呼び出すタイマーを作成(period_sec ごと。既定 50回/秒)
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(p_.period_sec)),
            std::bind(&Reach300mmComplete::publisher_timer_callback, this));

        // Ctrl+Cで止めた時も、通信が切れる前に必ず停止を送る
        shutdown_cb_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
            [this]() { send_stop_on_shutdown(); });
        RCLCPP_INFO(get_logger(), "reach_300mm_complete を開始します。AK 4台から返事が届くのを待っています"
                                  "(4本とも縮みきった状態にしておく)…");
    }

    ~Reach300mmComplete() override {
        get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_cb_);
    }

private:
    enum class State { kWaitOrigin, // 原点を記録するまで。AKには速度0を送る
                       kReady,      // 操作できる
                       kFault };    // 異常。保持したまま、起動し直すまで動かさない

    // ===================================================================
    // config/reach.yaml の値を読む
    // ===================================================================
    template <typename T>
    std::array<T, kUnitCount> declare_array(const std::string &name) {
        std::vector<T> v;
        if constexpr (std::is_same_v<T, int>) {
            const auto raw = declare_parameter<std::vector<int64_t>>(name, std::vector<int64_t>{});
            v.assign(raw.begin(), raw.end());
        } else {
            v = declare_parameter<std::vector<double>>(name, std::vector<double>{});
        }
        if (v.size() != static_cast<size_t>(kUnitCount)) {
            throw std::runtime_error(name + " は4つ(ユニット1〜4)書いてください(今は" + std::to_string(v.size()) +
                                     "つ。config/reach.yaml を --params-file で渡しているか確認)");
        }
        std::array<T, kUnitCount> a{};
        std::copy(v.begin(), v.end(), a.begin());
        return a;
    }
    double dp(const std::string &name, double def) { return declare_parameter<double>(name, def); }

    void load_params() {
        p_.lift_device_id = declare_parameter<int>("lift_device_id", 210);
        p_.lift_slots = declare_array<int>("lift_slots");
        p_.drive_motor_numbers = declare_array<int>("drive_motor_numbers");
        p_.lift_signs = declare_array<double>("lift_signs");
        p_.drive_signs = declare_array<double>("drive_signs");

        p_.lift_m = dp("lift_m", 0.300);
        p_.lift_offset_m = dp("lift_offset_m", 0.0);
        p_.lift_min_m = dp("lift_min_m", 0.002);
        p_.pitch_radius_m = dp("pitch_radius_m", 0.012);
        p_.lift_max_mps = dp("lift_max_mps", 0.030);
        p_.lift_accel_mps2 = dp("lift_accel_mps2", 0.060);

        p_.drive_max_radps = dp("drive_max_radps", 5.0);
        p_.drive_accel_radps2 = dp("drive_accel_radps2", 10.0);
        p_.drive_stop_radps = dp("drive_stop_radps", 0.5);
        p_.drive_stop_sec = dp("drive_stop_sec", 0.5);
        p_.pose_tol_m = dp("pose_tol_m", 0.005);

        p_.l2_deadzone = dp("l2_deadzone", 0.1);
        p_.joy_timeout_sec = dp("joy_timeout_sec", 0.5);

        p_.lift_rx_timeout_sec = dp("lift_rx_timeout_sec", 0.2);
        p_.drive_rx_timeout_sec = dp("drive_rx_timeout_sec", 0.3);
        p_.height_error_max_m = dp("height_error_max_m", 0.010);
        p_.level_error_max_m = dp("level_error_max_m", 0.006);
        p_.temp_max_c = declare_parameter<int>("temp_max_c", 70);

        p_.reply_count_slot = declare_parameter<int>("reply_count_slot", 20);
        p_.origin_still_sec = dp("origin_still_sec", 0.5);
        p_.origin_still_deg = dp("origin_still_deg", 0.5);

        p_.period_sec = dp("period_sec", 0.02);
        p_.status_log_period_sec = dp("status_log_period_sec", 0.5);

        // 計算する値
        p_.lift_top_m = p_.lift_m + p_.lift_offset_m;

        // 範囲の確認(打ち間違いで見張りが外れたり、上限を超えたりしないように、外れていたら起動しない)
        auto require = [](bool ok, const std::string &what) {
            if (!ok) {
                throw std::runtime_error("config/reach.yaml の値が範囲の外です: " + what);
            }
        };
        for (int i = 0; i < kUnitCount; ++i) {
            require(std::abs(p_.lift_signs[i]) == 1.0 && std::abs(p_.drive_signs[i]) == 1.0,
                    "ユニット" + std::to_string(i + 1) + "の向きが未確認です。機体に付ける前に1台ずつ確かめて、"
                                                         "lift_signs・drive_signs を 1.0 か -1.0 にしてください");
            require(p_.lift_slots[i] >= 0 && p_.lift_slots[i] < kUnitCount, "lift_slots は 0〜3");
            require(p_.drive_motor_numbers[i] > 0, "drive_motor_numbers は 1 以上");
        }
        require(std::set<int>(p_.lift_slots.begin(), p_.lift_slots.end()).size() == kUnitCount &&
                    std::set<int>(p_.drive_motor_numbers.begin(), p_.drive_motor_numbers.end()).size() == kUnitCount,
                "lift_slots・drive_motor_numbers は4つとも別の番号");
        require(p_.lift_min_m >= 0.0 && p_.lift_min_m < p_.lift_top_m && p_.lift_top_m <= 0.35,
                "伸ばした時の高さ(lift_m + lift_offset_m)は lift_min_m より大きく、0.35 まで【仮】");
        require(p_.pitch_radius_m > 0.0 && p_.lift_max_mps > 0.0 && p_.lift_accel_mps2 > 0.0,
                "pitch_radius_m・lift_max_mps・lift_accel_mps2 は正の値");
        require(p_.drive_max_radps > 0.0 && p_.drive_max_radps <= 45.6 && p_.drive_accel_radps2 > 0.0,
                "drive_max_radps は 0〜45.6(ファームと damiao_driver_node の上限)、drive_accel_radps2 は正の値");
        require(p_.drive_stop_radps > 0.0 && p_.drive_stop_sec > 0.0 && p_.pose_tol_m > 0.0,
                "drive_stop_radps・drive_stop_sec・pose_tol_m は正の値");
        require(p_.l2_deadzone > 0.0 && p_.l2_deadzone < 1.0, "l2_deadzone は 0〜1");
        require(p_.joy_timeout_sec > 0.0 && p_.joy_timeout_sec <= 1.0, "joy_timeout_sec は 0〜1 秒");
        require(p_.lift_rx_timeout_sec > 0.0 && p_.drive_rx_timeout_sec > 0.0 && p_.drive_rx_timeout_sec <= 1.0,
                "lift_rx_timeout_sec は正の値、drive_rx_timeout_sec は 0〜1 秒");
        require(p_.height_error_max_m > 0.0 && p_.height_error_max_m <= 0.03 && p_.level_error_max_m > 0.0 &&
                    p_.level_error_max_m <= 0.03,
                "height_error_max_m・level_error_max_m は 0〜0.03【仮】");
        require(p_.lift_max_mps * p_.lift_rx_timeout_sec < p_.height_error_max_m,
                "lift_max_mps × lift_rx_timeout_sec は height_error_max_m より小さく(途絶の間に目標が進みすぎるため)");
        require(p_.temp_max_c > 0 && p_.temp_max_c <= 100, "temp_max_c は 0〜100");
        require(p_.reply_count_slot >= 0 &&
                    p_.reply_count_slot + kUnitCount <= static_cast<int>(Ros2CanCubemarsPacketController::DATA_SIZE),
                "reply_count_slot は 0〜20");
        require(p_.origin_still_sec > 0.0 && p_.origin_still_deg > 0.0, "origin_still_sec・origin_still_deg は正の値");
        require(p_.period_sec > 0.0 && p_.period_sec <= 0.1, "period_sec は 0〜0.1 秒(damiao_driver_node は0.5秒で脱力)");
    }

    // ===================================================================
    // PS4の入力を受け取る(ここでは値をしまうだけ。指令は publisher_timer_callback() で送る)
    // ===================================================================
    void ps4_listener_callback(const sensor_msgs::msg::Joy::SharedPtr msg) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (msg->axes.size() < 8 || msg->buttons.size() < 13) {
            return; // 想定と違うコントローラ
        }

        // コントローラーの入力を取得、使わない入力はコメントアウト推奨
        // float LS_X = -1 * msg->axes[0];
        // float LS_Y = msg->axes[1];
        // float RS_X = -1 * msg->axes[3];
        // float RS_Y = msg->axes[4];

        // bool CROSS = msg->buttons[0];
        bool CIRCLE = msg->buttons[1]; // 脚を順番に動かす
        // bool TRIANGLE = msg->buttons[2];
        // bool SQUARE = msg->buttons[3];

        // bool LEFT = msg->axes[6] == 1.0;
        // bool RIGHT = msg->axes[6] == -1.0;
        bool UP = msg->axes[7] == 1.0;    // やり直し(4本とも伸ばす)
        bool DOWN = msg->axes[7] == -1.0; // やめる(4本とも縮める)

        bool L1 = msg->buttons[4]; // 押している間だけ動く
        // bool R1 = msg->buttons[5];

        float L2_DIGITAL = (-1 * msg->axes[2] + 1) / 2; // 推進(0 = 離す、1 = 押しきる)
        // float R2_DIGITAL = (-1 * msg->axes[5] + 1) / 2;

        // bool L2 = msg->buttons[6];
        // bool R2 = msg->buttons[7];

        // bool SHARE = msg->buttons[8];
        // bool OPTION = msg->buttons[9];
        // bool PS = msg->buttons[10];

        // bool L3 = msg->buttons[11];
        // bool R3 = msg->buttons[12];

        // 以降、入力を使った処理(ここでは値をしまうだけ)
        // 押した瞬間だけ受け付ける。同時に押した時は、やり直し・やめるを優先する
        if (!L1) {
            command_ = Command::kHold;
        } else if (UP && !up_prev_) {
            command_ = Command::kUp;
        } else if (DOWN && !down_prev_) {
            command_ = Command::kAllDown;
        } else if (CIRCLE && !circle_prev_ && !UP && !DOWN) {
            command_ = legs_->next(); // 動いている途中なら、今と同じ操作が返る
        }
        circle_prev_ = CIRCLE;
        up_prev_ = UP;
        down_prev_ = DOWN;
        // L2は離すと+1、押し込むと-1。起動直後は0のまま届くことがあり、そのままだと
        // 半分押した扱いになるので、一度「離した(+1)」を受け取るまでは0として扱う。
        if (msg->axes[2] > 0.99f) {
            l2_seen_released_ = true;
        }
        l2_ = l2_seen_released_ ? L2_DIGITAL : 0.0;
        l1_ = L1;
        last_joy_time_ = Clock::now();
        // 入力の処理ここまで
    }

    // ===================================================================
    // AKの帰還を受け取る
    // ===================================================================
    void sensor_callback(const std_msgs::msg::Int16MultiArray::SharedPtr msg) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (msg->data.size() < Ros2CanCubemarsPacketController::DATA_SIZE) {
            return;
        }
        ctrlPkt_.updateRx(msg->data);
        for (auto &u : units_) {
            u->update_reply(msg->data[p_.reply_count_slot + u->lift_slot()]);
        }
    }

    // ===================================================================
    // 原点(4台とも返事が届き、止まっていたら、今の位置を 0 m として記録する)
    // ===================================================================
    void define_0mm() {
        std::string waiting;
        for (auto &u : units_) {
            const std::string w = u->origin_waiting();
            if (!w.empty()) {
                waiting += " " + u->name() + "(" + w + ")";
            }
        }
        if (!waiting.empty()) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "原点を記録するのを待っています:%s(4台とも返事なしなら、ros2can の起動と、"
                                 "ファームが soki_ak_210 かも確認)",
                                 waiting.c_str());
            return;
        }
        for (auto &u : units_) {
            const std::string f = u->define_0mm();
            if (!f.empty()) {
                emergency_stop(f);
                return;
            }
        }
        legs_->reset(0.0);
        origin_recorded_ = true;
        state_ = State::kReady;
        RCLCPP_INFO(get_logger(), "原点を記録しました(今の位置 = 0 m)。L1を押している間だけ動きます");
    }

    // ===================================================================
    // 見張り(どれか1台でも異常なら4台とも止める)
    // ===================================================================
    void check_action() {
        double min_error = units_[0]->height_error();
        double max_error = min_error;
        for (auto &u : units_) {
            const std::string f = u->fault();
            if (!f.empty()) {
                emergency_stop(f);
                return;
            }
            min_error = std::min(min_error, u->height_error());
            max_error = std::max(max_error, u->height_error());
        }
        if (max_error - min_error > p_.level_error_max_m) {
            emergency_stop("4台の高さがずれています(ずれ " + std::to_string(max_error - min_error) + " m)");
        }
    }

    // 4台とも、今いる高さで保持する(引っかかった先へ押し続けず、残りの脚だけが動き続けないように)
    void emergency_stop(const std::string &reason) {
        state_ = State::kFault;
        fault_reason_ = reason;
        if (origin_recorded_) {
            for (auto &u : units_) {
                u->hold_here();
            }
        }
        RCLCPP_ERROR(get_logger(), "%s。4台とも止めます", reason.c_str());
    }

    // ===================================================================
    // 【動き方を変える時はここ】昇降と推進。period_sec ごとに呼ばれる
    // ===================================================================
    // 目標の高さを1周期分進める
    void height_adjust() {
        // 推進が止まるまでは脚を動かさない。止まった後に勝手に動き始めないよう、操作を取り消す
        if (drive_->active()) {
            command_ = Command::kHold;
        }
        if (const char *why = legs_->refuse(command_)) {
            RCLCPP_WARN(get_logger(), "脚を動かせません: %s", why);
            command_ = Command::kHold;
        }
        legs_->update(command_, p_.period_sec);
        for (auto &u : units_) {
            u->set_height(u->is_front() ? legs_->front() : legs_->rear());
        }
    }

    // 推進の指令を1周期分進める。height_adjust() の後に呼ぶ
    void drive_adjust() {
        // 前を縮めた後は、浮いている前の2輪は回さない
        const bool use_front = legs_->front_top();

        DriveInput in;
        in.l1 = l1_;
        in.lift_ok = state_ == State::kReady;
        in.pose_ok = in.lift_ok && legs_->drive_ok();
        in.wanted_vel = trigger_to_velocity(l2_, p_.l2_deadzone, p_.drive_max_radps);
        std::string bad;
        for (auto &u : units_) {
            in.pose_ok = in.pose_ok && std::abs(u->height_error()) < p_.pose_tol_m;
            if (u->is_front() && !use_front) {
                continue;
            }
            const std::string f = u->drive_fault();
            if (!f.empty()) {
                bad += " " + f;
            }
            in.motor_vel = std::max(in.motor_vel, std::abs(u->drive_velocity()));
        }
        in.motor_ok = bad.empty();

        const bool was_fault = drive_->fault();
        drive_->update(in, p_.period_sec);
        if (drive_->fault() && !was_fault) {
            RCLCPP_ERROR(get_logger(), "推進の故障または返事の途絶を検出しました:%s。推進は4輪とも、起動し直すまで止めます(脚は使えます)",
                         bad.c_str());
        } else if (!drive_->fault() && !drive_->active() && in.wanted_vel != 0.0) {
            // 押しているのに動かない理由を出す
            const std::string why = !in.l1         ? "L1が押されていません"
                                    : !in.pose_ok  ? "脚が、伸ばしきるか前だけ縮めきった姿勢で止まっていません"
                                    : !in.motor_ok ? "damiaoの故障か返事なし:" + bad
                                                   : "L2を一度離してください";
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "推進は待機中: %s", why.c_str());
        }

        for (auto &u : units_) {
            if (drive_->active() && (!u->is_front() || use_front)) {
                u->set_drive(drive_->velocity());
            } else {
                u->disable_drive();
            }
        }
    }

    // ===================================================================
    // 周期の処理
    // ===================================================================
    void publisher_timer_callback() {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (finished_) {
            return;
        }

        // PS4の入力が使えるか。使えない時は、L1を離したのと同じ
        bool input_ok = sec(last_joy_time_) < p_.joy_timeout_sec;
        if (count_publishers("joy") > 1) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "/joy の送り手が2つ以上います。入力を無視します(ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST を確認)");
            input_ok = false;
        }
        if (!input_ok) {
            l1_ = false;
            command_ = Command::kHold;
        }

        if (state_ == State::kWaitOrigin) {
            define_0mm();
        }
        if (state_ == State::kReady) {
            check_action();
        }
        if (state_ == State::kReady) {
            height_adjust();
        }
        if (!origin_recorded_) {
            for (auto &u : units_) {
                u->stop_lift();
            }
        }
        std_msgs::msg::Int16MultiArray msg;
        msg.data = ctrlPkt_.toVector();
        publisher_->publish(msg);

        drive_adjust();
        for (auto &u : units_) {
            u->send_drive();
        }
        status();
    }

    // 4ユニットの様子を1行にまとめて出す
    void status() {
        if (!origin_recorded_ || sec(last_print_) < p_.status_log_period_sec) {
            return;
        }
        last_print_ = Clock::now();
        char b[64];
        std::snprintf(b, sizeof(b), "○%d回目 目標 前%.4fm 後%.4fm", legs_->step_number(), legs_->front(), legs_->rear());
        std::string line = b;
        for (auto &u : units_) {
            line += "  " + u->lift_status();
        }
        if (state_ == State::kFault) {
            RCLCPP_ERROR(get_logger(), "[異常] %s  %s。機体を支え、4本とも縮めてから起動し直してください", fault_reason_.c_str(),
                         line.c_str());
            return;
        }
        RCLCPP_INFO(get_logger(), "[昇降] %s", line.c_str());
        if (drive_->active()) {
            std::snprintf(b, sizeof(b), "目標%.2frad/s  実際", drive_->velocity());
            line = b;
            for (auto &u : units_) {
                std::snprintf(b, sizeof(b), " %.2f", u->drive_velocity());
                line += b;
            }
            RCLCPP_INFO(get_logger(), "[推進] %s", line.c_str());
        }
    }

    // Ctrl+Cの時。AKは全スロット0 = 速度0(脱力はしない)、damiaoは脱力
    void send_stop_on_shutdown() {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        finished_ = true;
        std_msgs::msg::Int16MultiArray msg;
        msg.data.assign(Ros2CanCubemarsPacketController::DATA_SIZE, 0);
        for (int i = 0; i < 5; ++i) { // 直後に通信が切れるので、取りこぼし対策で繰り返す
            publisher_->publish(msg);
            for (auto &u : units_) {
                u->disable_drive();
                u->send_drive();
            }
            std::this_thread::sleep_for(20ms);
        }
    }

    Params p_;
    Ros2CanCubemarsPacketController ctrlPkt_; // AK 4台分の送受信の配列(units_ が参照する)
    std::vector<std::unique_ptr<Reach1Unit>> units_;
    std::unique_ptr<LegSequence> legs_; // 指令する高さ
    std::unique_ptr<DriveLogic> drive_; // 指令する推進の速さ
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr publisher_;
    rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr sensor_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::PreShutdownCallbackHandle shutdown_cb_;
    // タイマー・joy・AKの帰還・Ctrl+C時の処理が同時に動かないようにする鍵
    std::recursive_mutex mutex_;
    bool finished_{false};
    State state_{State::kWaitOrigin};
    bool origin_recorded_{false};
    std::string fault_reason_;
    // PS4の入力
    bool l1_{false};
    double l2_{0.0};
    bool l2_seen_released_{false};
    Command command_{Command::kHold};
    bool circle_prev_{false};
    bool up_prev_{false};
    bool down_prev_{false};
    Clock::time_point last_joy_time_{};
    // ログ
    Clock::time_point last_print_{};
};

} // namespace reach_complete

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);

    // figletでノード名を表示
    std::string figletout = "figlet Reach 300mm Complete";
    int result = std::system(figletout.c_str());
    if (result != 0) {
        std::cerr << "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
                  << std::endl;
        std::cerr << "Please install 'figlet' with the following command:"
                  << std::endl;
        std::cerr << "sudo apt install figlet" << std::endl;
        std::cerr << "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
                  << std::endl;
    }

    // ノードのコールバックは同じグループ(同時には動かない)なので、MultiThreadedExecutorでも
    // MotorHandle の帰還とタイマーが同時に走ることはない
    rclcpp::executors::MultiThreadedExecutor exec;

    std::shared_ptr<reach_complete::Reach300mmComplete> node;
    try {
        node = std::make_shared<reach_complete::Reach300mmComplete>();
    } catch (const std::exception &e) {
        std::cerr << "reach_300mm_complete を起動できません: " << e.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }
    exec.add_node(node);
    exec.spin();

    rclcpp::shutdown();
    return 0;
}
