/*
reach_300mm : BRのL2段差昇降。AK1台(1ユニット)のラック・アンド・ピニオンを、PS4で伸び縮みさせるノード
送受信の配列は AK 用の Ros2CanCubemarsPacketController

■ 操作(PS4)
  L1 + UP   : 伸ばす(LIFT + LIFT_OFFSET まで)
  L1 + DOWN : 縮める(LIFT_MIN まで)
  L1を離す  : 減速して止まり、その場で保持する
  UP / DOWN は1回押せば、L1を押している間は動き続ける。

■ 原点
  起動して、モータの帰還が届き、止まっているのを確かめた時の位置を0 mとして記録する。
  ※必ず、脚が縮みきった状態で起動する。伸びた状態で起動すると、そこが0 mになり、
    UPで上の端にぶつかる。モータの電源を入れ直した時も、縮めてから起動し直す。

■ 異常
  モータのエラー・温度・帰還の途絶・目標と実際の高さの差を見張り、見つけたら保持したまま
  操作を受け付けない(縮めて、ノードを起動し直すまで)。
  ※AK本体とのCANだけが切れても、マイコンは最後の帰還を送り続ける。その時は「帰還の途絶」では
    見つからず、動かした時に「高さの差」で見つかる。

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/

#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>

// ROS
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include <std_msgs/msg/int16_multi_array.hpp>

// ライブラリ
#include "br_reach_for_l2/lift_tools.hpp"
#include "common/Ros2CanCubemarsPacketController.hpp"

// 以下マイコンに合わせて設定

#define TX_DEVICE_ID 210 // 送信先マイコンのDEVICE_ID
#define RX_DEVICE_ID 210 // 受信先マイコンのDEVICE_ID

#define PUBLISH_RATE_MS 20 // publish周期(ms), 短くしすぎるとマイコンが処理しきれなくなるので注意

// 昇降の距離[m]。伸ばした時の高さ = LIFT + LIFT_OFFSET
#define LIFT 0.300
#define LIFT_OFFSET 0.0 // 調整用。+ で高く、- で低くなる
#define LIFT_MIN 0.002  // 縮めた時の高さ[m](仮)。下の端に押し付け続けないよう、0より少し上にする

// 機構
#define MOTOR 0            // 使うモータ(0-origin。0 = モータ1 = CAN ID 101)
#define DIRECTION -1        // 伸びる向き。UPで縮むなら -1 にする。動かさないと多分わからない。
#define PITCH_RADIUS 0.012 // ピニオンの基準ピッチ円の半径[m]。
// 動かし方
#define MAX_VEL 0.030 // 昇降の速さ[m/s]（仮）将来的に韋駄天化させたい。
#define MAX_ACC 0.060 // 昇降の加速度[m/s^2]（仮）将来的に(ry

// 見張り
#define JOY_TIMEOUT 0.5 // joyがこの時間途絶えたら、L1を離したこととみなす。[s]
// 帰還の途絶とみなす時間[s]。
// 途絶の間に目標が進む分(MAX_VEL × この時間)を MAX_HEIGHT_ERROR より小さくする。
#define RX_TIMEOUT 0.2
#define MAX_HEIGHT_ERROR 0.010 // 目標と実際の高さのギャップの上限[m]
#define MAX_TEMP 70            // モータの温度の上限[℃]

static_assert(MAX_VEL * RX_TIMEOUT < MAX_HEIGHT_ERROR, "RX_TIMEOUT が長すぎる...");

// 原点の記録
#define ORIGIN_STILL_TIME 0.5  // この時間動かなければ、止まっているとみなす[s]
#define ORIGIN_STILL_ANGLE 0.5 // 止まっているとみなす角度の幅[deg]

class Reach300mm : public rclcpp::Node {
public:
    Reach300mm(uint8_t tx_device_id, uint8_t rx_device_id)
        : Node("reach_300mm"), profile_(MAX_VEL, MAX_ACC) {

        const std::string tx_topic = "serial_tx_" + std::to_string(tx_device_id);
        const std::string rx_topic = "serial_rx_" + std::to_string(rx_device_id);

        // joyノードのSubscribe
        joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "joy", 10,
            std::bind(&Reach300mm::ps4_listener_callback, this, std::placeholders::_1));

        // ros2canへpublish
        publisher_ = this->create_publisher<std_msgs::msg::Int16MultiArray>(tx_topic, 10);

        // timer_callbackを呼び出すタイマーを作成
        timer_ = create_wall_timer(
            std::chrono::milliseconds(PUBLISH_RATE_MS),
            std::bind(&Reach300mm::publisher_timer_callback, this));

        sensor_sub_ = this->create_subscription<std_msgs::msg::Int16MultiArray>(
            rx_topic, 10,
            std::bind(&Reach300mm::sensor_callback, this, std::placeholders::_1));

        // 終了時の停止指令。spinの後やon_shutdownでは通信が切れていて届かないので、
        // 通信を切る前に呼ばれるpre-shutdownで送る。
        shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
            [this]() { send_stop_on_shutdown(); });

        RCLCPP_INFO(get_logger(), "tx: %s  rx: %s", tx_topic.c_str(), rx_topic.c_str());
        RCLCPP_INFO(get_logger(), "モータの帰還を待っています(脚は縮みきった状態にしておく)");
    }

    ~Reach300mm() override {
        get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_handle_);
    }

private:
    enum class State {
        WAIT_ORIGIN, // 原点を記録するまで。速度0を送る
        READY,       // 操作できる
        FAULT,       // 異常。保持したまま、起動し直すまで動かさない
    };

    // PS4の入力を受け取る(ここでは値をしまうだけ。指令は publisher_timer_callback() で作る)
    void ps4_listener_callback(const sensor_msgs::msg::Joy::SharedPtr msg) {
        if (msg->axes.size() < 8 || msg->buttons.size() < 13) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "joyの軸かボタンの数が足りません");
            return;
        }

        // コントローラーの入力を取得、使わない入力はコメントアウト推奨
        // float LS_X = -1 * msg->axes[0];
        // float LS_Y = msg->axes[1];
        // float RS_X = -1 * msg->axes[3];
        // float RS_Y = msg->axes[4];

        // bool CROSS = msg->buttons[0];
        // bool CIRCLE = msg->buttons[1];
        // bool TRIANGLE = msg->buttons[2];
        // bool SQUARE = msg->buttons[3];

        // bool LEFT = msg->axes[6] == 1.0;
        // bool RIGHT = msg->axes[6] == -1.0;
        bool UP = msg->axes[7] == 1.0;    // 伸ばす
        bool DOWN = msg->axes[7] == -1.0; // 縮める

        bool L1 = msg->buttons[4]; // 押している間だけ動く
        // bool R1 = msg->buttons[5];

        // float L2_DIGITAL = (-1 * msg->axes[2] + 1) / 2;
        // float R2_DIGITAL = (-1 * msg->axes[5] + 1) / 2;

        // bool L2 = msg->buttons[6];
        // bool R2 = msg->buttons[7];

        // bool SHARE = msg->buttons[8];
        // bool OPTION = msg->buttons[9];
        // bool PS = msg->buttons[10];

        // bool L3 = msg->buttons[11];
        // bool R3 = msg->buttons[12];

        last_l1 = L1;
        if (!L1) {
            command_ = 0;
        } else if (UP && !last_up_) { // 押した瞬間だけ受け付ける
            command_ = 1;
        } else if (DOWN && !last_down_) {
            command_ = -1;
        }
        last_up_ = UP;
        last_down_ = DOWN;
        last_joy_time_ = std::chrono::steady_clock::now();
    }

    // publish
    void publisher_timer_callback() {
        if (stopping_) {
            return; // 終了時の停止指令を上書きしない
        }

        if (state_ == State::WAIT_ORIGIN) {
            define_0mm();
        }
        if (state_ == State::READY) {
            check_action();
        }
        if (state_ == State::READY) {
            height_adjust();
        }

        if (origin_recorded_) {
            ctrlPkt_.setPosition(MOTOR, height_to_motor_deg(profile_.height()));
        } else {
            ctrlPkt_.stopAll();
        }

        std_msgs::msg::Int16MultiArray msg;
        msg.data = ctrlPkt_.toVector();
        publisher_->publish(msg);

        status();
    }

    void sensor_callback(const std_msgs::msg::Int16MultiArray::SharedPtr msg) {
        if (msg->data.size() < Ros2CanCubemarsPacketController::DATA_SIZE) {
            return;
        }
        ctrlPkt_.updateRx(msg->data);
        last_rx_time_ = std::chrono::steady_clock::now();
    }

    // 帰還が届き、モータが止まっていたら、今の位置を0 mとして記録する
    void define_0mm() {
        // モータの返事が1度も無い間は、マイコンは全部0を送ってくる。温度0はその状態とみなす
        const bool motor_replied = sec(last_rx_time_) < RX_TIMEOUT && ctrlPkt_.getTemperature(MOTOR) != 0;
        const double deg = ctrlPkt_.getPosition(MOTOR);
        if (!motor_replied || std::fabs(deg - still_deg_) > ORIGIN_STILL_ANGLE) {
            still_deg_ = deg;
            still_since_ = std::chrono::steady_clock::now();
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "モータの帰還か、止まるのを待っています");
            return;
        }
        if (sec(still_since_) < ORIGIN_STILL_TIME) {
            return;
        }

        const int16_t error = ctrlPkt_.getError(MOTOR);
        if (error != Ros2CanCubemarsPacketController::ERR_NONE) {
            emergency_stop(std::string("モータのエラー: ") + Ros2CanCubemarsPacketController::errorText(error));
            return;
        }

        // 位置の指令と帰還は±約3276度まで。伸ばした先がそこを超えるなら動かさない
        origin_deg_ = deg;
        const double top_deg = height_to_motor_deg(LIFT + LIFT_OFFSET);
        if (std::fabs(top_deg) > MAX_MOTOR_ANGLE) {
            emergency_stop("伸ばした先の角度が範囲を超えます(" + std::to_string(top_deg) + " deg)。モータの電源を入れ直してください");
            return;
        }

        profile_.reset(0.0);
        origin_recorded_ = true;
        state_ = State::READY;
        RCLCPP_INFO(get_logger(), "原点を記録しました(%.1f deg = 0 m)。L1 + UP / DOWN で動きます", origin_deg_);
    }

    void check_action() {
        if (sec(last_rx_time_) > RX_TIMEOUT) {
            emergency_stop("帰還が途絶えました");
            return;
        }

        const double height = motor_deg_to_height(ctrlPkt_.getPosition(MOTOR));
        const int16_t error = ctrlPkt_.getError(MOTOR);
        std::string reason;
        if (error != Ros2CanCubemarsPacketController::ERR_NONE) {
            reason = std::string("モータのエラー: ") + Ros2CanCubemarsPacketController::errorText(error);
        } else if (ctrlPkt_.getTemperature(MOTOR) > MAX_TEMP) {
            reason = "モータの温度が高すぎます(" + std::to_string(ctrlPkt_.getTemperature(MOTOR)) + " ℃)";
        } else if (std::fabs(profile_.height() - height) > MAX_HEIGHT_ERROR) {
            reason = "目標と実際の高さの差が大きすぎます(目標 " + std::to_string(profile_.height()) + " m、実際 " + std::to_string(height) + " m)";
        }
        if (!reason.empty()) {
            // 引っかかった先へ押し続けないよう、今いる高さで保持する
            profile_.reset(height);
            emergency_stop(reason);
        }
    }

    void emergency_stop(const std::string &reason) {
        state_ = State::FAULT;
        fault_reason_ = reason;
        RCLCPP_ERROR(get_logger(), "異常停止: %s", reason.c_str());
    }

    // 目標の高さを1周期分進める
    void height_adjust() {
        const double dt = PUBLISH_RATE_MS / 1000.0;

        // joyが途絶えたら、L1を離したのと同じ扱い
        if (sec(last_joy_time_) > JOY_TIMEOUT) {
            last_l1 = false;
            command_ = 0;
        }

        if (last_l1 && command_ > 0) {
            profile_.moveTo(LIFT + LIFT_OFFSET, dt);
        } else if (last_l1 && command_ < 0 && profile_.height() > LIFT_MIN) {
            // 起動直後(0 m)のDOWNで LIFT_MIN まで伸びないよう、上にいる時だけ動かす
            profile_.moveTo(LIFT_MIN, dt);
        } else {
            profile_.stop(dt);
        }
    }

    void status() {
        if (state_ == State::READY) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "目標 %.4f m  実際 %.4f m  %.2f A  %d ℃",
                                 profile_.height(), motor_deg_to_height(ctrlPkt_.getPosition(MOTOR)),
                                 ctrlPkt_.getCurrent(MOTOR), ctrlPkt_.getTemperature(MOTOR));
        } else if (state_ == State::FAULT) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "異常停止中: %s。脚を縮めてから起動し直してください",
                                  fault_reason_.c_str());
        }
    }

    // シグナル処理のスレッドから呼ばれる。全スロット0 = 速度0(脱力はしない)
    void send_stop_on_shutdown() {
        stopping_ = true;
        std_msgs::msg::Int16MultiArray msg;
        msg.data.assign(Ros2CanCubemarsPacketController::DATA_SIZE, 0);
        for (int i = 0; i < 5; ++i) { // 直後にプロセスが終わるので、取りこぼし対策で繰り返す
            publisher_->publish(msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    double height_to_motor_deg(double height) const {
        return origin_deg_ + DIRECTION * lift_tools::heightToDeg(height, PITCH_RADIUS);
    }
    double motor_deg_to_height(double deg) const {
        return DIRECTION * lift_tools::degToHeight(deg - origin_deg_, PITCH_RADIUS);
    }

    static double sec(std::chrono::steady_clock::time_point since) {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
    }

    static constexpr double MAX_MOTOR_ANGLE = 3200.0; // 帰還の上限(3276.7)より少し内側[deg]

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr publisher_;
    rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr sensor_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::PreShutdownCallbackHandle shutdown_handle_;
    std::atomic<bool> stopping_{false};

    Ros2CanCubemarsPacketController ctrlPkt_;
    lift_tools::LiftProfile profile_; // 指令する高さ[m]

    State state_ = State::WAIT_ORIGIN;
    std::string fault_reason_;

    // PS4の入力
    bool last_l1 = false;
    bool last_up_ = false;
    bool last_down_ = false;
    int command_ = 0; // 1 = 伸ばす、-1 = 縮める、0 = 保持
    std::chrono::steady_clock::time_point last_joy_time_{};

    // 帰還と原点
    std::chrono::steady_clock::time_point last_rx_time_{};
    std::chrono::steady_clock::time_point still_since_{};
    double still_deg_ = 0.0;
    double origin_deg_ = 0.0; // 0 mの時のモータの角度[deg]
    bool origin_recorded_ = false;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);

    // figletでノード名を表示
    std::string figletout = "figlet Reach 300mm";
    int result = std::system(figletout.c_str());
    if (result != 0) {
        std::cerr << "Please install 'figlet': sudo apt install figlet" << std::endl;
    }

    if (TX_DEVICE_ID == 0 || RX_DEVICE_ID == 0) {
        std::cerr << "reach_300mm.cpp の TX_DEVICE_ID と RX_DEVICE_ID を設定してください" << std::endl;
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::spin(std::make_shared<Reach300mm>(TX_DEVICE_ID, RX_DEVICE_ID));

    rclcpp::shutdown();
    return 0;
}
