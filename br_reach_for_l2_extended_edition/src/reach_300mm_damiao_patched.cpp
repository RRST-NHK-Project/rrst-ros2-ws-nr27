/*
reach_300mm_damiao_patched : BRのL2段差昇降。AK1台のラック・アンド・ピニオンで昇り、上がった後にdamiao1台で
進むノード(1ユニット)。昇降の部分は br_reach_for_l2 の reach_300mm と同じ
AKは serial_tx_210 へ直接、damiaoは damiao_driver_node(DEVICE_ID 211)を通して送る

■ 操作(PS4)
  L1 + UP   : 伸ばす(LIFT + LIFT_OFFSET まで)
  L1 + DOWN : 縮める(LIFT_MIN まで)
  L1を離す  : 減速して止まり、その場で保持する
  UP / DOWN は1回押せば、L1を押している間は動き続ける。
  L1 + L2   : 推進(前進だけ)。上がりきって止まっている時だけ動く。押し込む深さで速さが変わる
    ・L2は、上がりきった後に一度離してから押す(押したままでは走り出さない)
    ・離すと減速して止まり、そのあと脱力する。止まるまではDOWNを受け付けない

■ 原点
  起動して、モータの帰還が届き、止まっているのを確かめた時の位置を0 mとして記録する。
  ※必ず、脚が縮みきった状態で起動する。伸びた状態で起動すると、そこが0 mになり、
    UPで上の端にぶつかる。モータの電源を入れ直した時も、縮めてから起動し直す。

■ 異常
  モータのエラー・温度・帰還の途絶・目標と実際の高さの差を見張り、見つけたら保持したまま
  操作を受け付けない(縮めて、ノードを起動し直すまで)。
  ※AK本体とのCANだけが切れても、マイコンは最後の帰還を送り続ける。その時は「帰還の途絶」では
    見つからず、動かした時に「高さの差」で見つかる。
  昇降が異常になったら推進も止める。推進だけの異常(damiaoの故障・返事の途絶)では推進だけを
  止め、昇降は使える(縮めて降ろせるように)。推進もノードを起動し直すまで動かさない。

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
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int16_multi_array.hpp>

// ライブラリ
#include "br_reach_for_l2_extended_edition/drive_tools.hpp"
#include "br_reach_for_l2_extended_edition/lift_tools.hpp"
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
#define DIRECTION -1       // 伸びる向き。UPで縮むなら -1 にする。動かさないと多分わからない。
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

// 推進(damiao)
#define DRIVE_MOTOR_NUMBER 9 // damiao/motorN の N。config/extended.yaml の first_motor_number とそろえる
#define DRIVE_DIRECTION 1    // 前進の向き。L2で後退するなら -1 にする
#define MAX_DRIVE_VEL 5.0    // L2を押しきった時の速さ[rad/s, 出力軸](仮)
#define MAX_DRIVE_ACC 10.0   // 加速と減速[rad/s^2](仮)
#define STICK_DEADZONE 0.1   // L2の遊び
#define TOP_TOLERANCE 0.005  // 上がりきったとみなす、実際の高さの差[m](仮)
#define DRIVE_RX_TIMEOUT 0.3 // damiaoの返事の途絶とみなす時間[s]
#define DRIVE_STOP_VEL 0.5   // 止まったとみなす速度[rad/s]
#define DRIVE_STOP_TIME 0.5  // 止まったと読めなくても脱力するまでの時間[s]

class Reach300mmDamiaoPatched : public rclcpp::Node {
public:
    Reach300mmDamiaoPatched(uint8_t tx_device_id, uint8_t rx_device_id)
        : Node("reach_300mm_damiao_patched"), profile_(MAX_VEL, MAX_ACC),
          drive_(MAX_DRIVE_ACC, DRIVE_STOP_VEL, DRIVE_STOP_TIME) {

        const std::string tx_topic = "serial_tx_" + std::to_string(tx_device_id);
        const std::string rx_topic = "serial_rx_" + std::to_string(rx_device_id);

        // joyノードのSubscribe
        joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "joy", 10,
            std::bind(&Reach300mmDamiaoPatched::ps4_listener_callback, this, std::placeholders::_1));

        // ros2canへpublish
        publisher_ = this->create_publisher<std_msgs::msg::Int16MultiArray>(tx_topic, 10);

        // timer_callbackを呼び出すタイマーを作成
        timer_ = create_wall_timer(
            std::chrono::milliseconds(PUBLISH_RATE_MS),
            std::bind(&Reach300mmDamiaoPatched::publisher_timer_callback, this));

        sensor_sub_ = this->create_subscription<std_msgs::msg::Int16MultiArray>(
            rx_topic, 10,
            std::bind(&Reach300mmDamiaoPatched::sensor_callback, this, std::placeholders::_1));

        // damiao_driver_node との送受信
        const std::string drive_topic = "damiao/motor" + std::to_string(DRIVE_MOTOR_NUMBER);
        drive_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(drive_topic + "/cmd", 10);
        drive_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            drive_topic + "/state", 10,
            std::bind(&Reach300mmDamiaoPatched::drive_state_callback, this, std::placeholders::_1));

        // 終了時の停止指令。spinの後やon_shutdownでは通信が切れていて届かないので、
        // 通信を切る前に呼ばれるpre-shutdownで送る。
        shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
            [this]() { send_stop_on_shutdown(); });

        RCLCPP_INFO(get_logger(), "tx: %s  rx: %s", tx_topic.c_str(), rx_topic.c_str());
        RCLCPP_INFO(get_logger(), "推進: %s", drive_topic.c_str());
        RCLCPP_INFO(get_logger(), "モータの帰還を待っています(脚は縮みきった状態にしておく)");
    }

    ~Reach300mmDamiaoPatched() override {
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

        float L2_DIGITAL = (-1 * msg->axes[2] + 1) / 2; // 推進(0 = 離す、1 = 押しきる)
        // float R2_DIGITAL = (-1 * msg->axes[5] + 1) / 2;

        // bool L2 = msg->buttons[6];
        // bool R2 = msg->buttons[7];

        // bool SHARE = msg->buttons[8];
        // bool OPTION = msg->buttons[9];
        // bool PS = msg->buttons[10];

        // bool L3 = msg->buttons[11];
        // bool R3 = msg->buttons[12];

        stick_ = L2_DIGITAL;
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

        drive_adjust();

        status();
    }

    void sensor_callback(const std_msgs::msg::Int16MultiArray::SharedPtr msg) {
        if (msg->data.size() < Ros2CanCubemarsPacketController::DATA_SIZE) {
            return;
        }
        ctrlPkt_.updateRx(msg->data);
        last_rx_time_ = std::chrono::steady_clock::now();
    }

    // data = [位置, 速度, トルク, 状態, 帰還OK, 内部の位置]
    void drive_state_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() < 5) {
            return;
        }
        drive_real_vel_ = msg->data[1];
        drive_state_ = static_cast<int>(msg->data[3]);
        drive_feedback_ok_ = msg->data[4] > 0.5f;
        last_drive_time_ = std::chrono::steady_clock::now();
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

        // 推進が止まるまでは縮めない。止まった後に勝手に縮み始めないよう、DOWNを取り消す
        if (drive_.active() && command_ < 0) {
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

    // 上がりきって止まっているか
    bool at_top() const {
        const double top = LIFT + LIFT_OFFSET;
        return state_ == State::READY && profile_.height() == top && profile_.velocity() == 0.0 &&
               std::fabs(motor_deg_to_height(ctrlPkt_.getPosition(MOTOR)) - top) < TOP_TOLERANCE;
    }

    // 推進の指令を1周期分進めて送る。height_adjust() の後に呼ぶ(joyの途絶はそこで見ている)
    void drive_adjust() {
        drive_tools::DriveInput in;
        in.l1 = last_l1 && sec(last_joy_time_) < JOY_TIMEOUT;
        in.at_top = at_top();
        in.lift_ok = state_ == State::READY;
        in.stick_vel = drive_tools::stickToVelocity(stick_, STICK_DEADZONE, MAX_DRIVE_VEL);
        // 状態: 0 = 脱力、1 = 有効。それ以外は故障か、止めたまま
        in.motor_ok = sec(last_drive_time_) < DRIVE_RX_TIMEOUT && drive_feedback_ok_ &&
                      (drive_state_ == 0 || drive_state_ == 1);
        in.motor_vel = drive_real_vel_;

        const bool was_fault = drive_.fault();
        drive_.update(in, PUBLISH_RATE_MS / 1000.0);
        if (drive_.fault() && !was_fault) {
            RCLCPP_ERROR(get_logger(), "推進を停止: damiaoの異常か返事の途絶(状態 %d、帰還 %s)。昇降は使えます。推進はノードを起動し直すまで動きません",
                         drive_state_, drive_feedback_ok_ ? "あり" : "なし");
        } else if (!drive_.fault() && in.at_top && in.l1 && in.stick_vel != 0.0 && !in.motor_ok) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "damiaoの返事が無いか、異常です(状態 %d)。driverの起動・電源・CANを確認",
                                 drive_state_);
        } else if (!drive_.fault() && !drive_.active() && in.stick_vel != 0.0) {
            // 押しているのに動かない理由を出す(2026-12-25: 理由が見えず、故障と区別できなかった)
            const char *why = !in.l1       ? "L1が押されていません"
                              : !in.at_top ? "上がりきっていません"
                                           : "L2を一度離してください";
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "推進は待機中: %s", why);
        }

        // [0, 速度, 0] = 速度制御、[-1, 0, 0] = 脱力
        std_msgs::msg::Float32MultiArray msg;
        if (drive_.active()) {
            msg.data = {0.0f, static_cast<float>(DRIVE_DIRECTION * drive_.velocity()), 0.0f};
        } else {
            msg.data = {-1.0f, 0.0f, 0.0f};
        }
        drive_pub_->publish(msg);
    }

    void status() {
        if (state_ == State::READY) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "目標 %.4f m  実際 %.4f m  %.2f A  %d ℃",
                                 profile_.height(), motor_deg_to_height(ctrlPkt_.getPosition(MOTOR)),
                                 ctrlPkt_.getCurrent(MOTOR), ctrlPkt_.getTemperature(MOTOR));
            if (drive_.active()) {
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "推進 目標 %.2f rad/s  実際 %.2f rad/s",
                                     drive_.velocity(), DRIVE_DIRECTION * drive_real_vel_);
            }
        } else if (state_ == State::FAULT) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "異常停止中: %s。脚を縮めてから起動し直してください",
                                  fault_reason_.c_str());
        }
    }

    // シグナル処理のスレッドから呼ばれる。AKは全スロット0 = 速度0(脱力はしない)、damiaoは脱力
    void send_stop_on_shutdown() {
        stopping_ = true;
        std_msgs::msg::Int16MultiArray msg;
        msg.data.assign(Ros2CanCubemarsPacketController::DATA_SIZE, 0);
        std_msgs::msg::Float32MultiArray drive_msg;
        drive_msg.data = {-1.0f, 0.0f, 0.0f};
        for (int i = 0; i < 5; ++i) { // 直後にプロセスが終わるので、取りこぼし対策で繰り返す
            publisher_->publish(msg);
            drive_pub_->publish(drive_msg);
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

    // 推進(damiao)
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr drive_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr drive_sub_;
    drive_tools::DriveLogic drive_;
    double stick_ = 0.0;
    double drive_real_vel_ = 0.0; // 実際の速度[rad/s]
    int drive_state_ = 0;
    bool drive_feedback_ok_ = false;
    std::chrono::steady_clock::time_point last_drive_time_{};
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);

    // figletでノード名を表示
    std::string figletout = "figlet Reach 300mm EX";
    int result = std::system(figletout.c_str());
    if (result != 0) {
        std::cerr << "Please install 'figlet': sudo apt install figlet" << std::endl;
    }

    if (TX_DEVICE_ID == 0 || RX_DEVICE_ID == 0) {
        std::cerr << "reach_300mm_damiao_patched.cpp の TX_DEVICE_ID と RX_DEVICE_ID を設定してください" << std::endl;
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::spin(std::make_shared<Reach300mmDamiaoPatched>(TX_DEVICE_ID, RX_DEVICE_ID));

    rclcpp::shutdown();
    return 0;
}
