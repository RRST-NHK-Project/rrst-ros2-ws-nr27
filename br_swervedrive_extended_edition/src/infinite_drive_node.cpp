/*
infinite_drive_node : BRの独立ステアリング(独ステ)4輪をPS4か自動の層の指令で動かすノード
  (ノード名・実行ファイル名は infinite_drive)
  このファイルはノード本体(入力・機体全体の動かし方・中断と停止の判断)。1輪の動き(原点合わせ・操舵・駆動・
  打ち消し・見張り)は部品 src/infinite_action.cpp(Swerve1Unit)にある。
  br_swervedrive の infinite_ctrl_node(1輪)と同じ制御を、逆運動学で4輪それぞれに使う。
  1輪 = 操舵 DM2325(速度制御 + このノードの中で位置の P 制御。何周でも回れる)+ 駆動 DM-S3519(速度制御)
  + 原点センサー(センサーをつないだ ESP32 の serial_rx_<ID> の19番)。輪1=左前 輪2=右前 輪3=左後 輪4=右後。
  値はすべて config/infinite.yaml(このノードのパラメータ)。

■ 使い方(ros2can を先に起動しておく。damiao_ctrl のPS4ノードは起動しない)
  ros2 launch br_swervedrive_extended_edition infinite_drive.launch.py
    → damiao_driver_node を4つ(201・207〜209)・joy_node・infinite_drive をまとめて起動する
  動かす前に、4輪とも浮かせて固定し、緊急停止の方法(R1を離す / Ctrl+C / バッテリーのスイッチ)を確認する。

■ 操作
  R1を押している間だけ動く(離すと8台とも脱力)。起動直後とE-STOPの後は、R1を一度離して押し直す。
  左スティック   : 進む向き(上 = 原点の向き、右 = +90°)
  右スティック左右: 回転(右に倒すと時計回り。倒すほど速い。離すと止まる。R2 は要らない)。
                   左スティックと R2 も使うと、走りながら回る。rotation_max_radps が 0 の間は効かない
  R2             : 走る速さ(押し込むほど速い。最大 drive_max_mps)。
                   左スティックを倒していない時は、最後に倒した向きへ進む
  Options        : E-STOP(R1を離して押し直すと再開)
  △             : 4輪とも原点合わせをして、車輪を正面に向ける(R1を押したまま。終わるか失敗するまでスティックは効かない)
  ※起動後、最初にR1を押した時に自動で4輪とも原点合わせをする。成功したら、その後はR1を押し直してもしない
    (やり直したい時は△)。失敗・中断した時は動かず、次にR1を押した時に最初からやり直す

■ 自動の層から動かす(command_source: module_cmd。PS4 は読まない)
  /drive/module_cmd([δ0..δ3, s0..s3]、仲介ノード br_ros2can_gateway と同じ形)の輪ごとの向きと速さで動く。
  ~/arm の合図(auto_arm なら最初の 0 でない指令)で原点合わせをしてから動く。
  /mission_fsm/estop・指令の途絶(module_cmd_timeout_sec)・serial_tx_<ID> のほかの送り手で脱力し、次の合図まで止める。
  /mission_fsm/freeze が true の間は駆動 0 で向きを保つ。/drive/module_state・/hw/status はどちらの時も出す

■ 4輪への広げ方
  スティックから機体の速度(前・左・回転)を作り、逆運動学(br_swervedrive から写した zakinema の
  SwerveDrive_IK。行列は同じく写した matrix)で輪ごとの向きと速さを出す。
  どれかの輪が上限を超える時は、4輪を同じ割合で縮める。輪ごとの操舵・駆動は1輪の時と同じ:
    ・向き: 進む向きから120°(reverse_threshold_deg)を超えたら、大きく旋回せずに車輪を逆転する
    ・駆動: 加速度の制限で必ずゆっくり0を通る。駆動の ESC が有効になるまで(4輪とも)加速を待つ
    ・打ち消し: 車輪の向きが変わる速さ × drive_coupling を駆動に足す。合計が上限を超える時は
      その輪の走る分を下げて打ち消しを優先する
    ・原点: 原点の端を通るたびにずれをログに出し、ゆっくり通った時だけ直す
  4輪のどれかの向きが目標から align_tol_rad 以上ずれている間は、4輪とも駆動しない(引っ張り合わないため)。
  align_cos を true にすると、切る代わりに「一番ずれている輪のずれの cos」を4輪にかけて絞る(90°以上なら0)。
  profile_enable を true にすると、機体の速度(前・左・回転)をまとめて S 字(加速度とジャークに上限)で上げ下げし、
  車輪はその速度の向きに向ける(走りながら向きを変える時、駆動を切らずに少しずつ曲がる)。
  steer_ff も true にすると、その向きが変わる速さ(S 字の速度と加速度から計算)を操舵の速度指令に足す。
  式は TR の tr_dokusute(jerk_limited_filter.hpp・CONTROL_MODEL.md の 4.2)と同じ。どちらも false なら今までと同じ動き。
  wheelbase_m・track_m が 0 の間は、4輪とも同じ向き・同じ速さになる(1輪の時と同じ動き)。

■ 安全のための決まり(どれか1輪でも働いたら、8台とも脱力してノードを終える)
  ・固まり: 駆動のトルクが stall_torque_nm 以上なのに速度が stall_vel_radps 未満のまま stall_hold_sec
  ・暴走: 駆動の実速度が指令と逆向きで runaway_diff_radps 以上ずれる、または上限 + runaway_over_radps 超えが runaway_hold_sec
  ・操舵の位置の数え間違い(1回で pos_jump_rad 以上)・位置の読みの止まり
  ・故障・返事の途絶(状態15を含む)、PS4 の途絶(joy_timeout_sec)・/joy の送り手が2つ以上なら入力を無視
  ・始める前に、8台の帰還が0.5秒続けて届いていることを確かめる。終わる時・Ctrl+Cの時は必ず脱力を送る

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/

#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

// ROS
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

// 自作
#include "br_swervedrive_extended_edition/infinite_action.hpp"  // 部品(1輪分: Swerve1Unit・MotorHandle)と Params
#include "br_swervedrive_extended_edition/infinite_tools.hpp"  // 計算(逆運動学など)

// 以下マイコンに合わせて設定
// DEVICE_ID・モータの番号・速さ・見張りのしきい値などの値は、すべて config/infinite.yaml にある
// (4輪分あり、実機で変えることが多いので、ビルドし直さずに変えられる所に置く)。

namespace infinite_drive {

// ---------------------------------------------------------------------
// ノード本体
// ---------------------------------------------------------------------
class InfiniteDriveControl : public rclcpp::Node {
 public:
  InfiniteDriveControl() : Node("infinite_drive") {
    load_params();  // 値が足りない・範囲の外なら例外で止まる

    // 4輪(MotorHandle と原点センサーの Subscribe は Swerve1Unit の中)
    for (int i = 0; i < kWheelCount; ++i) {
      units_.push_back(std::make_unique<Swerve1Unit>(*this, p_, i, mutex_));
    }

    if (p_.module_cmd_mode) {
      // 自動の層(dev_ws)から指令を受ける。PS4 は読まない(BR は試合中に手動で動かさない)
      module_cmd_sub_ =
          this->create_subscription<std_msgs::msg::Float64MultiArray>(
              "/drive/module_cmd", 10,
              std::bind(&InfiniteDriveControl::module_cmd_callback, this,
                        std::placeholders::_1));
      estop_sub_ = this->create_subscription<std_msgs::msg::Empty>(
          "/mission_fsm/estop", 10,
          std::bind(&InfiniteDriveControl::estop_callback, this,
                    std::placeholders::_1));
      freeze_sub_ = this->create_subscription<std_msgs::msg::Bool>(
          "/mission_fsm/freeze", 10,
          std::bind(&InfiniteDriveControl::freeze_callback, this,
                    std::placeholders::_1));
      arm_srv_ = this->create_service<std_srvs::srv::Trigger>(
          "~/arm", std::bind(&InfiniteDriveControl::arm_callback, this,
                             std::placeholders::_1, std::placeholders::_2));
      auto_arm_left_ = p_.auto_arm;
    } else {
      // joyノードのSubscribe
      joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
          "joy", 10,
          std::bind(&InfiniteDriveControl::ps4_listener_callback, this,
                    std::placeholders::_1));
    }
    // 4輪の今の向きと速さ・状態(dev_ws の開発 GUI と逆運動学が読む。どちらの出どころでも出す)
    module_state_pub_ =
        this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/drive/module_state", 10);
    hw_status_pub_ =
        this->create_publisher<std_msgs::msg::String>("/hw/status", 10);

    // timer_callbackを呼び出すタイマーを作成(period_sec ごと。既定 50回/秒)
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(p_.period_sec)),
        std::bind(&InfiniteDriveControl::publisher_timer_callback, this));

    // Ctrl+Cで止めた時も、通信が切れる前に必ず脱力を送る
    shutdown_cb_ =
        get_node_base_interface()->get_context()->add_pre_shutdown_callback(
            [this]() {
              std::lock_guard<std::recursive_mutex> lock(mutex_);
              finished_ = true;
              for (int i = 0; i < 3; ++i) {
                for (auto &u : units_) {
                  u->disable_and_send();
                }
                std::this_thread::sleep_for(20ms);
              }
            });
    created_ = Clock::now();
    if (p_.use_drive) {
      RCLCPP_WARN(
          get_logger(),
          "駆動(DM3519)"
          "も使います。4輪とも浮かせ、すぐ止められるようにしてください");
    }
    RCLCPP_INFO(get_logger(),
                "infinite_drive "
                "を開始します(指令の出どころ: "
                "%s)。8台のモータから返事が届くのを待っています…",
                p_.module_cmd_mode ? "/drive/module_cmd" : "PS4");
  }

  ~InfiniteDriveControl() override {
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(
        shutdown_cb_);
  }

 private:
  // ===================================================================
  // config/infinite.yaml の値を読む
  // ===================================================================
  template <typename T>
  std::array<T, kWheelCount> declare_array(const std::string &name) {
    std::vector<T> v;
    if constexpr (std::is_same_v<T, int>) {
      const auto raw =
          declare_parameter<std::vector<int64_t>>(name, std::vector<int64_t>{});
      v.assign(raw.begin(), raw.end());
    } else {
      v = declare_parameter<std::vector<double>>(name, std::vector<double>{});
    }
    if (v.size() != static_cast<size_t>(kWheelCount)) {
      throw std::runtime_error(
          name + " は4つ(輪1〜輪4)書いてください(今は" +
          std::to_string(v.size()) +
          "つ。config/infinite.yaml を --params-file で渡しているか確認)");
    }
    std::array<T, kWheelCount> a{};
    std::copy(v.begin(), v.end(), a.begin());
    return a;
  }
  double dp(const std::string &name, double def) {
    return declare_parameter<double>(name, def);
  }

  void load_params() {
    p_.device_ids = declare_array<int>("device_ids");
    p_.origin_device_ids = declare_array<int>("origin_device_ids");
    p_.steer_motor_numbers = declare_array<int>("steer_motor_numbers");
    p_.drive_motor_numbers = declare_array<int>("drive_motor_numbers");
    p_.steer_signs = declare_array<double>("steer_signs");
    p_.drive_signs = declare_array<double>("drive_signs");
    const auto offset_deg = declare_array<double>("origin_offset_deg");
    for (int i = 0; i < kWheelCount; ++i) {
      p_.origin_offset_rad[i] = offset_deg[i] * M_PI / 180.0;
    }
    p_.drive_coupling = declare_array<double>("drive_coupling");

    p_.wheelbase_m = dp("wheelbase_m", 0.0);
    p_.track_m = dp("track_m", 0.0);
    p_.rotation_max_radps = dp("rotation_max_radps", 0.0);

    p_.steer_gear = dp("steer_gear", 49.0 / 13.0);
    p_.drive_gear =
        dp("drive_top_gear", 34.0 / 50.0) * dp("drive_bevel_gear", 33.0 / 23.0);
    p_.drive_enc_ratio = dp("drive_enc_ratio", 3591.0 / 187.0);
    p_.wheel_radius_m = dp("wheel_radius_m", 0.040);

    p_.use_drive = declare_parameter<bool>("use_drive", true);
    p_.drive_max_mps = dp("drive_max_mps", 1.5);
    p_.drive_accel_mps2 = dp("drive_accel_mps2", 1.5);
    p_.driver_limit_radps = dp("driver_limit_radps", 40.0);
    const double steer_driver_limit = dp("steer_driver_limit_radps", 45.6);
    const double steer_ratio = dp("steer_speed_ratio", 0.5);

    p_.steer_kp = dp("steer_kp", 6.0);
    p_.steer_hold_tol_rad = dp("steer_hold_tol_rad", 0.01);
    p_.align_tol_rad = dp("align_tol_rad", 0.3);
    p_.align_cos = declare_parameter<bool>("align_cos", false);
    p_.profile_enable = declare_parameter<bool>("profile_enable", false);
    p_.profile_accel_mps2 = dp("profile_accel_mps2", 1.5);
    p_.profile_alpha_radps2 = dp("profile_alpha_radps2", 5.0);
    p_.profile_jerk_norm = dp("profile_jerk_norm", 5.0);
    p_.steer_ff = declare_parameter<bool>("steer_ff", false);
    if (p_.steer_ff && !p_.profile_enable) {
      RCLCPP_WARN(get_logger(),
                  "steer_ff は profile_enable が true の時だけ効きます(S "
                  "字の加速度を使うため)");
    }
    p_.reverse_threshold_rad =
        dp("reverse_threshold_deg", 120.0) * M_PI / 180.0;

    const std::string source =
        declare_parameter<std::string>("command_source", "joy");
    p_.module_cmd_mode = source == "module_cmd";
    {
      const auto raw = declare_parameter<std::vector<int64_t>>(
          "module_index", std::vector<int64_t>{0, 3, 1, 2});
      if (raw.size() != static_cast<size_t>(kWheelCount)) {
        throw std::runtime_error("module_index は4つ(輪1〜輪4)書いてください");
      }
      std::copy(raw.begin(), raw.end(), p_.module_index.begin());
    }
    p_.module_cmd_timeout_sec = dp("module_cmd_timeout_sec", 0.2);
    p_.auto_arm = declare_parameter<bool>("auto_arm", false);
    p_.estop_hold_sec = dp("estop_hold_sec", 1.0);

    p_.stick_deadzone = dp("stick_deadzone", 0.5);
    p_.rotation_deadzone = dp("rotation_deadzone", 0.2);
    p_.joy_timeout_sec = dp("joy_timeout_sec", 0.5);
    p_.r2_on_threshold = dp("r2_on_threshold", 0.05);

    p_.runaway_diff_radps = dp("runaway_diff_radps", 10.0);
    p_.runaway_over_radps = dp("runaway_over_radps", 5.0);
    p_.runaway_hold_sec = dp("runaway_hold_sec", 0.1);
    p_.stall_torque_nm = dp("stall_torque_nm", 3.0);
    p_.stall_vel_radps = dp("stall_vel_radps", 0.5);
    p_.stall_hold_sec = dp("stall_hold_sec", 0.5);
    p_.pos_wrap_rad = dp("pos_wrap_rad", 12.5);
    p_.pos_jump_rad = dp("pos_jump_rad", 3.0);
    p_.pos_stuck_check_sec = dp("pos_stuck_check_sec", 0.3);
    p_.pos_stuck_min_rad = dp("pos_stuck_min_rad", 0.3);
    p_.pos_stuck_ratio = dp("pos_stuck_ratio", 0.5);
    p_.internal_pos_warn_rad = dp("internal_pos_warn_rad", 100.0);
    p_.coupling_min_radps = dp("coupling_min_radps", 0.05);
    p_.coupling_hold_sec = dp("coupling_hold_sec", 0.3);
    p_.drive_enable_warn_sec = dp("drive_enable_warn_sec", 1.5);

    p_.origin_slot =
        static_cast<size_t>(declare_parameter<int>("origin_slot", 19));
    p_.origin_edge_pos_slot =
        static_cast<size_t>(declare_parameter<int>("origin_edge_pos_slot", 17));
    p_.origin_edge_seq_slot =
        static_cast<size_t>(declare_parameter<int>("origin_edge_seq_slot", 18));
    p_.origin_edge_correct_max_radps = dp("origin_edge_correct_max_radps", 3.0);
    p_.origin_empty = declare_parameter<int>("origin_empty", 1);
    p_.origin_detected = declare_parameter<int>("origin_detected", 2);
    p_.origin_timeout_sec = dp("origin_timeout_sec", 0.5);
    p_.homing_fast_radps = dp("homing_fast_radps", 3.5);
    p_.homing_slow_radps = dp("homing_slow_radps", 0.5);
    p_.homing_backoff_rad = dp("homing_backoff_deg", 1.0) * M_PI / 180.0;
    p_.homing_settle_sec = dp("homing_settle_sec", 0.15);
    p_.homing_timeout_sec = dp("homing_timeout_sec", 20.0);
    p_.homing_max_turns = dp("homing_max_turns", 1.3);
    p_.origin_pass_min_radps = dp("origin_pass_min_radps", 0.05);
    p_.origin_correct_max_radps = dp("origin_correct_max_radps", 1.0);
    p_.origin_correct_max_deg = dp("origin_correct_max_deg", 5.0);
    p_.origin_delay_sec = dp("origin_delay_sec", 0.0);

    p_.period_sec = dp("period_sec", 0.02);
    p_.startup_timeout_sec = dp("startup_timeout_sec", 5.0);
    p_.status_log_period_sec = dp("status_log_period_sec", 0.25);
    p_.drive_log_period_sec = dp("drive_log_period_sec", 0.1);

    // 範囲の確認(打ち間違いで見張りが外れたり、上限を超えたりしないように、外れていたら起動しない)
    auto require = [](bool ok, const std::string &what) {
      if (!ok) {
        throw std::runtime_error("config/infinite.yaml の値が範囲の外です: " +
                                 what);
      }
    };
    require(p_.wheelbase_m >= 0.0 && p_.track_m >= 0.0 &&
                p_.rotation_max_radps >= 0.0,
            "wheelbase_m・track_m・rotation_max_radps は 0 以上");
    require(p_.steer_gear > 0.0 && p_.drive_gear > 0.0 &&
                p_.wheel_radius_m > 0.0 && p_.drive_enc_ratio > 0.0,
            "歯車の比・車輪の半径は正の値");
    require(p_.driver_limit_radps > 0.0 && p_.driver_limit_radps <= 40.0,
            "driver_limit_radps は 0〜40(ESP32 のファームと damiao_driver_node "
            "の駆動の上限)");
    require(steer_driver_limit > 0.0 && steer_driver_limit <= 45.6,
            "steer_driver_limit_radps は 0〜45.6");
    require(steer_ratio > 0.0 && steer_ratio <= 1.0,
            "steer_speed_ratio は 0〜1");
    require(p_.drive_max_mps > 0.0 && p_.drive_accel_mps2 > 0.0,
            "drive_max_mps・drive_accel_mps2 は正の値");
    // S 字の加速度は輪ごとの加速度の制限(drive_accel_mps2)以下にする。
    //   超えると輪ごとの制限で台形に戻る
    require(p_.profile_accel_mps2 > 0.0 &&
                p_.profile_accel_mps2 <= p_.drive_accel_mps2,
            "profile_accel_mps2 は 0〜drive_accel_mps2");
    require(p_.profile_jerk_norm > 0.0, "profile_jerk_norm は正の値");
    // 回転の角加速度 × 中心から車輪までの距離も、輪ごとの加速度の制限以下にする
    require(p_.profile_alpha_radps2 > 0.0 &&
                p_.profile_alpha_radps2 *
                        std::hypot(p_.wheelbase_m, p_.track_m) / 2.0 <=
                    p_.drive_accel_mps2,
            "profile_alpha_radps2 は 0〜drive_accel_mps2 ÷ "
            "(中心から車輪までの距離)");
    profile_.configure(p_.profile_accel_mps2, p_.profile_alpha_radps2,
                       p_.profile_jerk_norm);
    require(p_.period_sec > 0.0 && p_.period_sec <= 0.1,
            "period_sec は 0〜0.1 秒(damiao_driver_node は0.5秒で脱力)");
    require(p_.stall_torque_nm > 0.0 && p_.stall_hold_sec > 0.0 &&
                p_.runaway_hold_sec > 0.0 && p_.runaway_diff_radps > 0.0 &&
                p_.runaway_over_radps > 0.0,
            "見張りのしきい値は正の値");
    require(p_.pos_jump_rad > 0.0 && p_.pos_jump_rad < p_.pos_wrap_rad,
            "pos_jump_rad は 0〜pos_wrap_rad");
    require(p_.joy_timeout_sec > 0.0, "joy_timeout_sec は正の値");
    require(source == "joy" || source == "module_cmd",
            "command_source は joy か module_cmd");
    {
      std::array<int, kWheelCount> sorted = p_.module_index;
      std::sort(sorted.begin(), sorted.end());
      require(sorted == std::array<int, kWheelCount>{0, 1, 2, 3},
              "module_index は 0〜3 を1つずつ(順番だけ変えてよい)");
    }
    require(p_.module_cmd_timeout_sec > 0.0 && p_.module_cmd_timeout_sec <= 0.5,
            "module_cmd_timeout_sec は 0〜0.5 秒(damiao_driver_node "
            "は0.5秒で脱力)");
    require(p_.estop_hold_sec > 0.0, "estop_hold_sec は正の値");
    require(p_.origin_slot < 24, "origin_slot は 0〜23");
    require(p_.origin_edge_pos_slot < 24 && p_.origin_edge_seq_slot < 24 &&
                p_.origin_edge_pos_slot != p_.origin_edge_seq_slot &&
                p_.origin_edge_pos_slot != p_.origin_slot &&
                p_.origin_edge_seq_slot != p_.origin_slot,
            "origin_edge_pos_slot・origin_edge_seq_slot は 0〜23 "
            "で、origin_slot と別の番号");
    require(p_.origin_edge_correct_max_radps >= 0.0,
            "origin_edge_correct_max_radps は 0 以上");
    require(
        std::is_permutation(p_.device_ids.begin(), p_.device_ids.end(),
                            p_.origin_device_ids.begin()),
        "origin_device_ids は device_ids と同じ4つの番号(順番だけ変えてよい)");
    for (int i = 0; i < kWheelCount; ++i) {
      require(std::abs(p_.steer_signs[i]) == 1.0 &&
                  std::abs(p_.drive_signs[i]) == 1.0,
              "steer_signs・drive_signs は 1.0 か -1.0");
      require(std::abs(p_.drive_coupling[i]) <= 2.0, "drive_coupling は −2〜2");
    }

    // 計算する値(1輪の時と同じ)
    p_.drive_max_radps =
        std::min(p_.drive_max_mps / p_.wheel_radius_m * p_.drive_gear,
                 p_.driver_limit_radps);
    p_.drive_accel_radps2 =
        p_.drive_accel_mps2 / p_.wheel_radius_m * p_.drive_gear;
    p_.steer_speed_radps = steer_driver_limit * steer_ratio;
  }

  // ===================================================================
  // PS4の入力を受け取る(ここでは値をしまうだけ。指令は publisher_timer_callback() で送る)
  // ===================================================================
  void ps4_listener_callback(const sensor_msgs::msg::Joy::SharedPtr msg) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (msg->axes.size() < 6 || msg->buttons.size() < 10) {
      return;  // 想定と違うコントローラ
    }

    // コントローラーの入力を取得、使わない入力はコメントアウト推奨
    float LS_X = -1 * msg->axes[0];  // 右に倒すと+
    float LS_Y = msg->axes[1];       // 上に倒すと+
    float RS_X = -1 * msg->axes[3];  // 右に倒すと+(その場での回転)
    // float RS_Y = msg->axes[4];

    // bool CROSS = msg->buttons[0];
    // bool CIRCLE = msg->buttons[1];
    bool TRIANGLE = msg->buttons[2];  // 原点合わせ(4輪とも)
    // bool SQUARE = msg->buttons[3];

    // bool LEFT = msg->axes[6] == 1.0;
    // bool RIGHT = msg->axes[6] == -1.0;
    // bool UP = msg->axes[7] == 1.0;
    // bool DOWN = msg->axes[7] == -1.0;

    // bool L1 = msg->buttons[4];
    bool R1 = msg->buttons[5];  // 押している間だけ動く

    // float L2_DIGITAL = (-1 * msg->axes[2] + 1) / 2;
    float R2_DIGITAL = (-1 * msg->axes[5] + 1) / 2;  // 速さ(0〜1)

    // bool L2 = msg->buttons[6];
    // bool R2 = msg->buttons[7];

    // bool SHARE = msg->buttons[8];
    bool OPTION = msg->buttons[9];  // E-STOP
    // bool PS = msg->buttons[10];

    // bool L3 = msg->buttons[11];
    // bool R3 = msg->buttons[12];

    // 以降、入力を使った処理(ここでは値をしまうだけ)
    ls_x_ = LS_X;
    ls_y_ = LS_Y;
    rs_x_ = RS_X;
    // R2は離すと+1、押し込むと-1。起動直後は0のまま届くことがあり、そのままだと
    // 半分押した扱いになるので、一度「離した(+1)」を受け取るまでは0として扱う。
    if (msg->axes[5] > 0.99f) {
      r2_seen_released_ = true;
    }
    r2_ = r2_seen_released_ ? R2_DIGITAL : 0.0;
    if (TRIANGLE && !triangle_prev_) {
      homing_requested_ =
          true;  // 押した瞬間だけ。実際に始めるのは publisher_timer_callback()
    }
    triangle_prev_ = TRIANGLE;
    // R1を離したら、次に押した時に動けるようにする(E-STOPもここで解除)
    if (!R1) {
      armed_ = true;
      estop_ = false;
    }
    if (OPTION) {
      if (!estop_) {
        RCLCPP_WARN(get_logger(), "E-STOP(R1を離して押し直すと再開)");
      }
      estop_ = true;
      armed_ = false;
    }
    r1_ = R1;
    last_joy_time_ = Clock::now();
    joy_received_ = true;
    // 入力の処理ここまで
  }

  // ===================================================================
  // 自動の層からの入力(command_source: module_cmd の時だけ。ここでは値をしまうだけ)
  //   /drive/module_cmd = [δ0..δ3 [rad], s0..s3 [m/s]](dev_ws の仲介ノードと同じ形)
  // ===================================================================
  void module_cmd_callback(
      const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (msg->data.size() != 2 * static_cast<size_t>(kWheelCount) ||
        !std::all_of(msg->data.begin(), msg->data.end(),
                     [](double v) { return std::isfinite(v); })) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "/drive/module_cmd の形が違うので無視します"
                           "(δ4つ・s4つの8個の有限な値)");
      return;
    }
    std::copy(msg->data.begin(), msg->data.end(), module_cmd_.begin());
    module_cmd_time_ = Clock::now();
    module_cmd_received_ = true;
  }

  // 非常停止(層の ~/estop。配線のボタンを読むノードが押している間ずっと送る)
  void estop_callback(const std_msgs::msg::Empty::SharedPtr) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (auto_armed_) {
      RCLCPP_WARN(
          get_logger(),
          "非常停止を受けました。8台とも脱力します(次の合図まで動かない)");
    }
    estop_time_ = Clock::now();
    estop_seen_ = true;
  }

  // フリーズ(true の間は駆動を 0 にして向きを保つ。脱力しない。false で合図なしに戻る)
  void freeze_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (msg->data != freeze_) {
      RCLCPP_INFO(get_logger(), "%s",
                  msg->data ? "フリーズ(止めて保つ)" : "フリーズを解きました");
    }
    freeze_ = msg->data;
  }

  // ~/arm: 動き始めてよいという合図(止める理由が残っていれば受けない)
  void arm_callback(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const auto now = Clock::now();
    res->success = false;
    if (finished_) {
      res->message = "ノードは止まっています(起動し直す)";
    } else if (!started_) {
      res->message = "まだモータの返事を待っています";
    } else if (estop_now(now)) {
      res->message = "非常停止を受けているので、合図を受けない";
    } else if (spinning()) {
      res->message = "車輪が回っているので、合図を受けない";
    } else {
      arm_requested_ = true;
      res->success = true;
      res->message =
          "合図を受けた(止める理由が残っていれば動かない。/hw/status を見る)";
    }
  }

  bool estop_now(Clock::time_point now) const {
    return estop_seen_ &&
           now - estop_time_ < std::chrono::duration<double>(p_.estop_hold_sec);
  }
  // 脱力中に駆動が暴走の見張りの速さ以上で回っているか(手で押されている・暴走)
  bool spinning() const {
    for (const auto &u : units_) {
      if (std::abs(u->wheel_speed_mps()) / p_.wheel_radius_m * p_.drive_gear >=
          p_.runaway_diff_radps) {
        return true;
      }
    }
    return false;
  }
  static double seconds(Clock::duration d) {
    return std::chrono::duration<double>(d).count();
  }

  // 自動の層の指令で動いてよいかを決める(仲介ノードの Gate と同じ決まり)。
  //   非常停止・指令の途絶・ほかの送り手 → 脱力し、次の合図(~/arm)まで動かない
  //   フリーズ → 動いてよいが、駆動は 0 で向きを保つ(hold_ = true)。解けたら合図なしで戻る
  bool module_gate(Clock::time_point now) {
    const double age =
        module_cmd_received_ ? seconds(now - module_cmd_time_) : 1e9;
    bool moving = false;
    for (int k = 0; k < kWheelCount; ++k) {
      moving = moving || std::abs(module_cmd_[kWheelCount + k]) > 1e-6;
    }
    const bool arm = arm_requested_ || (auto_arm_left_ && moving);
    arm_requested_ = false;
    std::string trip;
    if (estop_now(now)) {
      trip = "estop";
    } else if (others_ > 0) {
      trip = "other_tx";
    } else if (age > p_.module_cmd_timeout_sec) {
      trip = "cmd_lost";
    }
    hold_ = false;
    if (!trip.empty()) {
      if (auto_armed_) {
        RCLCPP_WARN(get_logger(), "止めます(%s)。次の合図(~/arm)まで動きません",
                    trip.c_str());
      }
      auto_armed_ = false;
      reason_ = trip;
      return false;
    }
    if (!auto_armed_) {
      if (!arm) {
        return false;  // reason_ は止めた時のまま(起動直後は startup)
      }
      auto_armed_ = true;
      auto_arm_left_ = false;
      reason_.clear();
      RCLCPP_INFO(get_logger(), "合図を受けたので動き始めます");
    }
    hold_ = freeze_;
    return true;
  }

  // 自動の層の指令の1周期。輪ごとの δ・s をそのまま使う(機体の速度の S 字は層の側の仕事)
  void module_step(Clock::time_point now) {
    WheelTargets t{};
    if (!hold_) {
      for (int i = 0; i < kWheelCount; ++i) {
        const int k = p_.module_index[i];
        t[i] = module_to_wheel(module_cmd_[k], module_cmd_[kWheelCount + k],
                               kModuleStopMps);
      }
    }
    if (!hold_) {
      // 速さが 0 の輪も δ へ向ける(仲介ノードと同じ)。上流の逆運動学(swerve.py)は、向きが
      //   合うまで s に cos(目標 − 今の向き) を掛けて 0 近くにするので、向けないと回り始めない
      for (int i = 0; i < kWheelCount; ++i) {
        const int k = p_.module_index[i];
        units_[i]->set_heading(t[i].valid ? t[i].heading
                                          : heading_from_delta(module_cmd_[k]));
      }
    }
    // 上限を超える輪があれば4輪を同じ割合で縮める(向きの比を変えない)
    normalize_speeds(t, p_.drive_max_mps);
    double max_err = 0.0;
    for (auto &u : units_) {
      max_err = std::max(max_err, u->align_error());
    }
    const double align = align_scale(max_err, p_.align_tol_rad, p_.align_cos);
    std::array<double, kWheelCount> drive_target{};
    for (int i = 0; i < kWheelCount; ++i) {
      if (t[i].valid) {
        drive_target[i] = units_[i]->drive_target_for(
            std::min(1.0, t[i].speed * align / p_.drive_max_mps));
      }
    }
    apply_drive(now, drive_target, {});
  }

  // ===================================================================
  // 原点合わせ(4輪とも同時)
  // ===================================================================
  // 原点合わせに失敗・時間切れ: PS4 は R1 を押し直すまで、自動の層は次の合図まで動かさない
  void homing_failed() {
    armed_ = false;
    auto_armed_ = false;
    reason_ = "homing_failed";
  }

  void homing_start(Clock::time_point now) {
    for (auto &u : units_) {
      if (!u->origin_ok(now)) {
        RCLCPP_ERROR(
            get_logger(),
            "%sの原点センサーの値が来ていないので、原点合わせを始められません"
            "(serial_rx_%d "
            "の%zu番。ESP32のファームが原点センサーに対応しているか確認)",
            u->name().c_str(), u->origin_device_id(), p_.origin_slot);
        auto_homing_pending_ = true;  // 次にR1を押した時にやり直す
        homing_failed();              // R1を押し直すまで動かさない
        return;
      }
    }
    for (auto &u : units_) {
      u->start_homing(now);
    }
    homing_active_ = true;
    homing_facing_ = false;
    // 4輪とも成功するまでは、次にR1を押した時にやり直す(途中の輪だけ原点が変わったまま動かさない)
    auto_homing_pending_ = true;
    RCLCPP_INFO(get_logger(),
                "4輪とも原点合わせを始めます(R1を押したまま。離すと中断)");
  }

  void homing_all_step(Clock::time_point now) {
    bool all_done = true;
    for (auto &u : units_) {
      std::string reason;
      const auto r = u->homing_step(now, reason);
      if (r == Swerve1Unit::HomingResult::kFailed && u->homing()) {
        RCLCPP_ERROR(get_logger(),
                     "原点合わせをやめました: "
                     "%s。R1を押し直すと、4輪とも最初からやり直します",
                     reason.c_str());
        for (auto &v : units_) {
          v->stop_homing();
        }
        homing_active_ = false;
        homing_failed();  // R1を押し直すまで動かさない(何が起きたか人が確かめてから)
        return;
      }
      if (r != Swerve1Unit::HomingResult::kDone) {
        all_done = false;
      }
    }
    if (!all_done) {
      return;
    }
    // 4輪とも原点が決まったら、
    //   スティックを真上に倒した時と同じ向きにする(輪によっては旋回せずに逆転を使う)
    if (!homing_facing_) {
      homing_facing_ = true;
      facing_started_ = now;
      facing_aligned_since_ = now;
      for (auto &u : units_) {
        u->set_heading(0.0);
      }
      RCLCPP_INFO(get_logger(),
                  "4輪とも原点が決まりました。車輪を正面(スティックの「上」)"
                  "に向けます");
    }
    bool all_aligned = true;
    for (auto &u : units_) {
      all_aligned = all_aligned && u->aligned();
    }
    if (!all_aligned) {
      facing_aligned_since_ = now;
      if (now - facing_started_ >
          std::chrono::duration<double>(p_.homing_timeout_sec)) {
        RCLCPP_ERROR(get_logger(),
                     "原点合わせをやめました: "
                     "車輪を正面に向けるのに時間がかかりすぎました。"
                     "R1を押し直すと、4輪とも最初からやり直します");
        homing_active_ = false;
        homing_failed();  // R1を押し直すまで動かさない
      }
      return;
    }
    if (now - facing_aligned_since_ <
        std::chrono::duration<double>(p_.homing_settle_sec)) {
      return;  // 行き過ぎて通っただけの時に終わらないように、少しの間そろっているのを確かめる
    }
    homing_active_ = false;
    auto_homing_pending_ =
        false;  // この後はR1を押し直してもしない(△でやり直せる)
    last_heading_ = 0.0;  // 4輪とも正面(スティックの「上」)から始める
    RCLCPP_INFO(get_logger(),
                "4輪とも原点合わせができました。車輪は正面を向いています");
  }

  // ===================================================================
  // 【動き方を変える時はここ】R1を押している間、period_sec ごとに呼ばれる。
  // ===================================================================
  void control_step(Clock::time_point now) {
    const bool stick_on = std::hypot(ls_x_, ls_y_) > p_.stick_deadzone;
    const bool rot_on = p_.use_drive && p_.rotation_max_radps > 0.0 &&
                        std::abs(rs_x_) > p_.rotation_deadzone;
    const bool r2_on = p_.use_drive && r2_ > p_.r2_on_threshold;

    // スティックと R2 から機体の動き方(向き・進む量・回転の量)を決める。
    // 回転は右スティックだけで動く(離すと止まる)。走る時は R2 が要る
    if (stick_on) {
      last_heading_ = std::atan2(ls_x_, ls_y_);  // 上=0、右=+90°
    }
    const Motion m = decide_motion(stick_on, r2_on, rot_on, r2_, rs_x_);
    // 逆運動学: 4輪それぞれの向きと速さ(速さは最高速度を1とした割合で使う)
    const ChassisCmd cmd = stick_to_chassis(
        last_heading_, m.trans, m.rot, p_.drive_max_mps, p_.rotation_max_radps);
    WheelTargets t = inverse_kinematics(
        cmd, p_.wheelbase_m, p_.track_m);  // 中は zakinema の SwerveDrive_IK
    // 指令の機体の速度。normalize_speeds で縮めた分(k)と、R2・右スティックで決めた割合を掛ける
    const double k = normalize_speeds(t, p_.drive_max_mps);
    const ChassisCmd want = scaled(cmd, k * m.scale);

    // 向きの目標を変える。S 字を使う時は、S
    //   字で出した今の速度の向きに合わせる(走りながら向きを変える時、
    // 車輪の目標が急に飛ばず、指令の向きへ少しずつ回る)。止まっている時は、今までどおり操作した向き
    // steer_ff なら、その向きが変わる速さ(S 字の速度と加速度から計算)を操舵に足し、P
    //   制御の遅れを消す
    const WheelTargets now_t =
        inverse_kinematics(profile_.velocity(), p_.wheelbase_m, p_.track_m);
    const auto pos = wheel_positions(p_.wheelbase_m, p_.track_m);
    std::array<double, kWheelCount> steer_ff{};
    for (int i = 0; i < kWheelCount; ++i) {
      if (p_.profile_enable && now_t[i].speed > kProfileSteerMinMps) {
        units_[i]->set_heading(now_t[i].heading);
        if (p_.steer_ff) {
          steer_ff[i] = heading_rate(profile_.velocity(), profile_.accel(),
                                     pos[i], kSteerFfMinMps);
        }
      } else if (m.steer && t[i].valid) {
        units_[i]->set_heading(t[i].heading);  // 速さが0の輪は今の向きのまま
      }
    }
    // 4輪とも目標の向きに着いてから駆動する(既定は1輪でもずれていたら4輪とも駆動しない。
    // align_cos なら、一番ずれている輪のずれの cos を4輪にかける)
    double max_err = 0.0;
    for (auto &u : units_) {
      max_err = std::max(max_err, u->align_error());
    }
    const double align = align_scale(max_err, p_.align_tol_rad, p_.align_cos);
    const ChassisCmd goal = scaled(want, align);
    ChassisCmd out = goal;
    if (p_.profile_enable) {
      // 向きが揃っていない分は S 字を待たずに下げる(R2・右スティックを戻した時は S
      //   字でゆっくり下げる)
      if (align < 1.0) {
        profile_.cap(goal);
      }
      out = profile_.step(goal, p_.period_sec);
    }
    // S 字の途中で向きが変わる時は、輪の速さが上限を少し超えることがあるので縮める
    WheelTargets drive_t = inverse_kinematics(out, p_.wheelbase_m, p_.track_m);
    normalize_speeds(drive_t, p_.drive_max_mps);
    std::array<double, kWheelCount> drive_target{};
    for (int i = 0; i < kWheelCount; ++i) {
      if (drive_t[i].valid) {
        drive_target[i] =
            units_[i]->drive_target_for(drive_t[i].speed / p_.drive_max_mps);
      }
    }
    apply_drive(now, drive_target, steer_ff);
  }

  // 操舵と駆動の指令を出す(PS4 と自動の層の共通)。drive_target = 輪ごとの駆動の目標
  //   [モータ rad/s]、steer_ff = 操舵に足す速さ [車輪の向き rad/s]
  void apply_drive(Clock::time_point now,
                   const std::array<double, kWheelCount> &drive_target,
                   const std::array<double, kWheelCount> &steer_ff) {
    // 駆動の ESC が有効になるまで(回したい輪が全部有効になるまで)、4輪とも加速を待つ
    bool want_any = false;
    bool all_ready = true;
    for (int i = 0; i < kWheelCount; ++i) {
      if (drive_target[i] != 0.0) {
        want_any = true;
        all_ready = all_ready && units_[i]->drive_ready();
      }
    }
    if (want_any && !all_ready) {
      profile_.reset();  // 駆動は0のまま待つので、S 字も0から始め直す
      if (!drive_waiting_) {
        drive_waiting_ = true;
        drive_wait_since_ = now;
      } else if (now - drive_wait_since_ >
                 std::chrono::duration<double>(p_.drive_enable_warn_sec)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "駆動のESCが有効になるのを待っています(%.1f秒)",
            std::chrono::duration<double>(now - drive_wait_since_).count());
      }
    } else {
      drive_waiting_ = false;
    }
    for (int i = 0; i < kWheelCount; ++i) {
      units_[i]->steer_to_target(steer_ff[i]);
      units_[i]->drive_step(drive_target[i], all_ready, now);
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
    const auto now = Clock::now();

    if (!started_) {
      // 始める前の確認: 8台(操舵だけの時は操舵の4台)の帰還が0.5秒続けて届くまで待つ
      bool all_settled = true;
      for (auto &u : units_) {
        all_settled = all_settled && u->settled();
      }
      if (all_settled) {
        for (auto &u : units_) {
          u->start(now);
        }
        started_ = true;
        auto_homing_pending_ = true;  // 最初にR1を押した時に原点合わせをする
        RCLCPP_INFO(
            get_logger(), "準備できました(%s)。%s",
            p_.use_drive ? "駆動も使う" : "操舵だけ。駆動には脱力だけを送る",
            p_.module_cmd_mode
                ? (p_.auto_arm
                       ? "最初に 0 でない /drive/module_cmd "
                         "が来たら、4輪とも原点合わせをしてから動きます"
                       : "~/arm の合図で、4輪とも原点合わせをしてから動きます")
                : "R1を押している間だけ動きます。最初にR1を押すと4輪とも原点合"
                  "わせ"
                  "をします");
        RCLCPP_INFO(get_logger(),
                    "寸法 L=%.3fm W=%.3fm 回転の最高%.2frad/s%s  駆動の最高 "
                    "%.2fm/s(モータ%.1frad/s) 加速度%.2fm/s^2  "
                    "操舵 モータ%.1frad/s",
                    p_.wheelbase_m, p_.track_m, p_.rotation_max_radps,
                    (p_.wheelbase_m == 0.0 && p_.track_m == 0.0)
                        ? "(寸法が0なので、4輪とも同じ向き・同じ速さ)"
                        : "",
                    p_.drive_max_radps / p_.drive_gear * p_.wheel_radius_m,
                    p_.drive_max_radps, p_.drive_accel_mps2,
                    p_.steer_speed_radps);
      } else if (now - created_ >
                 std::chrono::duration<double>(p_.startup_timeout_sec)) {
        std::string missing;
        for (auto &u : units_) {
          if (!u->settled()) {
            missing += " " + u->name() + "(serial " +
                       std::to_string(u->device_id()) + ")";
          }
        }
        RCLCPP_ERROR(get_logger(),
                     "%.0f秒待ってもモータから返事が来ません:%s"
                     "(ros2can・damiao_driver_node の起動、ESP32 の "
                     "DEVICE_ID、モータの電源を確認)",
                     p_.startup_timeout_sec, missing.c_str());
        finish();
        return;
      }
      for (auto &u : units_) {
        u->send();  // 待っている間も脱力を送り続ける(止めたままの解除にもなる)
      }
      publish_feedback(now, false);
      return;
    }

    // 故障したら全部止める(どれか1輪でも)
    for (auto &u : units_) {
      const std::string f = u->fault();
      if (!f.empty()) {
        RCLCPP_ERROR(get_logger(), "%s。8台とも止めます", f.c_str());
        finish();
        return;
      }
      const std::string w = u->steer_watch(now);
      if (!w.empty()) {
        RCLCPP_ERROR(get_logger(), "%s。8台とも止めます", w.c_str());
        finish();
        return;
      }
    }

    update_others(now);
    bool active = false;
    if (p_.module_cmd_mode) {
      active = module_gate(now);
    } else {
      // PS4の入力が使えるか
      bool input_ok = joy_received_ &&
                      now - last_joy_time_ <
                          std::chrono::duration<double>(p_.joy_timeout_sec);
      if (count_publishers("joy") > 1) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "/joy "
                             "の送り手が2つ以上います。入力を無視します(ROS_"
                             "AUTOMATIC_DISCOVERY_RANGE=LOCALHOST を確認)");
        input_ok = false;
      }
      active = input_ok && r1_ && armed_ && !estop_ && others_ == 0;
      reason_ = !input_ok     ? "joy_lost"
                : others_ > 0 ? "other_tx"
                : estop_      ? "estop"
                : !active     ? "r1"
                              : "";
    }

    if (!active) {
      // R1を離した・E-STOP・入力が途絶えた → 8台とも脱力
      for (auto &u : units_) {
        u->deactivate();
      }
      drive_waiting_ = false;
      was_active_ = false;
      profile_.reset();
      if (homing_active_) {
        RCLCPP_WARN(get_logger(),
                    "原点合わせを中断しました(R1を離した・E-STOP・入力の途絶)");
        homing_active_ = false;
      }
      homing_requested_ = false;
    } else {
      if (!was_active_) {
        for (auto &u : units_) {
          u->activate();
        }
        was_active_ = true;
      }
      if (hold_ && homing_active_) {
        // フリーズ中は操舵も回さない。解けたら原点合わせを最初からやり直す
        for (auto &u : units_) {
          u->stop_homing();
        }
        homing_active_ = false;
        RCLCPP_WARN(
            get_logger(),
            "フリーズしたので原点合わせを中断しました(解けたらやり直す)");
      }
      if (auto_homing_pending_ && !homing_active_ && !hold_) {
        homing_requested_ =
            true;  // 最初にR1を押した時と、失敗・中断の後の原点合わせ
      }
      if (homing_requested_) {
        homing_requested_ = false;
        if (!homing_active_) {
          homing_start(now);
        }
      }
      if (homing_active_) {
        profile_.reset();
        homing_all_step(now);
      } else if (p_.module_cmd_mode) {
        module_step(now);
      } else {
        control_step(now);
      }
      for (auto &u : units_) {
        if (u->stall(now)) {
          RCLCPP_ERROR(get_logger(),
                       "駆動が大きな力を出したまま回っていないので、8台とも止め"
                       "ます(%s)。"
                       "モータが熱くなっていないか、動力線・エンコーダの校正を"
                       "確かめてください",
                       u->drive_report().c_str());
          finish();
          return;
        }
      }
    }
    // 暴走の見張りは、動作中・脱力中どちらでも行う(駆動の返事が来ている時だけ)
    for (auto &u : units_) {
      if (u->runaway(now)) {
        RCLCPP_ERROR(get_logger(),
                     "駆動の暴走を検出したので、8台とも止めます(%s)",
                     u->drive_report().c_str());
        finish();
        return;
      }
    }
    for (auto &u : units_) {
      u->send();
    }
    publish_feedback(now, active);

    // 駆動を回している間は、駆動の様子を4輪まとめて出す(固まりは0.6秒ほどで止まるため)
    bool any_drive = false;
    for (auto &u : units_) {
      any_drive = any_drive || u->drive_enabled();
    }
    if (any_drive && now - last_drive_print_ >= std::chrono::duration<double>(
                                                    p_.drive_log_period_sec)) {
      last_drive_print_ = now;
      std::string line = "[駆動]";
      std::array<double, kWheelCount> heading{};
      std::array<double, kWheelCount> force{};
      for (int i = 0; i < kWheelCount; ++i) {
        line += "  " + units_[i]->drive_status();
        heading[i] = units_[i]->heading_now();
        force[i] = units_[i]->drive_force_n();
      }
      // 輪どうしの引っ張り合い(測ったトルクのうち、機体を動かさずに打ち消し合っている割合)。
      //   直進で 2〜3 割を超えるなら要注意
      const double fight =
          fight_ratio(heading, force, p_.wheelbase_m, p_.track_m);
      if (fight >= 0.0) {
        char b[64];
        std::snprintf(b, sizeof(b), "  喧嘩率%3.0f%%", fight * 100.0);
        line += b;
      }
      RCLCPP_INFO(get_logger(), "%s", line.c_str());
    }
    // 4輪の様子を1行にまとめて出す(車輪の向きは原点 = 0、右 = +)
    if (now - last_print_ >=
        std::chrono::duration<double>(p_.status_log_period_sec)) {
      last_print_ = now;
      std::string line = active ? "[動作]" : "[脱力]";
      for (auto &u : units_) {
        line += "  " + u->status();
      }
      RCLCPP_INFO(get_logger(), "%s", line.c_str());
    }
  }

  // serial_tx_<ID> に damiao_driver_node のほかの送り手がいないか(0.5秒ごと)。
  //   仲介ノード(br_ros2can_gateway)を同時に起動すると、互いの指令を上書きする
  void update_others(Clock::time_point now) {
    if (now - others_checked_ < std::chrono::duration<double>(0.5)) {
      return;
    }
    others_checked_ = now;
    int others = 0;
    std::vector<int> devs(p_.device_ids.begin(), p_.device_ids.end());
    std::sort(devs.begin(), devs.end());
    devs.erase(std::unique(devs.begin(), devs.end()), devs.end());
    for (int d : devs) {
      const auto n = count_publishers("/serial_tx_" + std::to_string(d));
      if (n > 1) {
        others += static_cast<int>(n) - 1;
      }
    }
    if (others > 0 && others_ == 0) {
      RCLCPP_ERROR(
          get_logger(),
          "serial_tx_<ID> にほかの送り手が %d います。8台とも脱力します"
          "(仲介ノード br_ros2can_gateway を同時に起動していないか確認)",
          others);
    }
    others_ = others;
  }

  // 4輪の今の向き・速さ(/drive/module_state)と、状態(/hw/status。JSON。仲介ノードと同じ欄)を出す。
  //   並びは /drive/module_cmd と同じモジュールの番号(module_index)
  void publish_feedback(Clock::time_point now, bool active) {
    std_msgs::msg::Float64MultiArray st;
    st.data.assign(2 * kWheelCount, 0.0);
    std::array<int, 2 * kWheelCount> motor{};
    double fb_age = 0.0;
    bool drive_wait = false;
    for (int i = 0; i < kWheelCount; ++i) {
      const int k = p_.module_index[i];
      st.data[k] = heading_to_delta(units_[i]->heading_now());
      st.data[kWheelCount + k] = units_[i]->wheel_speed_mps();
      motor[k] = units_[i]->steer_state();
      motor[kWheelCount + k] = units_[i]->drive_state();
      fb_age = std::max(fb_age, units_[i]->feedback_age());
    }
    drive_wait = drive_waiting_;
    module_state_pub_->publish(st);

    if (now - last_status_ < std::chrono::duration<double>(0.2)) {
      return;
    }
    last_status_ = now;
    const bool armed = p_.module_cmd_mode ? auto_armed_ : (armed_ && r1_);
    std::string mode = "relax";
    std::string reason = started_ ? reason_ : "startup";
    if (active) {
      mode = hold_ ? "hold" : "run";
      reason = homing_active_ ? "homing" : (hold_ ? "freeze" : "");
    }
    double cmd_age = -1.0;
    if (p_.module_cmd_mode && module_cmd_received_) {
      cmd_age = seconds(now - module_cmd_time_);
    } else if (!p_.module_cmd_mode && joy_received_) {
      cmd_age = seconds(now - last_joy_time_);
    }
    bool homed = true;
    for (auto &u : units_) {
      homed = homed && u->homed();
    }
    std::string j = "{\"source\": \"infinite_drive\", \"command_source\": \"";
    j += p_.module_cmd_mode ? "module_cmd" : "joy";
    j += "\", \"mode\": \"" + mode + "\", \"reason\": ";
    j += reason.empty() ? "null" : "\"" + reason + "\"";
    j += std::string(", \"armed\": ") + (armed ? "true" : "false");
    j += std::string(", \"homed\": ") + (homed ? "true" : "false");
    j += ", \"pid\": " + std::to_string(::getpid()) +
         ", \"flags\": [], \"motor_status\": [";
    for (size_t n = 0; n < motor.size(); ++n) {
      j += (n ? ", " : "") + std::to_string(motor[n]);
    }
    j += "], \"others\": " + std::to_string(others_);
    j += std::string(", \"drive_wait\": ") + (drive_wait ? "true" : "false");
    char b[96];
    if (cmd_age >= 0.0) {
      std::snprintf(b, sizeof(b), ", \"cmd_age\": %.3f", cmd_age);
    } else {
      std::snprintf(b, sizeof(b), ", \"cmd_age\": null");
    }
    j += b;
    std::snprintf(b, sizeof(b), ", \"fb_age\": %.3f}", fb_age);
    j += b;
    std_msgs::msg::String out;
    out.data = j;
    hw_status_pub_->publish(out);
  }

  // 8台とも脱力を送ってからノードを終える
  void finish() {
    finished_ = true;
    for (int i = 0; i < 5; ++i) {
      for (auto &u : units_) {
        u->disable_and_send();
      }
      std::this_thread::sleep_for(20ms);
    }
    RCLCPP_INFO(get_logger(), "終わりました(8台とも脱力)");
    rclcpp::shutdown();
  }

  Params p_;
  std::vector<std::unique_ptr<Swerve1Unit>> units_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
      module_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr freeze_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr arm_srv_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr
      module_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hw_status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::PreShutdownCallbackHandle shutdown_cb_;
  // タイマー・joy・原点センサー・Ctrl+C時の処理が同時に動かないようにする鍵。finish()の中の
  // rclcpp::shutdown()が同じスレッドで終了処理(鍵を取る)を呼ぶので、recursive_mutexにしている。
  std::recursive_mutex mutex_;
  bool started_{false};
  bool finished_{false};
  Clock::time_point created_{};
  // PS4の入力
  double ls_x_{0.0};
  double ls_y_{0.0};
  double rs_x_{0.0};
  double r2_{0.0};
  bool r1_{false};
  bool r2_seen_released_{false};
  bool armed_{false};  // R1を一度離したか(起動直後・E-STOP後は押し直しが必要)
  bool estop_{false};
  bool joy_received_{false};
  JerkLimitedChassis
      profile_;  // 機体の速度の S 字(profile_enable の時だけ使う。使わない時は 0 のまま)
  // S 字で出した輪の速さがこれ以上の時は、その向きに車輪を向ける [m/s](TR と同じ。
  //   これ未満は向きが暴れる)
  static constexpr double kProfileSteerMinMps = 0.02;
  // 向きが変わる速さを足すのは、輪の速さがこれ以上の時だけ [m/s](遅いと分母が 0 に近づいて暴れる)
  static constexpr double kSteerFfMinMps = 0.05;
  bool triangle_prev_{false};
  // 自動の層の入力(command_source: module_cmd)
  std::array<double, 2 * kWheelCount> module_cmd_{};
  Clock::time_point module_cmd_time_{};
  bool module_cmd_received_{false};
  bool auto_armed_{false};  // 合図(~/arm)を受けて、止める理由が出ていない
  bool auto_arm_left_{false};  // auto_arm: まだ最初の合図をしていない
  bool arm_requested_{false};
  bool estop_seen_{false};
  Clock::time_point estop_time_{};
  bool freeze_{false};
  bool hold_{false};  // フリーズ中(駆動 0・向きを保つ)
  // 止めている理由(/hw/status の reason。仲介ノードと同じ言葉)
  std::string reason_{"startup"};
  int others_{0};  // serial_tx_<ID> のほかの送り手の数
  Clock::time_point others_checked_{};
  Clock::time_point last_status_{};
  // これより遅い輪は向きを変えない [m/s](仲介ノードの逆運動学の wheel_stop と同じ)
  static constexpr double kModuleStopMps = 1e-3;
  Clock::time_point last_joy_time_{};
  // 動き方
  bool was_active_{false};
  bool homing_requested_{false};  // △が押された
  bool auto_homing_pending_{
      false};  // 原点合わせがまだ成功していない(次にR1を押した時に行う)
  bool homing_active_{false};  // 4輪の原点合わせ中(最後に正面を向けるまで)
  bool homing_facing_{false};  // 原点が決まって、車輪を正面に向けている所
  Clock::time_point facing_started_{};
  Clock::time_point facing_aligned_since_{};
  double last_heading_{
      0.0};  // 最後に左スティックを倒した向き [rad](前 = 0、右 = +)
  bool drive_waiting_{false};
  Clock::time_point drive_wait_since_{};
  // ログ
  Clock::time_point last_print_{};
  Clock::time_point last_drive_print_{};
};

}  // namespace infinite_drive

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);

  // figletでノード名を表示
  std::string figletout = "figlet Infinite Drive";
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

  std::shared_ptr<infinite_drive::InfiniteDriveControl> node;
  try {
    node = std::make_shared<infinite_drive::InfiniteDriveControl>();
  } catch (const std::exception &e) {
    std::cerr << "infinite_drive を起動できません: " << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  exec.add_node(node);
  exec.spin();

  rclcpp::shutdown();
  return 0;
}
