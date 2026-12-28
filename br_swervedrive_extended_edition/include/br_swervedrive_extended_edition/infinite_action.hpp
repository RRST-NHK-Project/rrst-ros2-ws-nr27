#pragma once
/*
infinite_action : 独ステ4輪の部品(1輪の動き)。中身は src/infinite_action.cpp
  MotorHandle : モータ1台分の「リモコン」(指令を送る・状態を受け取る・位置をつなぎ合わせる)
  Swerve1Unit  : 1輪分(操舵 + 駆動 + 原点センサー)。原点合わせ・操舵・駆動・打ち消し・見張りの「見つける」まで。
                止める判断(8台とも脱力して終える)は、ノード本体(src/infinite_drive_node.cpp)が行う。
  Params      : config/infinite.yaml の値

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>

// ROS
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int16_multi_array.hpp>

#include "rclcpp/rclcpp.hpp"

// 自作
#include "br_swervedrive_extended_edition/infinite_tools.hpp"

namespace infinite_drive {

using std::chrono_literals::operator""ms;  // 20ms などの書き方だけ使う
using Clock = std::chrono::steady_clock;

// ---------------------------------------------------------------------
// config/infinite.yaml の値(このノードのパラメータ)
// ---------------------------------------------------------------------
struct Params {
  // 4輪の並びと番号
  std::array<int, kWheelCount> device_ids{};
  std::array<int, kWheelCount>
      origin_device_ids{};  // 原点センサーをつないだ ESP32(ふつうは device_ids と同じ)
  std::array<int, kWheelCount> steer_motor_numbers{};
  std::array<int, kWheelCount> drive_motor_numbers{};
  std::array<double, kWheelCount> steer_signs{};
  std::array<double, kWheelCount> drive_signs{};
  std::array<double, kWheelCount> origin_offset_rad{};
  std::array<double, kWheelCount> drive_coupling{};
  // 寸法
  double wheelbase_m = 0.0;
  double track_m = 0.0;
  double rotation_max_radps = 0.0;
  // 歯車
  double steer_gear = 0.0;
  double drive_gear = 0.0;  // drive_top_gear × drive_bevel_gear
  double drive_enc_ratio = 0.0;
  double wheel_radius_m = 0.0;
  // 速さ
  bool use_drive = true;
  double drive_max_mps = 0.0;
  double drive_accel_mps2 = 0.0;
  double driver_limit_radps = 0.0;
  double drive_max_radps =
      0.0;  // 計算: min(最高速度, ドライバの上限)[モータ rad/s]
  double drive_accel_radps2 = 0.0;  // 計算 [モータ rad/s^2]
  double steer_speed_radps = 0.0;  // 計算: 操舵モータの速さの上限 [rad/s]
  // 操舵の制御
  double steer_kp = 0.0;
  double steer_hold_tol_rad = 0.0;
  double align_tol_rad = 0.0;
  bool align_cos =
      false;  // true: 向きのずれの cos で駆動を絞る(false: align_tol_rad で切る)
  bool profile_enable = false;  // true: 機体の速度を S 字で上げ下げする
  double profile_accel_mps2 = 0.0;  // S 字の加速度の上限 [m/s^2]
  double profile_alpha_radps2 = 0.0;  // S 字の回転の角加速度の上限 [rad/s^2]
  bool steer_ff =
      false;  // true: S 字の速度と加速度から、車輪の向きが変わる速さを操舵に足す
  double profile_jerk_norm = 0.0;  // S 字の J/A [1/s]
  double reverse_threshold_rad = 0.0;
  // 指令の出どころ(command_source)。false = PS4(joy)、true = 自動の層の /drive/module_cmd
  bool module_cmd_mode = false;
  // 輪1〜輪4 が /drive/module_cmd の何番のモジュールか(dev_ws は 0 左前・1 左後・2 右後・3 右前)
  std::array<int, kWheelCount> module_index{0, 3, 1, 2};
  double module_cmd_timeout_sec =
      0.2;  // これより古い指令なら脱力して、次の合図まで止める
  bool auto_arm =
      false;  // true = 最初に 0 でない指令が来た時に、合図なしで動き始める(シム用)
  double estop_hold_sec =
      1.0;  // 非常停止を1通受けてから、押されているとみなす時間 [s]
  // 入力
  double stick_deadzone = 0.0;
  double rotation_deadzone = 0.0;
  double joy_timeout_sec = 0.0;
  double r2_on_threshold = 0.0;
  // 見張り
  double runaway_diff_radps = 0.0;
  double runaway_over_radps = 0.0;
  double runaway_hold_sec = 0.0;
  double stall_torque_nm = 0.0;
  double stall_vel_radps = 0.0;
  double stall_hold_sec = 0.0;
  double pos_wrap_rad = 0.0;
  double pos_jump_rad = 0.0;
  double pos_stuck_check_sec = 0.0;
  double pos_stuck_min_rad = 0.0;
  double pos_stuck_ratio = 0.0;
  double internal_pos_warn_rad = 0.0;
  double coupling_min_radps = 0.0;
  double coupling_hold_sec = 0.0;
  double drive_enable_warn_sec = 0.0;
  // 原点
  size_t origin_slot = 19;
  size_t origin_edge_pos_slot =
      17;  // ESP32 が端の瞬間の位置を入れる枠(0.001rad、±12.5rad)
  size_t origin_edge_seq_slot =
      18;  // ESP32 が端の番号を入れる枠(decode_edge_seq)
  double origin_edge_correct_max_radps =
      0.0;  // 端の位置が届く時に、補正してよい速さの上限(車輪の向き)
  int origin_empty = 1;
  int origin_detected = 2;
  double origin_timeout_sec = 0.0;
  double homing_fast_radps = 0.0;
  double homing_slow_radps = 0.0;
  double homing_backoff_rad = 0.0;
  double homing_settle_sec = 0.0;
  double homing_timeout_sec = 0.0;
  double homing_max_turns = 0.0;
  double origin_pass_min_radps = 0.0;
  double origin_correct_max_radps = 0.0;
  double origin_correct_max_deg = 0.0;
  double origin_delay_sec = 0.0;
  // 周期とログ
  double period_sec = 0.02;
  double startup_timeout_sec = 0.0;
  double status_log_period_sec = 0.0;
  double drive_log_period_sec = 0.0;
};

// ---------------------------------------------------------------------
// モータ1台分の「リモコン」。damiao/motorN/cmd に指令を送り、
// damiao/motorN/state から今の状態を受け取る(br_swervedrive と同じ)。
// ---------------------------------------------------------------------
class MotorHandle {
 public:
  MotorHandle(rclcpp::Node &node, int number, const Params &p);

  // ---- 指令を決める(実際に送るのは send()) ----
  void set_velocity(double radps) {
    cmd_ = {0.0f, static_cast<float>(radps), 0.0f};
  }
  void set_disable() { cmd_ = {-1.0f, 0.0f, 0.0f}; }

  // 今の指令を送る。タイマーから50回/秒で呼ぶ。
  void send();

  // ---- 今の状態 ----
  double position() const { return position_; }  // 位置[rad](±12.5radで一周)
  double position_unwrapped() const {
    return unwrapped_;
  }  // つなぎ合わせた位置[rad](何周でも)
  bool pos_jump() const { return pos_jump_; }  // 位置の数え間違いがあったか
  double pos_travel() const {
    return pos_travel_;
  }  // 位置の読みが動いた量の合計[rad](行きと戻りを足す)
  double vel_travel() const {
    return vel_travel_;
  }  // 速度の読みから見た、動いた量の合計[rad]
  double internal_pos() const {
    return internal_pos_;
  }  // モータ内部の位置[rad](不明ならNaN)
  double velocity() const { return velocity_; }  // 速度[rad/s]
  double torque() const { return torque_; }      // トルク[N・m]
  int state() const {
    return state_;
  }  // 0=脱力 1=有効 それ以外=故障(15=止めたまま)
  int number() const { return number_; }
  // モータから返事が届いているか(0.3秒以内に届いていて、帰還OK)
  bool ready() const {
    return feedback_ok_ && Clock::now() - last_state_time_ < 300ms;
  }
  // 帰還が0.5秒以上続けて届いているか(始める前の確認用。24Vを入れた直後の値を避ける)
  bool settled() const {
    return ready() && have_pos_ && Clock::now() - ok_since_ >= 500ms;
  }
  // 始める時に呼ぶ。ここまでの数え間違いの印を消し、以後はつなぎ合わせをやり直さない
  void lock_position();
  // 最後に帰還を受け取ってからの時間[s]
  double state_age() const {
    return std::chrono::duration<double>(Clock::now() - last_state_time_)
        .count();
  }

 private:
  int number_;
  const Params &p_;
  std::array<float, 3> cmd_{-1.0f, 0.0f, 0.0f};  // 最初は脱力
  double position_{0.0};
  double velocity_{0.0};
  double torque_{0.0};
  int state_{0};
  bool feedback_ok_{false};
  double internal_pos_{std::nan("")};
  bool have_pos_{false};
  double last_raw_pos_{0.0};
  double unwrapped_{0.0};
  bool pos_jump_{false};
  bool locked_{false};
  Clock::time_point ok_since_{};
  double pos_travel_{0.0};
  double vel_travel_{0.0};
  Clock::time_point last_state_time_{};
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr state_sub_;
};

// ---------------------------------------------------------------------
// 1輪分(操舵 + 駆動 + 原点センサー)。中身は br_swervedrive の infinite_ctrl_node
//   の1輪の制御と同じ。
// 止める判断(finish)はノード本体が行い、ここは「何が起きたか」を返すだけにする。
// ---------------------------------------------------------------------

class Swerve1Unit {
 public:
  enum class Homing { kIdle, kBackoff, kSeek };
  enum class HomingResult { kRunning, kDone, kFailed };

  Swerve1Unit(rclcpp::Node &node, const Params &p, int index,
              std::recursive_mutex &mutex);

  std::string name() const { return "輪" + std::to_string(index_ + 1); }
  int device_id() const { return p_.device_ids[index_]; }
  int origin_device_id() const { return p_.origin_device_ids[index_]; }
  // 原点センサーが、この輪の操舵モータと同じ ESP32 につながっているか。違う時は、ESP32 が記録した
  // 端の位置は別の輪のモータの位置なので使えない
  bool origin_on_own_board() const { return origin_device_id() == device_id(); }

  // ===================================================================
  // 起動・異常の確認
  // ===================================================================
  bool settled() const {
    return steer_.settled() && (!p_.use_drive || drive_.settled());
  }

  void start(Clock::time_point now);

  // 故障・返事の途絶なら説明を返す(なければ空)。操舵だけの時は駆動を見ない
  std::string fault() const;

  // 操舵の見張り: 位置の数え間違い・位置の読みの止まり・内部の位置の大きさ。
  //   止めるべきなら説明を返す
  std::string steer_watch(Clock::time_point now);

  // 駆動の暴走の見張り。速すぎるのは脱力中も見る。逆向きは駆動が有効な間だけ見る
  bool runaway(Clock::time_point now);

  // 駆動の固まりの見張り。駆動が有効なのに、大きな力を出したまま回っていない
  bool stall(Clock::time_point now);

  std::string drive_report() const;

  // ===================================================================
  // 脱力・動き始め
  // ===================================================================
  void deactivate();

  // 脱力中に手で回されているかもしれないので、今の向きから始める
  void activate();

  // ===================================================================
  // 原点合わせ(1輪の時と同じ手順)
  // ===================================================================
  bool origin_ok(Clock::time_point now) const;
  bool homed() const { return homed_; }
  bool homing() const { return homing_ != Homing::kIdle; }

  void start_homing(Clock::time_point now);

  // 中断・失敗: その場で止まる
  void stop_homing();

  // 1歩進める(50回/秒)。駆動は脱力のまま。失敗した時は reason に説明を入れる
  HomingResult homing_step(Clock::time_point now, std::string &reason);

  // ===================================================================
  // 走る時の1周期
  // ===================================================================
  // 向けたい向きを入れる(進む向きから120°を超えたら逆転。1輪の時と同じ)
  void set_heading(double heading);

  // 向きの目標からのずれ [rad、車輪の向き]
  double align_error() const {
    return std::abs(steer_pos() - steer_target_) / p_.steer_gear;
  }
  // 向きが目標に着いているか(車輪の向きで比べる)
  bool aligned() const { return align_error() < p_.align_tol_rad; }

  // この輪を回したい速さ [駆動モータ rad/s](逆転と駆動の符号を含む)。ratio = 上限に対する割合(0〜1)
  double drive_target_for(double ratio) const;

  bool drive_ready() const { return drive_.state() == 1; }

  // 駆動の指令を出す(操舵の指令の後に呼ぶ)。all_ready = 回したい輪の駆動の ESC が全部有効か
  void drive_step(double drive_target, bool all_ready, Clock::time_point now);

  // 目標の向きへ操舵する(走る時の速さの上限で)。ff_wheel_radps =
  //   足す速さ(車輪の向きが変わる速さ [rad/s]、
  // 機体の動きから計算した分。0 なら今までどおり P 制御だけ)
  void steer_to_target(double ff_wheel_radps = 0.0) {
    steer_output(p_.steer_speed_radps,
                 steer_sign_ * p_.steer_gear * ff_wheel_radps);
  }
  // 今の車輪の向き [rad](前 = 0、右 = +)
  double heading_now() const { return motor_to_wheel(steer_pos()); }
  // 駆動が車輪の進む向きへ出している力 [N](測ったトルク × 歯車の比 ÷ 車輪の半径)
  double drive_force_n() const {
    return drive_sign_ * drive_.torque() * p_.drive_gear / p_.wheel_radius_m;
  }
  // 今の車輪の速さ [m/s](heading_now の向きへ転がる速さ。負なら逆へ)。
  //   操舵で転がる分(drive_coupling の打ち消し)を引いた、駆動の帰還から出す
  double wheel_speed_mps() const;
  // モータの状態(0=脱力 1=有効 それ以外=故障)と、帰還の古さ [s](操舵だけの時は操舵だけ)
  int steer_state() const { return steer_.state(); }
  int drive_state() const { return drive_.state(); }
  double feedback_age() const {
    return p_.use_drive ? std::max(steer_.state_age(), drive_.state_age())
                        : steer_.state_age();
  }

  void send();

  // ===================================================================
  // ログ用
  // ===================================================================
  bool drive_enabled() const { return drive_enabled_; }
  std::string status() const;
  std::string drive_status() const;

  void disable_and_send();

 private:
  // 原点センサーの値を受け取る(serial_rx_<ID> の19番。1 = 空、2 = 原点)
  void sensor_callback(const std_msgs::msg::Int16MultiArray::SharedPtr msg);

  // 原点センサーの端を通るたびに、数えている位置とのずれをログに出し、
  //   原点の端をゆっくり通った時だけ直す
  // (1輪の時と同じ。反対の端はセンサーの幅を出すだけ)
  //   pos_at_edge = 端を通った時の操舵モータの位置(つなぎ合わせた値)。exact = ESP32
  //   が記録した位置か
  //   (false なら、PC で見積もった位置。遅れの分がずれる)
  void origin_pass(bool on, double pos_at_edge, bool exact);
  // 始めた後か(start() で操舵の位置を確定した後)
  bool started_flag() const { return stuck_check_time_ != Clock::time_point{}; }

  void homing_done(double edge_motor_pos, bool exact);

  // 操舵モータの今の位置[rad](つなぎ合わせた位置。何周でも)
  double steer_pos() const { return steer_.position_unwrapped(); }

  // 操舵に指令を出す(目標 steer_target_ へ向かう P 制御)。ff_radps =
  //   足す速度(原点合わせで一定の速さで回す時)
  void steer_output(double max_radps, double ff_radps = 0.0);
  void hold_steer() { steer_output(p_.steer_speed_radps); }

  double wheel_to_motor(double wheel_angle) const {
    return steer_zero_ + steer_sign_ * p_.steer_gear * wheel_angle;
  }
  double motor_to_wheel(double motor_pos) const {
    return steer_sign_ * (motor_pos - steer_zero_) / p_.steer_gear;
  }

  rclcpp::Node &node_;
  const Params &p_;
  int index_;
  std::recursive_mutex &mutex_;
  MotorHandle steer_;
  MotorHandle drive_;
  double steer_sign_;
  double drive_sign_;
  double origin_offset_rad_;
  double drive_coupling_;
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr origin_sub_;
  // 原点センサー・原点合わせ
  bool origin_valid_{false};
  bool origin_on_{false};
  Clock::time_point last_origin_time_{};
  Homing homing_{Homing::kIdle};
  bool homing_fine_{false};
  bool homed_{false};
  double homing_start_pos_{0.0};
  Clock::time_point homing_started_{};
  bool backoff_to_target_{false};
  double backoff_target_{0.0};
  bool settle_started_{false};
  Clock::time_point settle_since_{};
  double steer_origin_pos_{0.0};
  // ESP32 が記録した端の瞬間の位置(ファームが対応していれば。ブランチ
  //   feature/damiao-origin-edge-capture)
  bool edge_supported_{false};  // 端の番号が届いたことがあるか
  int edge_seen_seq_{-1};  // 最後に見た端の番号(−1 = まだ見ていない)
  bool edge_on_{false};  // 最後の端: true = 原点に入った
  double edge_pos_{0.0};  // 最後の端の位置(操舵モータ、つなぎ合わせた値)[rad]
  Clock::time_point edge_time_{};  // 最後の端を受け取った時刻
  Clock::time_point
      fine_seek_since_{};  // 原点合わせの「ゆっくり合わせ直し」を始めた時刻
  // 操舵
  double steer_zero_{0.0};
  double steer_target_{0.0};
  bool steer_reverse_{false};
  double steer_vel_cmd_{0.0};
  Clock::time_point stuck_check_time_{};
  double stuck_check_pos_travel_{0.0};
  double stuck_check_vel_travel_{0.0};
  // 駆動
  double drive_cmd_{0.0};
  double drive_out_{0.0};
  double coupling_cmd_{0.0};
  Clock::time_point coupling_until_{};
  bool drive_enabled_{false};
  bool runaway_watch_{false};
  Clock::time_point runaway_since_{};
  bool stall_watch_{false};
  Clock::time_point stall_since_{};
};

}  // namespace infinite_drive
