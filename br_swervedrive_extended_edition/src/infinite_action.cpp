/*
infinite_action : 独ステ4輪の部品(1輪の動き)の中身。説明は include/br_swervedrive_extended_edition/infinite_action.hpp
  中身は br_swervedrive の infinite_ctrl_node(1輪)の制御と同じ。

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/

#include <algorithm>
#include <cstdio>
#include <functional>

// 自作
#include "br_swervedrive_extended_edition/infinite_action.hpp"

namespace infinite_drive {

// 「異常」が hold_sec 続いたら true を返す見張りの共通部分
static bool held_for(bool abnormal, bool &watching, Clock::time_point &since,
                     Clock::time_point now, double hold_sec) {
  if (!abnormal) {
    watching = false;
    return false;
  }
  if (!watching) {
    watching = true;
    since = now;
  }
  return now - since >= std::chrono::duration<double>(hold_sec);
}

// ---------------------------------------------------------------------
// MotorHandle(モータ1台分)
// ---------------------------------------------------------------------
MotorHandle::MotorHandle(rclcpp::Node &node, int number, const Params &p)
    : number_(number), p_(p) {
  const std::string prefix = "damiao/motor" + std::to_string(number);
  cmd_pub_ = node.create_publisher<std_msgs::msg::Float32MultiArray>(
      prefix + "/cmd", 10);
  state_sub_ = node.create_subscription<std_msgs::msg::Float32MultiArray>(
      prefix + "/state", 10,
      [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() >= 6) {
          const auto t = Clock::now();
          const bool ok = msg->data[4] > 0.5f;
          // 始める前(locked_ でない間)は、帰還が無い・途切れた後の値でつなぎ合わせない。
          // ノードを起動してからESCの24Vを入れると、帰還が無い間の値(0など)から、電源が入った
          // ESCの本当の位置へ一気に飛ぶため、ここでつなぎ合わせをやり直す。
          if (!locked_ &&
              (!ok || (have_pos_ && t - last_state_time_ > 100ms))) {
            have_pos_ = false;
            ok_since_ = t;
          }
          if (ok && !feedback_ok_) {
            ok_since_ = t;  // 帰還が来始めた時刻
          }
          position_ = msg->data[0];
          if (!ok && !locked_) {
            // 帰還が無い時の値は使わない(次に帰還が来た時に、そこからつなぎ合わせる)
          } else if (!have_pos_) {
            unwrapped_ = position_;
            have_pos_ = true;
          } else {
            double d = position_ - last_raw_pos_;
            if (d > p_.pos_wrap_rad) {
              d -= 2.0 * p_.pos_wrap_rad;
            } else if (d < -p_.pos_wrap_rad) {
              d += 2.0 * p_.pos_wrap_rad;
            }
            if (std::abs(d) > p_.pos_jump_rad) {
              pos_jump_ = true;  // 帰還が抜けた・数え間違い
            }
            unwrapped_ += d;
            // 動いた量を、位置の読みと速度の読みで別々に足し合わせる(比べて、
            //   位置の読みが止まっていないかを見る)。
            // 向きを反転しても打ち消し合わないように、向きを付けずに足す
            pos_travel_ += std::abs(d);
            const double dt =
                std::chrono::duration<double>(t - last_state_time_).count();
            vel_travel_ += std::abs(msg->data[1]) * std::clamp(dt, 0.0, 0.1);
          }
          last_raw_pos_ = position_;
          velocity_ = msg->data[1];
          torque_ = msg->data[2];
          state_ = static_cast<int>(msg->data[3]);
          feedback_ok_ = ok;
          internal_pos_ = msg->data[5];
          last_state_time_ = t;
        }
      });
}

// 今の指令を送る。タイマーから50回/秒で呼ぶ。
void MotorHandle::send() {
  std_msgs::msg::Float32MultiArray msg;
  msg.data = {cmd_[0], cmd_[1], cmd_[2]};
  cmd_pub_->publish(msg);
}

// 始める時に呼ぶ。ここまでの数え間違いの印を消し、以後はつなぎ合わせをやり直さない
void MotorHandle::lock_position() {
  locked_ = true;
  pos_jump_ = false;
}

// ---------------------------------------------------------------------
// Swerve1Unit(1輪分)
// ---------------------------------------------------------------------
Swerve1Unit::Swerve1Unit(rclcpp::Node &node, const Params &p, int index,
                         std::recursive_mutex &mutex)
    : node_(node),
      p_(p),
      index_(index),
      mutex_(mutex),
      steer_(node, p.steer_motor_numbers[index], p),
      drive_(node, p.drive_motor_numbers[index], p),
      steer_sign_(p.steer_signs[index]),
      drive_sign_(p.drive_signs[index]),
      origin_offset_rad_(p.origin_offset_rad[index]),
      drive_coupling_(p.drive_coupling[index]) {
  // ros2canからSubscribe(原点センサー。センサーをつないだ ESP32 が serial_rx_<ID> の19番に入れる)
  origin_sub_ = node.create_subscription<std_msgs::msg::Int16MultiArray>(
      "serial_rx_" + std::to_string(p.origin_device_ids[index]), 10,
      std::bind(&Swerve1Unit::sensor_callback, this, std::placeholders::_1));
}

void Swerve1Unit::start(Clock::time_point now) {
  steer_.lock_position();
  drive_.lock_position();
  steer_zero_ = steer_pos();  // 起動時の向きを「スティック上」にする
  steer_target_ = steer_zero_;
  stuck_check_time_ = now;
  stuck_check_pos_travel_ = steer_.pos_travel();
  stuck_check_vel_travel_ = steer_.vel_travel();
}

// 故障・返事の途絶なら説明を返す(なければ空)。操舵だけの時は駆動を見ない
std::string Swerve1Unit::fault() const {
  const bool drive_bad =
      p_.use_drive && (drive_.state() > 1 || !drive_.ready());
  if (steer_.state() > 1 || !steer_.ready() || drive_bad) {
    char b[128];
    std::snprintf(b, sizeof(b),
                  "%sで故障または返事の途絶を検出しました(状態 操舵%d 駆動%d)",
                  name().c_str(), steer_.state(), drive_.state());
    return b;
  }
  return "";
}

// 操舵の見張り: 位置の数え間違い・位置の読みの止まり・内部の位置の大きさ。止めるべきなら説明を返す
std::string Swerve1Unit::steer_watch(Clock::time_point now) {
  if (steer_.pos_jump()) {
    return name() +
           "の操舵の位置を数え間違えました(帰還の抜け・速すぎる回転)"
           "。原点が分からなくなりました";
  }
  if (now - stuck_check_time_ >=
      std::chrono::duration<double>(p_.pos_stuck_check_sec)) {
    const double dv = steer_.vel_travel() -
                      stuck_check_vel_travel_;  // 速度の読みから見た、動いた量
    const double dp =
        steer_.pos_travel() - stuck_check_pos_travel_;  // 位置の読みが動いた量
    if (dv > p_.pos_stuck_min_rad && dp < p_.pos_stuck_ratio * dv) {
      char b[256];
      std::snprintf(b, sizeof(b),
                    "%sの操舵の位置の読みが、速度の読みと合いません(動いた量: "
                    "速度から%.2frad、位置は%.2frad)。"
                    "ESCの電源を入れ直してください(内部の位置 %+.1frad)",
                    name().c_str(), dv, dp, steer_.internal_pos());
      return b;
    }
    stuck_check_time_ = now;
    stuck_check_pos_travel_ = steer_.pos_travel();
    stuck_check_vel_travel_ = steer_.vel_travel();
  }
  if (!std::isnan(steer_.internal_pos()) &&
      std::abs(steer_.internal_pos()) > p_.internal_pos_warn_rad) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 10000,
                         "%sの操舵の内部の位置が%+.0fradです(±%.0fradを超えた)"
                         "。止めてESCの電源を入れ直してください",
                         name().c_str(), steer_.internal_pos(),
                         p_.internal_pos_warn_rad);
  }
  return "";
}

// 駆動の暴走の見張り。速すぎるのは脱力中も見る。逆向きは駆動が有効な間だけ見る
bool Swerve1Unit::runaway(Clock::time_point now) {
  if (!drive_.ready()) {
    return false;
  }
  const double v = drive_.velocity();
  const bool opposite = drive_enabled_ &&
                        std::abs(v - drive_out_) >= p_.runaway_diff_radps &&
                        v * drive_out_ <= 0.0;
  const bool too_fast =
      std::abs(v) > p_.drive_max_radps + p_.runaway_over_radps;
  return held_for(opposite || too_fast, runaway_watch_, runaway_since_, now,
                  p_.runaway_hold_sec);
}

// 駆動の固まりの見張り。駆動が有効なのに、大きな力を出したまま回っていない
bool Swerve1Unit::stall(Clock::time_point now) {
  const bool stalled = drive_enabled_ &&
                       std::abs(drive_.torque()) >= p_.stall_torque_nm &&
                       std::abs(drive_.velocity()) < p_.stall_vel_radps;
  return held_for(stalled, stall_watch_, stall_since_, now, p_.stall_hold_sec);
}

std::string Swerve1Unit::drive_report() const {
  char b[192];
  std::snprintf(b, sizeof(b),
                "%s 駆動 指令%+.2frad/s 実速度%+.2frad/s トルク%+.2fN・m",
                name().c_str(), drive_out_, drive_.velocity(), drive_.torque());
  return b;
}

// ===================================================================
// 脱力・動き始め
// ===================================================================
void Swerve1Unit::deactivate() {
  steer_.set_disable();
  drive_.set_disable();
  drive_cmd_ = 0.0;
  drive_out_ = 0.0;
  coupling_cmd_ = 0.0;
  coupling_until_ = {};
  drive_enabled_ = false;
  stall_watch_ = false;
  steer_vel_cmd_ = 0.0;
  homing_ = Homing::kIdle;
}

// 脱力中に手で回されているかもしれないので、今の向きから始める。
// 逆転しているかは覚えたままにする(消すと、スティックを倒さずR2を押した時に、
//   輪ごとに逆向きに駆動してしまう)
void Swerve1Unit::activate() { steer_target_ = steer_pos(); }

// ===================================================================
// 原点合わせ(1輪の時と同じ手順)
// ===================================================================
bool Swerve1Unit::origin_ok(Clock::time_point now) const {
  return origin_valid_ &&
         now - last_origin_time_ <
             std::chrono::duration<double>(p_.origin_timeout_sec);
}

void Swerve1Unit::start_homing(Clock::time_point now) {
  homing_ = origin_on_ ? Homing::kBackoff : Homing::kSeek;
  homing_fine_ = false;  // まず速く探す
  backoff_to_target_ = false;
  settle_started_ = false;
  homing_started_ = now;
  homing_start_pos_ = steer_pos();
  steer_target_ = steer_pos();
}

// 中断・失敗: その場で止まる
void Swerve1Unit::stop_homing() {
  homing_ = Homing::kIdle;
  steer_target_ = steer_pos();
}

// 1歩進める(50回/秒)。駆動は脱力のまま。失敗した時は reason に説明を入れる
Swerve1Unit::HomingResult Swerve1Unit::homing_step(Clock::time_point now,
                                                   std::string &reason) {
  drive_cmd_ = 0.0;
  drive_out_ = 0.0;
  coupling_cmd_ = 0.0;
  drive_enabled_ = false;
  drive_.set_disable();
  if (homing_ == Homing::kIdle) {
    hold_steer();  // 終わった輪は、ほかの輪が終わるまでその場で待つ
    return homed_ ? HomingResult::kDone : HomingResult::kFailed;
  }
  if (!origin_ok(now)) {
    reason = name() +
             "の原点センサーの値が届かなくなりました("
             "ros2can・ESP32のファームを確認)";
    return HomingResult::kFailed;
  }
  if (now - homing_started_ >
      std::chrono::duration<double>(p_.homing_timeout_sec)) {
    reason = name() + "の原点合わせに時間がかかりすぎました";
    return HomingResult::kFailed;
  }
  // 1回(1周期)で目標を動かす量はモータの値で。原点を決める「ゆっくり合わせ直し」の時だけ遅くする
  const double speed = (homing_ == Homing::kSeek && homing_fine_)
                           ? p_.homing_slow_radps
                           : p_.homing_fast_radps;
  const double step = speed * p_.steer_gear * p_.period_sec;
  const double move =
      steer_sign_ * speed * p_.steer_gear;  // 回す時の速さ(モータ、+向き)
  double ff = 0.0;  // 足す速度(止まって待つ時は0)
  switch (homing_) {
    case Homing::kBackoff:  // −向きに戻る
      if (backoff_to_target_) {
        // 見つけた後: 決めた所まで戻ったら止まり、センサーの値が追いつくまで待つ
        // (遅れて届く値は、行き過ぎた先の「OFF」のことがあるので、動いている間は信じない)
        if (steer_sign_ * (steer_pos() - backoff_target_) > 0.0) {
          steer_target_ -= steer_sign_ * step;
          ff = -move;
          settle_started_ = false;
          break;
        }
        if (!settle_started_) {
          settle_started_ = true;
          settle_since_ = now;
        }
        if (now - settle_since_ <
            std::chrono::duration<double>(p_.homing_settle_sec)) {
          break;  // 止まって待つ
        }
        backoff_to_target_ = false;  // 待った後の値で決める(ONならさらに戻る)
        settle_started_ = false;
      }
      if (!origin_on_) {
        homing_ = Homing::kSeek;
        if (homing_fine_) {
          fine_seek_since_ =
              now;  // ここから後に届いた「原点に入った端」を原点にする
        }
      } else {
        steer_target_ -= steer_sign_ * step;
        ff = -move;
      }
      break;
    case Homing::kSeek:  // +向きに回して、ONになる所を探す
      if (origin_on_) {
        if (homing_fine_) {
          // ESP32 が「原点に入った端」の位置を記録していれば、それを原点にする(遅れが無い)。
          // 無ければ(古いファーム)、今の位置(遅れの分だけ先へ進んでいる)
          const bool exact = edge_supported_ && edge_on_ &&
                             edge_time_ >= fine_seek_since_ &&
                             fine_seek_since_ != Clock::time_point{};
          homing_done(exact ? edge_pos_ : steer_pos(), exact);
          return HomingResult::kDone;
        }
        // 速く回していたので少し行き過ぎている → ゆっくり抜けてから合わせ直す
        homing_fine_ = true;
        homing_ = Homing::kBackoff;
        steer_target_ = steer_pos();
        backoff_target_ =
            steer_pos() - steer_sign_ * p_.steer_gear * p_.homing_backoff_rad;
        backoff_to_target_ = true;
        break;
      }
      steer_target_ += steer_sign_ * step;
      ff = move;
      break;
    case Homing::kIdle:
      break;
  }
  // 端は無いので、回した量で決める
  if (std::abs(steer_pos() - homing_start_pos_) >
      p_.homing_max_turns * 2.0 * M_PI * p_.steer_gear) {
    reason = name() +
             "の車輪を回しても、原点センサーが見つかりませんでした("
             "センサーの位置・黒線・電源を確認)";
    return HomingResult::kFailed;
  }
  // 目標は今の位置から離れすぎないようにする(モータが追いつかない時に先へ行かない)
  const double max_lead = 5.0 * step;
  steer_target_ =
      std::clamp(steer_target_, steer_pos() - max_lead, steer_pos() + max_lead);
  steer_output(2.0 * speed * p_.steer_gear, ff);
  return HomingResult::kRunning;
}

// ===================================================================
// 走る時の1周期
// ===================================================================
// 向けたい向きを入れる(進む向きから120°を超えたら逆転。1輪の時と同じ)
void Swerve1Unit::set_heading(double heading) {
  const double cur = motor_to_wheel(steer_target_);
  const TurnResult r =
      decide_turn(cur, steer_reverse_, heading, p_.reverse_threshold_rad);
  if (r.flipped) {
    RCLCPP_INFO(node_.get_logger(),
                "[逆転] %s: "
                "進む向きから%+.0f°の向きを指令されたので、車輪を%sにして%+."
                "0f°だけ旋回します",
                name().c_str(), r.request * 180.0 / M_PI,
                r.reversed ? "逆転" : "正転", (r.target - cur) * 180.0 / M_PI);
  }
  steer_reverse_ = r.reversed;
  steer_target_ = wheel_to_motor(r.target);
}

// この輪を回したい速さ [駆動モータ rad/s](逆転と駆動の符号を含む)。ratio = 上限に対する割合(0〜1)
double Swerve1Unit::drive_target_for(double ratio) const {
  return drive_sign_ * (steer_reverse_ ? -1.0 : 1.0) * ratio *
         p_.drive_max_radps;
}

// 駆動の指令を出す(操舵の指令の後に呼ぶ)。all_ready = 回したい輪の駆動の ESC が全部有効か
void Swerve1Unit::drive_step(double drive_target, bool all_ready,
                             Clock::time_point now) {
  // 操舵と駆動のつながりの打ち消し: 車輪の向きが変わる速さ × drive_coupling を駆動に足す
  const double steer_wheel_radps =
      steer_sign_ * steer_.velocity() / p_.steer_gear;
  coupling_cmd_ = p_.use_drive ? drive_coupling_ * steer_wheel_radps : 0.0;
  if (std::abs(coupling_cmd_) >= p_.coupling_min_radps) {
    coupling_until_ =
        now + std::chrono::duration_cast<Clock::duration>(
                  std::chrono::duration<double>(p_.coupling_hold_sec));
  }
  const bool coupling_active =
      p_.use_drive && drive_coupling_ != 0.0 && now < coupling_until_;
  const bool drive_wanted = drive_target != 0.0;

  // 打ち消しの分の余裕を取る: 合計が上限を超えそうな時だけ、走る分を下げる
  const double coupling_now = coupling_active ? coupling_cmd_ : 0.0;
  const double limited =
      limit_for_coupling(drive_target, coupling_now, p_.driver_limit_radps);
  if (limited != drive_target) {
    RCLCPP_INFO_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 1000,
        "[駆動] %s: 打ち消しの分(%+.2frad/s)の余裕を取るため、駆動を%+.2f → "
        "%+.2frad/sに下げています",
        name().c_str(), coupling_now, drive_target, limited);
    drive_target = limited;
  }
  // 加速度を制限して、指令を急に変えない(前進⇔後退も必ずゆっくり0を通る)。
  // 駆動の ESC が有効になるまでは0のまま待つ(4輪とも有効になってから、そろって加速する)
  if (!all_ready || !drive_ready()) {
    drive_cmd_ = 0.0;
  } else {
    drive_cmd_ =
        ramp(drive_cmd_, drive_target, p_.drive_accel_radps2 * p_.period_sec);
  }
  // 駆動は「回したい間(ESCが有効になるのを待つ間を含む)」と「打ち消す間」だけ有効にする
  drive_enabled_ =
      p_.use_drive && (drive_wanted || drive_cmd_ != 0.0 || coupling_active);
  if (drive_enabled_) {
    drive_out_ = drive_cmd_ + (coupling_active ? coupling_cmd_ : 0.0);
    drive_.set_velocity(drive_out_);
  } else {
    drive_out_ = 0.0;
    drive_.set_disable();
  }
}

double Swerve1Unit::wheel_speed_mps() const {
  if (!p_.use_drive) {
    return 0.0;
  }
  const double steer_wheel_radps =
      steer_sign_ * steer_.velocity() / p_.steer_gear;
  const double roll_radps =
      drive_.velocity() - drive_coupling_ * steer_wheel_radps;
  return drive_sign_ * roll_radps / p_.drive_gear * p_.wheel_radius_m;
}

void Swerve1Unit::send() {
  steer_.send();
  drive_.send();
}

std::string Swerve1Unit::status() const {
  char b[200];
  std::snprintf(b, sizeof(b),
                "%s 目標%+7.1f°%s 今%+7.1f° 操舵指令%+5.1f "
                "車輪%+5.2f/%+5.2frad/s 状態%d/%d 原点%s%s",
                name().c_str(), motor_to_wheel(steer_target_) * 180.0 / M_PI,
                steer_reverse_ ? "(逆)" : "",
                motor_to_wheel(steer_pos()) * 180.0 / M_PI, steer_vel_cmd_,
                drive_cmd_ / p_.drive_gear, drive_.velocity() / p_.drive_gear,
                steer_.state(), drive_.state(),
                !origin_valid_ ? "なし" : (origin_on_ ? "ON" : "OFF"),
                homing() ? "(合わせ中)" : (homed_ ? "(済)" : ""));
  return b;
}

std::string Swerve1Unit::drive_status() const {
  char b[128];
  std::snprintf(b, sizeof(b),
                "%s 指令%+5.2f(打消%+5.2f) 実%+6.2f トルク%+5.2f 状態%d",
                name().c_str(), drive_out_, drive_out_ - drive_cmd_,
                drive_.velocity(), drive_.torque(), drive_.state());
  return b;
}

void Swerve1Unit::disable_and_send() {
  steer_.set_disable();
  drive_.set_disable();
  send();
}

// 原点センサーの値を受け取る(serial_rx_<ID> の19番。1 = 空、2 = 原点)
void Swerve1Unit::sensor_callback(
    const std_msgs::msg::Int16MultiArray::SharedPtr msg) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (msg->data.size() <= p_.origin_slot) {
    return;
  }
  const auto now = Clock::now();
  // ESP32 が記録した端の瞬間の位置(18番の番号が変わったら、17番の位置を読む)。
  // 起動した時にもう入っている番号は、前の端なので使わない。
  // センサーが別の輪の ESP32 につながっている時は、
  //   その輪のモータの位置なので使わない(下の見積もりを使う)
  if (origin_on_own_board() &&
      msg->data.size() >
          std::max(p_.origin_edge_pos_slot, p_.origin_edge_seq_slot)) {
    const int seq_raw = msg->data[p_.origin_edge_seq_slot];
    const EdgeSeq e = decode_edge_seq(seq_raw);
    if (e.valid) {
      edge_supported_ = true;
      if (edge_seen_seq_ >= 0 && seq_raw != edge_seen_seq_) {
        const double raw_pos = msg->data[p_.origin_edge_pos_slot] * 0.001;
        edge_on_ = e.on;
        edge_pos_ = unwrap_near(steer_pos(), steer_.position(), raw_pos,
                                p_.pos_wrap_rad);
        edge_time_ = now;
        origin_pass(e.on, edge_pos_, true);
      }
      edge_seen_seq_ = seq_raw;
    }
  }
  const int raw = msg->data[p_.origin_slot];
  if (raw != p_.origin_empty && raw != p_.origin_detected) {
    origin_valid_ = false;  // 0 = 原点センサーを読まないファーム
    return;
  }
  const bool on = (raw == p_.origin_detected);
  if (!edge_supported_ && origin_ok(now) && on != origin_on_) {
    // 端の位置を送らない(古い)ファームか、センサーが別の輪の ESP32 にある時:
    //   切り替わりに気づいた時の位置から見積もる。
    // 位置の帰還は20msごとなので、最後に届いてからの分を速さで足して、端を通った時の位置にする
    const double pos_est =
        steer_pos() +
        steer_.velocity() * std::clamp(steer_.state_age(), 0.0, 0.05);
    origin_pass(on, pos_est, false);
  }
  origin_on_ = on;
  origin_valid_ = true;
  last_origin_time_ = now;
}

// 原点センサーの端を通るたびに、数えている位置とのずれをログに出し、
//   原点の端をゆっくり通った時だけ直す
// (1輪の時と同じ。反対の端はセンサーの幅を出すだけ)
void Swerve1Unit::origin_pass(bool on, double pos_at_edge, bool exact) {
  if (!started_flag() || !homed_ || homing()) {
    return;
  }
  const double wheel_radps = steer_sign_ * steer_.velocity() / p_.steer_gear;
  if (std::abs(wheel_radps) < p_.origin_pass_min_radps) {
    return;  // ほぼ止まっている(端の上で揺れている)時は出さない
  }
  const bool plus = wheel_radps > 0.0;
  const double per_turn = 2.0 * M_PI * p_.steer_gear;
  const double from_origin = pos_at_edge - steer_origin_pos_;
  const double turns = std::round(from_origin / per_turn);
  const double deg_per_motor = steer_sign_ / p_.steer_gear * 180.0 / M_PI;
  const double speed_dps = wheel_radps * 180.0 / M_PI;
  if (on == plus) {
    const double err_motor = std::remainder(from_origin, per_turn);
    const double err_deg = err_motor * deg_per_motor;
    // 見積もった位置の時だけ、遅れの分を引く。原点合わせの時も homing_slow_radps で回って遅れて
    // 気づいているので、速さの差 × 遅れ だけを引く。ESP32 が記録した位置には遅れが無い
    const double delay_motor =
        exact ? 0.0
              : (steer_.velocity() -
                 steer_sign_ * p_.homing_slow_radps * p_.steer_gear) *
                    p_.origin_delay_sec;
    const double delta_motor = err_motor - delay_motor;
    const double delta_deg = delta_motor * deg_per_motor;
    // ESP32 が記録した位置なら、速く通った時も直してよい(上限は origin_edge_correct_max_radps)
    const bool slow =
        std::abs(wheel_radps) <= (exact ? p_.origin_edge_correct_max_radps
                                        : p_.origin_correct_max_radps);
    // センサーが別の輪の ESP32 にある時は、見積もりの遅れでずれるので、ログに出すだけで直さない
    const bool can_correct = origin_on_own_board();
    const bool small = std::abs(delta_deg) <= p_.origin_correct_max_deg;
    RCLCPP_INFO(node_.get_logger(),
                "[原点の通過] %s %s(%s向き・原点の端) %+.0f周目 "
                "ずれ%+6.2f°(遅れを引いて%+6.2f°) "
                "速さ%+6.0f°/s(遅れだとすると%+5.0fms) 内部の位置%+.1frad %s%s",
                name().c_str(), on ? "OFF→ON" : "ON→OFF", plus ? "+" : "−",
                turns, err_deg, delta_deg, speed_dps,
                err_deg / speed_dps * 1000.0, steer_.internal_pos(),
                exact ? "[ESP32の記録]" : "[見積もり]",
                !can_correct ? "(センサーが別の基板なので直さない)"
                             : (!slow ? "(速いので直さない)" : ""));
    if (!can_correct) {
      return;
    }
    if (slow && small) {
      steer_origin_pos_ += delta_motor;
      steer_zero_ += delta_motor;
      RCLCPP_INFO(node_.get_logger(), "[原点の補正] %s ずれ%+.2f°を直しました",
                  name().c_str(), delta_deg);
    } else if (slow) {
      RCLCPP_WARN(node_.get_logger(),
                  "[原点の補正] %s "
                  "ずれ%+.2f°が大きすぎる(±%.1f°を超えた)ので直しません。"
                  "△で原点合わせをやり直してください",
                  name().c_str(), delta_deg, p_.origin_correct_max_deg);
    }
  } else {
    double width_deg = std::fmod(from_origin * deg_per_motor, 360.0);
    if (width_deg < 0.0) {
      width_deg += 360.0;
    }
    RCLCPP_INFO(node_.get_logger(),
                "[原点の通過] %s %s(%s向き・反対の端) 原点からの幅%6.2f° "
                "速さ%+6.0f°/s %s",
                name().c_str(), on ? "OFF→ON" : "ON→OFF", plus ? "+" : "−",
                width_deg, speed_dps, exact ? "[ESP32の記録]" : "[見積もり]");
  }
}

void Swerve1Unit::homing_done(double edge_motor_pos, bool exact) {
  // 見つけた所の車輪の向きが origin_offset になるように、スティックの「上」を決め直す
  steer_zero_ =
      edge_motor_pos - steer_sign_ * p_.steer_gear * origin_offset_rad_;
  steer_origin_pos_ = edge_motor_pos;
  steer_target_ = edge_motor_pos;  // その場で止まる
  steer_reverse_ = false;
  homing_ = Homing::kIdle;
  homed_ = true;
  RCLCPP_INFO(node_.get_logger(),
              "%s 原点合わせができました(センサーの位置 モータ%+.3frad = "
              "車輪%+.1f°、%s。今の位置との差 %+.2f°)",
              name().c_str(), edge_motor_pos, origin_offset_rad_ * 180.0 / M_PI,
              exact ? "ESP32が記録した端の位置" : "気づいた時の位置",
              (steer_pos() - edge_motor_pos) * steer_sign_ / p_.steer_gear *
                  180.0 / M_PI);
}

// 操舵に指令を出す(目標 steer_target_ へ向かう P 制御)。ff_radps =
//   足す速度(原点合わせで一定の速さで回す時)
void Swerve1Unit::steer_output(double max_radps, double ff_radps) {
  const double err = steer_target_ - steer_pos();
  double v = ff_radps + p_.steer_kp * err;
  if (ff_radps == 0.0 && std::abs(err) < p_.steer_hold_tol_rad) {
    v = 0.0;
  }
  steer_vel_cmd_ = std::clamp(v, -max_radps, max_radps);
  steer_.set_velocity(steer_vel_cmd_);
}

}  // namespace infinite_drive
