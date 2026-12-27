#pragma once
/*
reach_tools : 段差昇降の、ROS に依存しない計算と判断(test/test_reach_tools.cpp で確かめる)
  LiftProfile : 指令する高さを、速さと加速度の上限を守って進める
  LegSequence : 4本の脚を動かす順番。倒れる順番(後ろを先に縮めるなど)は受け付けない
  DriveLogic  : 推進してよいかの判断と、速度のなまし
  LiftProfile と DriveLogic の計算は br_reach_for_l2_extended_edition(1ユニット)と同じ。

高さの決まり: 脚が縮みきった位置 = 0、伸びる向きが + [m]。
角度の決まり: ピニオン(= AK の出力軸。直結)の回転角 [deg]。

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/

namespace reach_complete {

constexpr int kUnitCount = 4;      // ユニット1=左前 2=右前 3=左後 4=右後(配列の 0〜3)
constexpr int kFrontUnitCount = 2; // 先頭からこの数が前の脚(残りが後ろ)

// 高さ[m] ⇔ 角度[deg]
//   pitch_radius_m は基準ピッチ円の半径(モジュール × 歯数 ÷ 2)。転位歯車でも、1回転でラックが進む距離は
//   2π × 基準ピッチ円の半径 で変わらないので、転位後の軸間の距離は使わない
double height_to_deg(double height, double pitch_radius_m);
double deg_to_height(double deg, double pitch_radius_m);

// L2 の押し込み(0〜1)→ 速度[rad/s]。遊びの端で0から始まるように詰める
double trigger_to_velocity(double trigger, double deadzone, double max_vel);

// ---------------------------------------------------------------------
// 指令する高さを、速さと加速度の上限を守って少しずつ進める。
// AK の位置制御は目標へ一気に動くので、目標のほうをゆっくり動かすために使う。
// ---------------------------------------------------------------------
class LiftProfile {
public:
    LiftProfile(double max_vel, double max_acc)
        : max_vel_(max_vel), max_acc_(max_acc) {}

    void reset(double height);              // 今の高さを height にして、止まった状態から始め直す
    void move_to(double target, double dt); // 目標 target へ dt[s] 分だけ進める
    void stop(double dt);                   // 減速して止まる

    double height() const { return height_; }                                 // [m]
    double velocity() const { return vel_; }                                  // [m/s]
    bool at(double target) const { return height_ == target && vel_ == 0.0; } // target で止まっているか

private:
    void advance(double wanted_vel, double dt);

    double max_vel_;
    double max_acc_;
    double height_{0.0};
    double vel_{0.0};
};

// ---------------------------------------------------------------------
// 4本の脚を動かす順番。前の2本と後ろの2本を、それぞれ1つの目標の高さで動かす。
//   4本とも伸ばす → 前進 → 前を縮める → 前進 → 後ろを縮める
// ---------------------------------------------------------------------
enum class Command {
    kHold,      // その場で止まる
    kUp,        // 伸ばす
    kAllDown,   // 4本そろえて縮める(地面へ戻る)
    kFrontDown, // 前だけ縮める
    kRearDown,  // 後ろだけ縮める
};

class LegSequence {
public:
    // top・bottom: 伸ばした時・縮めた時の高さ[m]
    LegSequence(double max_vel, double max_acc, double top, double bottom)
        : front_(max_vel, max_acc), rear_(max_vel, max_acc), top_(top), bottom_(bottom) {}

    // 今その操作を受け付けられない理由。受け付けられるなら nullptr
    const char *refuse(Command c) const;

    // 1周期分進める。受け付けられない操作は kHold と同じ
    void update(Command c, double dt);
    void reset(double height);

    // ○ボタンで次に行う操作。4本伸ばす → 前を縮める → 後ろを縮める → 4本伸ばす → …
    // 今の操作が終わっていなければ、同じ操作の続きを返す(順番を飛ばさない)
    Command next() const;
    // 何番目の操作か。0 = 下がったまま、1 = 4本伸ばす、2 = 前を縮める、3 = 後ろを縮める
    int step_number() const;

    double front() const { return front_.height(); } // [m]
    double rear() const { return rear_.height(); }   // [m]
    bool front_top() const { return front_.at(top_); }
    bool rear_top() const { return rear_.at(top_); }
    bool front_down() const { return front_.height() <= bottom_ && front_.velocity() == 0.0; }
    bool rear_down() const { return rear_.height() <= bottom_ && rear_.velocity() == 0.0; }

    // 推進してよい姿勢か。4本とも伸ばしきった時か、前だけ縮めきった時
    bool drive_ok() const { return rear_top() && (front_top() || front_down()); }

private:
    bool level() const;
    void step(LiftProfile &leg, bool moves, double target, double dt);

    LiftProfile front_;
    LiftProfile rear_;
    double top_;
    double bottom_;
    Command last_{Command::kHold}; // 最後に受け付けた操作(kHold = まだ何もしていない)
};

// ---------------------------------------------------------------------
// 推進(damiao)の判断。動かしてよい時だけ動かし、それ以外は減速して止め、止まったら脱力する。
// ---------------------------------------------------------------------
struct DriveInput {
    bool l1 = false;         // L1を押しているか(joyの途絶も「離した」にして渡す)
    bool pose_ok = false;    // 推進してよい姿勢で止まっているか
    bool lift_ok = false;    // 昇降に異常が無いか
    double wanted_vel = 0.0; // L2の速度[rad/s](遊びの内側は0)
    bool motor_ok = false;   // damiaoの返事が届いていて、故障していないか
    double motor_vel = 0.0;  // 実際の速度[rad/s]
};

class DriveLogic {
public:
    // max_acc: 加速と減速[rad/s^2]、stop_vel: 止まったとみなす速度[rad/s]、
    // stop_time: 止まったと読めなくても脱力するまでの時間[s]
    DriveLogic(double max_acc, double stop_vel, double stop_time)
        : max_acc_(max_acc), stop_vel_(stop_vel), stop_time_(stop_time) {}

    void update(const DriveInput &in, double dt);

    bool armed() const { return armed_; }    // L2の操作を受け付ける状態か
    bool active() const { return active_; }  // true = 速度の指令を送る、false = 脱力
    bool fault() const { return fault_; }    // 故障で止めたまま
    double velocity() const { return vel_; } // 指令する速度[rad/s]

private:
    void disable();

    double max_acc_;
    double stop_vel_;
    double stop_time_;
    bool armed_{false};
    bool active_{false};
    bool fault_{false};
    double vel_{0.0};
    double stopping_time_{0.0};
};

} // namespace reach_complete
