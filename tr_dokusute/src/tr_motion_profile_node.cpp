// 速度指令の S 字整形ノード。teleop と運動学の間に入れる。
//
//   sub  cmd_vel_raw  (Twist)  整形する前の速度指令 (teleop の出力)
//   pub  cmd_vel      (Twist)  ジャーク制限つきの S 字で寄せた速度指令
//
// 加速度とジャークに上限を付けて、急な加速・急停止での車輪の滑りと機体の揺れを
// 減らす (jerk_limited_filter.hpp。BR の参照実装 tools/swerve_stack と同じ式)。
// vx, vy, wz をまとめて扱うので、斜めに走り出しても進む向きは曲がらない。
//
// 止め方:
//   - R1 を離すと teleop が 0 を送るので、S 字で減速して止まる
//     (0.5 m/s からなら約 0.5 s。dv/A + A/J)
//   - cmd_vel_raw が timeout 届かない (joy やコントローラが止まった) ときは、
//     減速せずにすぐ送るのをやめる。下流 (運動学・操舵・駆動) は今までどおり
//     自分の timeout で止まる。次に届いたら、止まった状態から始め直す
//   - 終了時も送るのをやめるだけ (操舵・駆動のノードが自分で停止指令を送る)

#include <chrono>
#include <memory>
#include <stdexcept>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tr_dokusute/jerk_limited_filter.hpp"
#include "tr_dokusute/latest_value.hpp"

namespace tr_dokusute {

class MotionProfileNode : public rclcpp::Node {
 public:
  MotionProfileNode() : Node("tr_motion_profile") {
    const std::vector<double> accel_max =
        declare_parameter<std::vector<double>>("accel_max", {1.5, 1.5, 3.0});
    const double jerk_norm = declare_parameter<double>("jerk_norm", 5.0);
    timeout_ = declare_parameter<double>("timeout", 0.5);

    const bool ok = accel_max.size() == 3 &&
                    filter_.Configure({static_cast<float>(accel_max[0]),
                                       static_cast<float>(accel_max[1]),
                                       static_cast<float>(accel_max[2])},
                                      static_cast<float>(jerk_norm));
    if (!ok) {
      // 上限が決まらないまま通すと S 字にならないので、起動をやめる
      RCLCPP_FATAL(
          get_logger(),
          "accel_max は正の値3つ [vx, vy, wz]、jerk_norm は正の値にする");
      throw std::invalid_argument("tr_motion_profile: 上限の値が不正");
    }

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    raw_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel_raw", 10,
        [this](const geometry_msgs::msg::Twist& msg) { raw_.Set(msg, now()); });
    timer_ =
        create_wall_timer(std::chrono::milliseconds(20), [this]() { Run(); });

    RCLCPP_INFO(get_logger(),
                "tr_motion_profile started. accel_max=[%.2f, %.2f, %.2f] "
                "jerk_norm=%.2f",
                accel_max[0], accel_max[1], accel_max[2], jerk_norm);
  }

 private:
  void Run() {
    if (!raw_.IsFresh(now(), timeout_)) {
      // 途絶えた: 送るのをやめ、次は止まった所から始める
      filter_.Reset();
      return;
    }
    const geometry_msgs::msg::Twist& raw = raw_.value();
    filter_.Update(
        {static_cast<float>(raw.linear.x), static_cast<float>(raw.linear.y),
         static_cast<float>(raw.angular.z)},
        kPeriod);
    const Vec3f v = filter_.velocity();
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = v[0];
    cmd.linear.y = v[1];
    cmd.angular.z = v[2];
    cmd_pub_->publish(cmd);
  }

  static constexpr float kPeriod = 0.02f;  // [s] タイマーの周期と同じ
  double timeout_ = 0.5;                   // [s]

  VectorJerkLimitedFilter filter_;
  LatestValue<geometry_msgs::msg::Twist> raw_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr raw_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace tr_dokusute

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tr_dokusute::MotionProfileNode>());
  rclcpp::shutdown();
  return 0;
}
