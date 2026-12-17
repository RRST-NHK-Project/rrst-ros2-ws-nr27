# nr27_br_odometry

担当は Kaho-YAMAMOTO (BR)。担当者の指示なしに名前も中身も変えない。`nr27_br_odo_pub.cpp` 以外は silby72 が担当する。

BR のオドメトリを扱うパッケージ (実行ファイル `odom_localization`、ノード名 `hardware_control_106`)。
今は、ros2can から届くエンコーダー3個の値で機体の位置と向きを計算して publish するだけ。
以前の機体で使っていたコードを移したもので、値は BR 用に仮で入れてある (2026-12-17)。仕様の正本は `src/nr27_br_odo_pub.cpp`。

| ファイル | 中身 |
|---|---|
| `src/nr27_br_odo_pub.cpp` | ノード本体 (`HardWareControl`)。エンコーダーの差分から位置を積み上げ、`/odom` と TF を出す |
| `src/include/Ros2CanPacketController.hpp` | `serial_rx_<ID>` の枠からスイッチ・エンコーダーを取り出す |
| `src/include/PacketController.hpp`・`PID.hpp`・`PID.cpp` | 移した時に一緒に来たもの (今は使っていない) |

## トピック

| 向き | 名前 | 型 | 中身 |
|---|---|---|---|
| 受信 | `serial_rx_106` | `std_msgs/Int16MultiArray` | ros2can からの帰還。17個以上ないと捨てる |
| 受信 | `odom_reset` | `std_msgs/Bool` | `true` で位置・向き・速度を 0 に戻す |
| 送信 | `/odom` | `nav_msgs/Odometry` | `odom` → `base_link`。20 ms ごと |
| 送信 | TF | — | `odom` → `base_link`。20 ms ごと (エンコーダーが届く前から出す) |
| 送信 | `odom_xy_yaw` | `std_msgs/Float32MultiArray` | `[x, y, yaw, vx, vy, wz]` ([m]・[rad]・[m/s]・[rad/s])。`serial_rx_106` が届くたび |

## エンコーダーと計算

| エンコーダー | 向き | 読む場所 (`getEnc(ノード, 番号)`) | 符号 |
|---|---|---|---|
| F | 横 | `getEnc(1, 1)` | 反転 |
| L | 前 | `getEnc(0, 1)` | そのまま |
| R | 前 | `getEnc(0, 2)` | 反転 |

- 横 = F、前 = (L + R) / 2、回転 = (R − L) / `ODOM_LR_DISTANCE` として、向きで回してから足し込む
- 機体の座標は **右が x、前が y** (REP-103 の「前が x」とは違う)

## 動かし方

```bash
# ビルド (ワークスペースのルートで)
colcon build --packages-select nr27_br_odometry
source install/setup.bash

# 起動 (ros2can を別のターミナルで先に起動する)
ros2 run nr27_br_odometry odom_localization

# 位置を 0 に戻す
ros2 topic pub --once /odom_reset std_msgs/msg/Bool "{data: true}"
```

- 起動時に `figlet` でロゴを出す。無ければ `sudo apt install figlet` と表示されるだけで、動きには関係ない
- ビルド時に CMake が GitHub から nlohmann_json を取ってくるので、ネットにつながっている必要がある

## 【仮置き】の値 (確定値として扱わない)

`src/nr27_br_odo_pub.cpp` の中に直に書いてある (変えたらビルドし直す)。

| 名前 | 値 | 中身 |
|---|---|---|
| `ODOM_WHEEL_DIAMETER` | 0.05 [m] | 計測輪の直径 |
| `ENCODER_RESOLUTION` | 1024 [カウント/回転] | 付けたエンコーダーがこの値とは限らない |
| `ODOM_LR_DISTANCE` | 0.1994 [m] | L と R の間の距離 (BR 用に仮) |
| `ODOM_F_OFFSET` | 0.3092 [m] | F の前後の位置 (BR 用に仮。今は計算に使っていない) |
| `ODOM_X_SCALE`・`ODOM_Y_SCALE`・`ODOM_YAW_SCALE` | 1.0 | キャリブレーションの倍率 |

## 未確認・気になっているところ

- 【要確認】どのマイコンのどの ENC につながっているか。コードのコメントでは F が ID107 の ENC1、L・R が ID106 の ENC1・ENC2 だが、
  受信しているのは `serial_rx_106` だけで、`getEnc` のノード番号は 0 → CAN ID 101、1 → 102 に対応する
- エンコーダーを `updateRx` の前に読んでいるので、1つ前に届いた枠の値を使っている
- 速度は、`serial_rx_106` が 20 ms ごとに届く前提で割っている。届く間隔が違うと速度がずれる
- `ODOM_F_OFFSET` を使っていないので、その場で回ると F が回った分を横に動いたと数える
- 実機では未実験
