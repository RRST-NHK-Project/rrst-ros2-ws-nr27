# br_swervedrive_extended_edition

担当は Kaho-YAMAMOTO (BR)。担当者の指示なしに名前も中身も変えない。

BR の独ステ**4輪**を PS4 で動かす試験用のパッケージ (ノード `infinite_drive`)。
1輪の `br_swervedrive` (`infinite_ctrl_node`) と同じ制御を、逆運動学で4輪それぞれに使う。1輪の版はそのまま残してある。
仕様の正本は `src/infinite_drive_node.cpp` の先頭のコメント。**値はすべて `config/infinite.yaml`** にある (変えたらビルドし直す)。

| ファイル | 中身 |
|---|---|
| `src/infinite_drive_node.cpp` | ノード本体 (`InfiniteDriveControl`)。PS4 の入力、機体全体の動かし方 (逆運動学・足並み)、中断と停止の判断、原点合わせの指揮 |
| `src/infinite_action.cpp` (`include/.../infinite_action.hpp`) | 部品。`Swerve1Unit` (1輪分: 原点合わせ・操舵・駆動・打ち消し・見張りを見つける) と `MotorHandle` (モータ1台分の通信)、`Params` |
| `src/infinite_tools.cpp` (`include/.../infinite_tools.hpp`) | ROS に依存しない計算 (逆運動学の窓口・速さの縮め方・逆転の判定・打ち消しの余裕・加速度の制限) |
| `src/zakinema.cpp`・`src/matrix.cpp` | `br_swervedrive` から写した逆運動学と行列 |

## 構成 (マイコン4枚。1輪の構成 × 4)

| 輪 | 位置 | ESP32 の DEVICE_ID【仮】 | 操舵 / 駆動のモータの番号 | 操舵 ESC (ESC_ID / MST_ID) | 駆動 ESC (ESC_ID / MST_ID) | 原点センサー |
|---|---|---|---|---|---|---|
| 輪1 | 左前 | 201 | 1 / 2 | 0x01 / 0x021 | 0x02 / 0x022 | `serial_rx_201` の19番 |
| 輪2 | 右前 | 202 | 3 / 4 | 0x03 / 0x023 | 0x04 / 0x024 | `serial_rx_202` の19番 |
| 輪3 | 左後 | 203 | 5 / 6 | 0x05 / 0x025 | 0x06 / 0x026 | `serial_rx_203` の19番 |
| 輪4 | 右後 | 204 | 7 / 8 | 0x07 / 0x027 | 0x08 / 0x028 | `serial_rx_204` の19番 |

- DEVICE_ID は後から変える予定。202 は ros2can の RobStride、203 は GM6020、204 は `br_ros2can_gateway` の駆動用と同じ番号なので、
  それらと同時には使えない。変える時は `config/infinite.yaml` の `device_ids` と `damiao_driver_<ID>` の節、
  `launch/infinite_drive.launch.py` の `DEVICE_IDS` の3か所をそろえる
- ESP32 のファームは、ros2can の `feature/damiao-per-motor-maxvel` の `soki_damiao_201` (原点センサー付き) の
  `DEVICE_ID` と `DAMIAO_MOTORS` の2行を変えた写し。ESC の ID は `damiao_ctrl/scripts/dm_usbcan_param.py` で書き込む
- `damiao_ctrl` は変えない。`damiao_driver_node` を4つ (`device_id`・`first_motor_number` を変えて) 起動する。
  rrst-ros2-ws の `develop` の版を使う (`main` の版は1台しか扱えず、速度の単位がファームと10倍ずれている)
- `br_ros2can_gateway` とは同時に上げない (同じ `serial_tx_201` などに送る)

```
joy ─→ infinite_drive ─ damiao/motor1〜8/cmd ─→ damiao_driver_201〜204 ⇄ ros2can ⇄ ESP32 ×4 ⇄ DM2325 ×4 / DM-S3519 ×4
            ↑   ├── damiao/motor1〜8/state ──────────────┘
            └── serial_rx_201〜204[19] (原点センサー ×4)
```

## 動かし方

```bash
# ビルド (ワークスペースのルートで。damiao_ctrl は develop の版をビルドしたワークスペースを先に source する)
colcon build --packages-select br_swervedrive_extended_edition
source install/setup.bash

# 起動 (ros2can を別のターミナルで先に起動。人が機体のそばで実行する)
ros2 launch br_swervedrive_extended_edition infinite_drive.launch.py            # joy_node も起動する
ros2 launch br_swervedrive_extended_edition infinite_drive.launch.py use_joy:=false   # joy_node を別に起動している時
```

- 操作は1輪の時と同じ。R1 を押している間だけ動く、左スティック = 進む向き、R2 = 速さ、Options = E-STOP、
  △ = 4輪とも原点合わせ。右スティックの左右 = その場での回転 (`rotation_max_radps` が 0 の間は効かない)
- 起動後、最初に R1 を押した時に4輪とも原点合わせをする。1輪でも失敗したら、4輪とも原点は前のまま

## 4輪への広げ方

- スティックから機体の速度 (前・左・回転) を作り、逆運動学で輪ごとの向きと速さを出す。逆運動学は
  `br_swervedrive` から写した `zakinema` の `SwerveDrive_IK` (行列は同じく写した `matrix`) を使う
  (`src/zakinema.cpp`・`src/matrix.cpp`・`include/br_swervedrive_extended_edition/zakinema.h`・`matrix.h`。
  写した時に変えたのは `#include` のパスだけ)。zakinema の向きは左が + なので、`infinite_tools` で右が + に直す
  どれかの輪が上限を超える時は、4輪を同じ割合で縮める
- **`wheelbase_m`・`track_m`・`rotation_max_radps` は今は 0** (変に動かないように)。この間は4輪とも
  「同じ向き・同じ速さ」になり、1輪の時と同じ動きをする。寸法を測ったら入れる
- 輪ごとの操舵・駆動は1輪の時と同じ: 120° を超えたら車輪を逆転、加速度の制限、打ち消し (`drive_coupling`) と
  その余裕を取る処理、原点の通過のログと原点の端での補正
- 4輪の足並み:
  - 4輪のどれかの向きが目標から `align_tol_rad` 以上ずれている間は、4輪とも駆動しない
    (`align_cos: true` なら、切る代わりに一番ずれている輪のずれの cos を4輪にかけて絞る。90° 以上で 0)
  - `profile_enable: true` なら、機体の速さ (R2 × `drive_max_mps`) を S 字で上げ下げする
    (加速度 `profile_accel_mps2`、ジャーク `profile_accel_mps2 × profile_jerk_norm`)。
    式は TR の `tr_dokusute/include/tr_dokusute/jerk_limited_filter.hpp` を1軸にしたもの (説明は `tr_dokusute/CONTROL_MODEL.md` の 4.2)。
    向きが揃っていない分は S 字を待たずに下げ、揃ったら S 字で上げ直す。輪ごとの加速度の制限はそのまま残る
  - 回したい輪の駆動の ESC が全部有効になってから、4輪そろって加速する
  - どれか1輪でも見張り (固まり・暴走・位置の数え間違い・故障・返事の途絶) が働いたら、8台とも脱力してノードを終える
- ログ: 4輪の様子は1行にまとめて `status_log_period_sec` (0.25 秒) ごと、駆動を回している間は `drive_log_period_sec` (0.1 秒) ごと

## 原点センサーの端の位置 (ESP32 で記録、試し中)

ros2can のブランチ `feature/damiao-origin-edge-capture` のファームは、原点センサーの端を通った瞬間の操舵モータの位置を
記録して送る (割り込みで時刻を取り、5ms ごとの帰還の位置と速度から計算)。PC で端に気づくまでの遅れ (約 8ms ± 5ms) の分の
ずれが無くなる。

| `serial_rx_<ID>` の枠 | 中身 |
|---|---|
| 17 (`origin_edge_pos_slot`) | 端の瞬間の位置 (0.001 rad、±12.5 rad で一周する値) |
| 18 (`origin_edge_seq_slot`) | 端の番号 (下14bit = 回数、bit14 = 1 なら原点に入った。0 = まだ無い) |
| 19 (`origin_slot`) | 今の ON/OFF (今までどおり) |

- 原点合わせ: ゆっくり合わせ直す時に届いた「原点に入った端」の位置を原点にする。ログに「ESP32が記録した端の位置」と出る
- 原点の通過: その位置でずれを出す。`origin_edge_correct_max_radps` (3.0 rad/s ≒ 172°/s) 以下で通った時に直す。ログに `[ESP32の記録]` と出る
- 古いファーム (18番が 0 のまま) の時は、今までどおり PC で見積もる (`[見積もり]`)



- 輪ごとの `steer_signs`・`drive_signs`・`drive_coupling` の向き (取り付けが鏡写しなら変わる)、`origin_offset_deg`
- 寸法 `wheelbase_m`・`track_m`、V2 の車輪の直径
- 新しい ESP32 3枚の DEVICE_ID と、ESC 6台の ID の書き込み

## テスト

```bash
colcon test --packages-select br_swervedrive_extended_edition
colcon test-result --verbose --test-result-base build/br_swervedrive_extended_edition
```

`test/test_infinite_tools.cpp` で、逆運動学 (zakinema と同じ値になること、寸法 0 で4輪が同じになること、その場での回転の向き)、速さの縮め方、
逆転の判定、打ち消しの余裕、加速度の制限、S 字、向きのずれでの絞り方を確かめている。書式はチームのテンプレート (`.clang-format`、インデント4) なので、
uncrustify・cpplint の検査は外している。写した zakinema・matrix は、元の書き方のまま (整形し直していない)。
