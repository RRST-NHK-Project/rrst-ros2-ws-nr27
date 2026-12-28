# br_swervedrive_extended_edition

担当は Kaho-YAMAMOTO (BR)。担当者の指示なしに名前も中身も変えない。

BR の独ステ**4輪**を PS4 か自動の層 (dev_ws) の指令で動かすパッケージ (ノード `infinite_drive`)。
1輪の `br_swervedrive` (`infinite_ctrl_node`) と同じ制御を、逆運動学で4輪それぞれに使う。1輪の版はそのまま残してある。
仕様の正本は `src/infinite_drive_node.cpp` の先頭のコメント。**値はすべて `config/infinite.yaml`** にある (変えたらビルドし直す)。

| ファイル | 中身 |
|---|---|
| `src/infinite_drive_node.cpp` | ノード本体 (`InfiniteDriveControl`)。PS4 の入力、機体全体の動かし方 (逆運動学・足並み)、中断と停止の判断、原点合わせの指揮 |
| `src/infinite_action.cpp` (`include/.../infinite_action.hpp`) | 部品。`Swerve1Unit` (1輪分: 原点合わせ・操舵・駆動・打ち消し・見張りを見つける) と `MotorHandle` (モータ1台分の通信)、`Params` |
| `src/infinite_tools.cpp` (`include/.../infinite_tools.hpp`) | ROS に依存しない計算 (逆運動学の窓口・速さの縮め方・逆転の判定・打ち消しの余裕・加速度の制限) |
| `src/zakinema.cpp`・`src/matrix.cpp` | `br_swervedrive` から写した逆運動学と行列 |

## 構成 (マイコン4枚。1輪の構成 × 4)

| 輪 | 位置 | ESP32 の DEVICE_ID | 操舵 / 駆動のモータの番号 | 操舵 ESC (ESC_ID / MST_ID) | 駆動 ESC (ESC_ID / MST_ID) | 原点センサー |
|---|---|---|---|---|---|---|
| 輪1 | 左前 | 201 | 1 / 2 | 0x01 / 0x021 | 0x02 / 0x022 | `serial_rx_201` の19番 |
| 輪2 | 右前 | 209 | 7 / 8 | 0x07 / 0x027 | 0x08 / 0x028 | `serial_rx_208` の19番 |
| 輪3 | 左後 | 207 | 3 / 4 | 0x03 / 0x023 | 0x04 / 0x024 | `serial_rx_207` の19番 |
| 輪4 | 右後 | 208 | 5 / 6 | 0x05 / 0x025 | 0x06 / 0x026 | `serial_rx_209` の19番 |

- 基板は左前から反時計回りに 201・207・208・209 と付いている (上から見た時)。
  輪1〜輪4 の順とは違うので、`device_ids`・`steer_motor_numbers`・`drive_motor_numbers` は3つともそろえて並べる
- 原点センサーは、右前が 208、右後が 209 の基板につないである (`origin_device_ids`)。この2輪は、ESP32 が記録した端の位置が
  相手の輪のモータの値になるので使わず、PC が気づいた時の位置を原点にする。走行中の原点の補正もしない
- PC に USB でつなぐのは 201 (HOST) だけ。207〜209 (ノード) の指令と帰還は、HOST が CAN で中継する
  (1本の USB で複数の DEVICE_ID を扱える版の ros2can が要る)
- DEVICE_ID を変える時は、ファーム (HOST の `DAMIAO_RELAY_NODES` も) と `config/infinite.yaml` の `device_ids` と `damiao_driver_<ID>` の節、
  `launch/infinite_drive.launch.py` の `DEVICE_IDS` をそろえる
- ESP32 のファームは、ros2can の `generated_firmware/` の `var_damiao_br_u1_host` (201)・`var_damiao_br_u2_node` (207)・
  `var_damiao_br_u3_node` (208)・`var_damiao_br_u4_node` (209)。VAR 基板用、原点センサー付き。ESC の ID は `damiao_ctrl/scripts/dm_usbcan_param.py` で書き込む
- `damiao_ctrl` は変えない。`damiao_driver_node` を4つ (`device_id`・`first_motor_number` を変えて) 起動する。
  rrst-ros2-ws の `develop` の版を使う (`main` の版は1台しか扱えず、速度の単位がファームと10倍ずれている)
- `br_ros2can_gateway` の仲介ノードとは同時に上げない (同じ `serial_tx_201` などに送る)。
  `serial_tx_<ID>` に `damiao_driver_node` のほかの送り手が見つかったら、8台とも脱力する (0.5 秒ごとに確かめる)

```
joy ─→ infinite_drive ─ damiao/motor1〜8/cmd ─→ damiao_driver_201・207〜209 ⇄ ros2can ⇄ ESP32 ×4 (USB は 201 だけ) ⇄ DM2325 ×4 / DM-S3519 ×4
            ↑   ├── damiao/motor1〜8/state ──────────────┘
            └── serial_rx_201・207〜209[19] (原点センサー ×4)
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
  △ = 4輪とも原点合わせ。右スティックの左右 = 回転 (R2 は要らない。離すと止まる。左スティックと R2 も使うと、走りながら回る。
  `rotation_max_radps` が 0 の間は効かない)
- 起動後、最初に R1 を押した時に4輪とも原点合わせをし、最後に車輪を正面 (スティックの「上」) に向ける (終わるまでスティックと R2 は効かない)。成功したら、その後は R1 を
  押し直してもしない (やり直したい時は △)。失敗・中断した時は動かず、次に R1 を押した時に最初からやり直す

## 自動の層から動かす (`command_source: module_cmd`)

2026-12-28 に、BR のモータに書く道をこのノード1本にすると決めた (dev_ws の自動の層も、仲介ノード
`br_ros2can_gateway` ではなくここを通す)。ステアは速度制御で何周でも回れる形のまま使う。

```bash
ros2 launch br_swervedrive_extended_edition infinite_drive.launch.py command_source:=module_cmd   # joy_node は起動しない
ros2 service call /infinite_drive/arm std_srvs/srv/Trigger    # 合図。原点合わせをしてから、指令どおりに動く
```

| 口 | 型 | 中身 |
|---|---|---|
| `/drive/module_cmd` (受ける) | `std_msgs/Float64MultiArray` | `[δ0..δ3 (rad), s0..s3 (m/s)]`。仲介ノードと同じ形・同じモジュールの番号 (0 左前・1 左後・2 右後・3 右前)。δ は前から反時計回りが +、s が負なら δ の逆へ転がる |
| `/mission_fsm/estop` (受ける) | `std_msgs/Empty` | 非常停止。8台とも脱力し、次の合図まで動かない (`estop_hold_sec` の間は合図も受けない) |
| `/mission_fsm/freeze` (受ける) | `std_msgs/Bool` | true の間は駆動を 0 にして向きを保つ (脱力しない)。false で合図なしに戻る。原点合わせの途中なら中断して、解けたらやり直す |
| `~/arm` (サービス) | `std_srvs/Trigger` | 動いてよいという合図。非常停止の後・車輪が回っている時は受けない。`auto_arm: true` (シム用) なら、最初に 0 でない指令が来た時に合図したことにする |
| `/drive/module_state` (出す) | `std_msgs/Float64MultiArray` | `[δ0..δ3, s0..s3]`。今の車輪の向きと、その向きへ転がる速さ (操舵で転がる分の打ち消しを引いた値)。PS4 の時も出す |
| `/hw/status` (出す) | `std_msgs/String` (JSON) | 仲介ノードと同じ欄 (`mode` = run / hold / relax、`reason`、`armed`、`motor_status` (操舵4つ・駆動4つの状態)、`others`、`cmd_age`、`fb_age`) に、`source`・`command_source`・`homed` を足したもの。0.2 秒ごと。PS4 の時も出す |

- `module_cmd_timeout_sec` (0.2 秒) 指令が来なければ脱力し、次の合図まで止める (仲介ノードと同じ)
- 速さが 0 の輪も δ へ向ける。上流の逆運動学 (`br_ros2can_gateway` の `swerve.py`) は、向きが合うまで s に
  cos (目標 − 今の向き) を掛けて 0 近くにするので、向けないと回り始めない
- 輪ごとの δ・s をそのまま使い、機体の速度の S 字 (`profile_enable`) と `steer_ff` は使わない (加減速は上流の仕事)。
  4輪の足並み (`align_tol_rad`・`align_cos`)、120° を超えたら逆転、加速度の制限、打ち消し、見張りは PS4 の時と同じ
- 原点合わせに失敗したら、次の合図まで動かない
- まだ無いもの: 入力用の ESP32 (101) のスタートスイッチ・配線の非常停止ボタン・フリーズの受信機・測定輪を読むこと
  (今は仲介ノードが読んでいる)、上流の逆運動学の寸法 (`swerve.yaml` の `modules` は ±0.15 m、ここは 0.36 m 四方) を1つにすること

## 4輪への広げ方

- スティックから機体の速度 (前・左・回転) を作り、逆運動学で輪ごとの向きと速さを出す。逆運動学は
  `br_swervedrive` から写した `zakinema` の `SwerveDrive_IK` (行列は同じく写した `matrix`) を使う
  (`src/zakinema.cpp`・`src/matrix.cpp`・`include/br_swervedrive_extended_edition/zakinema.h`・`matrix.h`。
  写した時に変えたのは `#include` のパスだけ)。zakinema の向きは左が + なので、`infinite_tools` で右が + に直す
  どれかの輪が上限を超える時は、4輪を同じ割合で縮める
- 右スティックを倒し切った時の回転の速さは `rotation_max_radps` (今は 3.0 rad/s ≒ 172°/s【仮】)。0 にすると回転しない。
  `wheelbase_m`・`track_m` が 0 の時は、4輪とも「同じ向き・同じ速さ」になり、1輪の時と同じ動きをする
- 輪ごとの操舵・駆動は1輪の時と同じ: 120° を超えたら車輪を逆転、加速度の制限、打ち消し (`drive_coupling`) と
  その余裕を取る処理、原点の通過のログと原点の端での補正
- 4輪の足並み:
  - 4輪のどれかの向きが目標から `align_tol_rad` 以上ずれている間は、4輪とも駆動しない
    (`align_cos: true` なら、切る代わりに一番ずれている輪のずれの cos を4輪にかけて絞る。90° 以上で 0)
  - `profile_enable: true` なら、機体の速度 (前・左・回転) をまとめて S 字で上げ下げする
    (加速度 `profile_accel_mps2`・角加速度 `profile_alpha_radps2`、ジャークはそれぞれの `profile_jerk_norm` 倍)。
    式は TR の `tr_dokusute/include/tr_dokusute/jerk_limited_filter.hpp` と同じ (説明は `tr_dokusute/CONTROL_MODEL.md` の 4.2)。
    車輪は S 字で出した速度の向きに向けるので、走りながら左スティックの向きを変えても駆動を切らず、少しずつ曲がる。
    回転から手を離した時も、回転の形のまま減速する。止まっている時 (輪の速さ 0.02 m/s 未満) は、今までどおり操作した向きに向ける。
    向きが揃っていない分は S 字を待たずに下げ、揃ったら S 字で上げ直す。輪ごとの加速度の制限はそのまま残る
  - `steer_ff: true`(`profile_enable` と一緒に)なら、車輪の向きが変わるべき速さ
    θ̇ = −(v_ix a_iy − v_iy a_ix)/|v_i|²(S 字の速度と加速度から。輪の速さ 0.05 m/s 未満は 0)を操舵の速度指令に足す。
    P 制御は「計算した回り方からのずれ」だけを直すので、走りながら曲がる時の操舵の遅れが減る
  - `[駆動]` のログの「喧嘩率」= 測ったトルクから出した輪の力のうち、機体を動かさずに打ち消し合っている割合
    (力を機体の [Fx, Fy, Mz] に効く成分とそれ以外に分ける)。直進で 2〜3 割を超えるなら、輪どうしが引っ張り合っている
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

## テスト

```bash
colcon test --packages-select br_swervedrive_extended_edition
colcon test-result --verbose --test-result-base build/br_swervedrive_extended_edition
```

`test/test_infinite_tools.cpp` で、逆運動学 (zakinema と同じ値になること、寸法 0 で4輪が同じになること、その場での回転の向き)、速さの縮め方、
逆転の判定、打ち消しの余裕、加速度の制限、S 字、向きのずれでの絞り方、向きが変わる速さ、喧嘩率、
`/drive/module_cmd` の δ・s との換算を確かめている。
`colcon test` では cpplint (下の「コード規約」) も回る。

## コード規約

### C++: Google C++ Style Guide に従う
https://google.github.io/styleguide/cppguide.html

(2026-12-28 にチームのテンプレート (LLVM 系、インデント4) から切り替えた。このパッケージの `.clang-format` は消し、
ワークスペース直下の `.clang-format` (Google、`ReflowComments: false`) を使う)

- 書式は clang-format (ルートの `.clang-format`)、規約は cpplint (Google 製、`colcon test` で実行) で確かめる。
  clang-format は変えたファイルにだけかける (ワークスペースの `AGENTS.md`)
- よく効くルール:
  - 命名: 型・関数は `PascalCase`、変数は `snake_case`、クラスのメンバ変数は末尾 `_`、
    定数は `kPascalCase`、名前空間は `snake_case`
  - 1行80文字 (cpplint は ament の既定の 100 文字で見る)、インデント2スペース、`public:` は1スペース下げる
  - `using namespace` は使わない (`using std::chrono_literals::operator""ms;` のように1つずつ)
  - データを束ねるだけなら `struct` (メンバ末尾 `_` なし)、振る舞いを持つなら `class`
  - 関数は短く、1つの役割にする。長くなったら名前の付いた関数に分ける
- このパッケージでの例外:
  - 拡張子は `.hpp` / `.cpp` (ROS 2 の慣習)。インクルードガードは今の `#pragma once` のまま
  - 著作権表記のチェック (`legal/copyright`) は、方針が決まるまで外している
  - **`br_swervedrive` から写した zakinema・matrix (`src/zakinema.cpp`・`src/matrix.cpp`・`zakinema.h`・`matrix.h`) は、
    元と同じに保つので整形も検査もしない** (`.clang-format-ignore`、`CMakeLists.txt` の `ament_cpplint` のファイルの並び)
  - **命名はまだ前の書き方 (関数が `snake_case` など) のまま**。書式だけを先に Google に揃えた。直す時は名前だけを変える
    コミットに分ける (動きを変える変更と混ぜない)
- コメント: 日本語は空白で区切られず、自動で折り返すと文の途中で切れるので、`ReflowComments: false`。
  改行は文の切れ目で手で入れる。行末のコメントが長くなるなら行の上に書く
