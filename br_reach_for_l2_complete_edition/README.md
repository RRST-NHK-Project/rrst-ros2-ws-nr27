# br_reach_for_l2_complete_edition

AK 4台で機体を持ち上げ、damiao (S2325) 4台で進み、L2 の段差 (300 mm) を登るノード (`reach_300mm_complete`)。

`br_reach_for_l2_extended_edition` (1ユニット) を4ユニットに広げたもの。
構成と書き方は `br_swervedrive_extended_edition` にそろえてある。
仕様の正本は `src/reach_300mm_complete_node.cpp` の先頭のコメント。**値はすべて `config/reach.yaml`** にある (変えたらビルドし直す)。

| ファイル | 中身 |
|---|---|
| `src/reach_300mm_complete_node.cpp` | ノード本体 (`Reach300mmComplete`)。PS4 の入力、4ユニットの足並み、止める判断 |
| `src/reach_action.cpp` (`include/.../reach_action.hpp`) | 部品。`Reach1Unit` (1ユニット分: 原点・昇降・推進・見張りを見つける) と `MotorHandle` (damiao 1台分の通信)、`Params` |
| `src/reach_tools.cpp` (`include/.../reach_tools.hpp`) | ROS に依存しない計算と判断 (高さと角度・脚を動かす順番・推進してよいか) |
| `config/reach.yaml` | 値。ノードと `damiao_driver_node` の両方 |
| `launch/reach_300mm_complete.launch.py` | driver・joy_node・本体をまとめて起動する |

## 操作

| 操作 | 動作 |
|---|---|
| L1 + ○ (1回目) | 4本とも伸ばす |
| L1 + ○ (2回目) | 前の2本を縮める |
| L1 + ○ (3回目) | 後ろの2本を縮める (4本とも下がった状態に戻る。次の ○ は1回目と同じ) |
| L1 + UP | やり直し。4本とも伸ばし直す (1回目に戻る) |
| L1 + DOWN | やめる。4本そろえて縮める (0回に戻る。前後の高さが同じ時だけ) |
| L1 + L2 | 前進。脚が止まっている時だけ。前を縮めた後は後ろの2輪だけで進む |
| L1 を離す | 脚はその場で保持。推進は減速して止まり、脱力する |

登る順番: **○ → L2 → ○ → L2 → ○**

- 脚が動いている途中に ○ を押しても、回数は進まない。途中で L1 を離して止めた時は、次の ○ で同じ動きの続きをする
- **前が段の上に乗っているかは、ノードには分からない。乗る前に2回目の ○ を押すと機体が前に倒れる。** 必ず人が見て確かめる
- 間違えたら L1 を離し、UP で伸ばし直す (後ろ → 前の順に伸びる)
- L2 は、脚が止まった後に一度離してから押す

## ユニットとマイコン

| ユニット (仮) | AK の CAN ID | damiao | ESC_ID / MST_ID | damiao の基板 |
|---|---|---|---|---|
| 1 左前 | 101 | `damiao/motor9` | 0x09 / 0x29 | 211 |
| 2 右前 | 102 | `damiao/motor10` | 0x0A / 0x2A | 211 |
| 3 左後 | 103 | `damiao/motor11` | 0x0B / 0x2B | 211 |
| 4 右後 | 104 | `damiao/motor12` | 0x0C / 0x2C | 211 |

| 基板 | ファーム (ros2can の `generated_firmware/`) | つなぎ方 |
|---|---|---|
| 210 | `soki_ak_210` (返事の回数を 20〜23番で送る版) | USB |
| 211 | `soki_damiao_211_x4` (damiao 4台) | USB |

- **`soki_ak_11` のままでは起動しても動かない** (返事の回数が届かず、原点待ちのままになる)
- CAN 線は AK 用 (210) と damiao 用 (211) の2本に分け、互いにつながない
- どちらも終端抵抗は線の両端の2か所だけ。基板を端に置いて `TERM` にジャンパーを挿し、反対の端に 120 Ω を入れる

## 動かす前に (1台ずつ)

`config/reach.yaml` の `lift_signs` と `drive_signs` の `0.0` は「未確認」で、残っていると起動しない。
4台がつながった状態で1台だけ逆だと機体を壊すので、**機体に付ける前に1台ずつ**確かめて `1.0` か `-1.0` を入れる。

- AK: `br_reach_for_l2` の `MOTOR` を 0〜3 に変え、UP で伸びる `DIRECTION` を探し、同じ値を `lift_signs` に入れる
- damiao: 車輪を浮かせ、1台ずつ回して前進する向きを探す

## 動かし方

`br_reach_for_l2`・`br_reach_for_l2_extended_edition` とは同時に起動しない (同じ `serial_tx_210`・`serial_tx_211` に送る)。
4本とも縮みきった状態にし、AK と damiao の電源を入れてから起動する。

```bash
# damiao_ctrl (rrst-ros2-ws の develop) をビルドしたワークスペースも source しておく
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run ros2can ros2can
ros2 launch br_reach_for_l2_complete_edition reach_300mm_complete.launch.py
```

## 注意

- 1台でも異常が出たら、4台とも今の高さで止まる。**機体を支えてから**電源を切り、4本とも縮めて起動し直す
- AK の電源が切れると保持できず、機体が落ちる。下に手や足を入れない
- 推進は止まった後に脱力するので、段の端では転がる
- `config/reach.yaml` に【仮】と書いた値 (速さ、4台のずれの上限など) は実機で決める

## 確かめた範囲

- 計算と判断: `test/test_reach_tools.cpp`
- 実機: 未検証 (1ユニットの動きは `br_reach_for_l2_extended_edition` で確認済み)
