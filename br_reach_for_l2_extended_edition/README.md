# br_reach_for_l2_extended_edition

AKの角度制御で昇り、上がった後にdamiaoで進む、1ユニット (AK 1台 + damiao S2325 1台) の試験用ノード (`reach_300mm_damiao_patched`)。

`br_reach_for_l2` (AK 1台) の次の段階。この後、4ユニット版の `br_reach_for_l2_complete_edition` を作る予定。
仕様の正本は `src/reach_300mm_damiao_patched.cpp` の先頭のコメント。値はその下の `#define` にある (変えたらビルドし直す)。

| ファイル | 中身 |
|---|---|
| `src/reach_300mm_damiao_patched.cpp` | ノード本体 |
| `include/.../lift_tools.hpp` | 昇降の計算 (`br_reach_for_l2` と同じもの) |
| `include/.../drive_tools.hpp` | 推進を動かしてよいかの判断と、速度のなまし |
| `config/extended.yaml` | `damiao_driver_node` に渡す値 |
| `launch/reach_300mm_damiao_patched.launch.py` | driver・joy_node・本体をまとめて起動する |

## 操作

| 操作 | 動作 |
|---|---|
| L1 + UP / DOWN | 伸ばす / 縮める |
| L1 + L2 | 前進。押し込む深さで速さが変わる。**上がりきって止まっている時だけ**動く (後退の操作は無い) |
| L1 を離す | 昇降はその場で保持。推進は減速して止まり、脱力する |

- L2 は、上がりきった後に一度離してから押す (押したままでは走り出さない)。
  動かない時は、ログの `推進は待機中: …` に理由が出る
- 推進が止まるまで、DOWN は受け付けない

## マイコン

| 役割 | DEVICE_ID | モード | トピック |
|---|---|---|---|
| 昇降 (AK) | 210 | `MODE_CUBEMARS` | `serial_tx_210` / `serial_rx_210` |
| 推進 (damiao) | 211 | `MODE_DAMIAO` | `damiao/motor9/cmd`・`/state` (driver が `serial_tx_211` / `serial_rx_211` とやり取り) |

- damiao は `MODE_CAN_HOST` では動かない。211 のファームは `MODE_DAMIAO` にし、`DAMIAO_MOTORS` を
  `{0x09, 0x029, 45.6f}` の1行だけにする (ESC_ID 9、MST_ID 0x29、速度の上限 45.6 rad/s)
- AK と damiao の CAN 線はつながない
- モータの番号を 9 にしたのは、1〜8 を `br_swervedrive_extended_edition` が使うため

## 動かし方

`br_reach_for_l2` の `reach_300mm` とは同時に起動しない (同じ `serial_tx_210` に送る)。
脚を縮みきった状態にし、AK と damiao の電源を入れてから起動する。起動した時の位置が 0 m になる。

```bash
# damiao_ctrl (rrst-ros2-ws の develop) をビルドしたワークスペースも source しておく
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run ros2can ros2can
ros2 launch br_reach_for_l2_extended_edition reach_300mm_damiao_patched.launch.py
```

## 注意

- 初めて動かす時は、車輪を浮かせて `DRIVE_DIRECTION` (前進の向き) を確かめる
- 推進は止まった後に脱力するので、坂や段差の端では転がる
- 昇降の異常では推進も止まる。推進だけの異常では推進だけ止まり、昇降は使える。どちらも直したら起動し直す
- AK との CAN だけが切れても、マイコンは最後の値を送り続けるので、止まっている間は見つけられない
  (2026-12-25 に実機で発生)。AK の電源を入れ直したら、ノードも起動し直す
- `(仮)` と書いた値は、実機で確かめて決める

## 確かめた範囲

- 計算: `test/test_lift_tools.cpp`、`test/test_drive_tools.cpp`
- 実機: 未検証 (昇降の部分は `br_reach_for_l2` で確認済み)
