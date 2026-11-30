# TR 足回り (有限独ステ) の制御モデル — 現状・考えていること・アイデア

2026-11-27 時点の、TR の足回り (`tr_dokusute`) についての思考整理兼引き継ぎ資料。
コードが正本で、この文書は「なぜそうなっているか」「次に何をするか」を補う。
使い方・コマンドは [README.md](README.md)、共通の決まりはルートの `AGENTS.md`。

各項目には状態を付ける。

| 印 | 意味 |
|---|---|
| **[実装済]** | コードにあり、テストがある (実機で確かめたとは限らない) |
| **[決定]** | 本人が決めた方針。まだコードに無いものも含む |
| **[検討中]** | やりたいが、やり方や値が決まっていない |
| **[案]** | アイデア。採用するかは未定 |
| **【仮置き】** | config の値で、実機で合わせる前のもの (確定値として扱わない) |

---

## 目次

1. [ハードウェアと通信](#1-ハードウェアと通信)
2. [座標系と記号](#2-座標系と記号)
3. [全体構成 (今とこの先)](#3-全体構成-今とこの先)
4. [現状の仕様 (層ごとの式)](#4-現状の仕様-層ごとの式)
5. [プラントのモデル (理論)](#5-プラントのモデル-理論)
6. [考えていること・やりたいこと](#6-考えていることやりたいこと)
7. [アイデア (式つき)](#7-アイデア-式つき)
8. [未確定の値と、確かめる手順](#8-未確定の値と確かめる手順)
9. [既知の問題・注意](#9-既知の問題注意)
10. [ファイルの対応表](#10-ファイルの対応表)

---

## 1. ハードウェアと通信

### 1.1 構成 (今は1ユニットの試験台)

| 部分 | 部品 | つなぎ方 | 制御の担当 |
|---|---|---|---|
| 操舵 | DAMIAO DM2325 (減速比 25 内蔵) + DM3520 (ESC) | ESP32 (ros2can `MODE_DAMIAO`, DEVICE_ID **205**) → CAN | **ESC の中**で位置制御 (POS_VEL) |
| 駆動 | マブチ 735 (ブラシ付き DC) | CAN_HOST 配下の MES 基板 (MD1 = PWM、ENC1 = エンコーダ) | **PC** で FF + PID → duty |
| 原点 | フォトセンサ (NPN、黒線 = ENC2_A) | 205 の ESP32 が読む (帰還の 23 番) | PC の原点合わせ |

PC とマイコンは ros2can 経由で、`serial_tx_<ID>` / `serial_rx_<ID>` (int16 × 24 スロット) をやりとりする。

### 1.2 操舵のスロット (MODE_DAMIAO、1台 6 スロット)

| 向き | +0 | +1 | +2 | +3 | +4 | +5 |
|---|---|---|---|---|---|---|
| 指令 | mode (0 脱力 / 1 VEL / 2 POS_VEL) | 目標 (位置 0.001 rad、速度 0.01 rad/s) | 速さ上限 0.01 rad/s | — | — | — |
| 帰還 | 状態 (0 / 1 / 15 ラッチ / 7 暴走 / 8〜 故障) | 受信回数 | 内部位置 0.1 rad | 位置 0.001 rad | 速度 0.01 rad/s | トルク 0.001 N·m |

単位の正本は ros2can のファーム `damiao.cpp`。`rrst-ros2-ws` の `main` の `damiao_ctrl` は速度を 0.001 と書いていて古い (写すと速度上限が 10 倍になる)。`test_damiao_slots` で確かめている。

### 1.3 ファーム側の安全 (tr_damiao_205) **[実装済]**

次のどれかでモータを脱力させて**ラッチ**する。PC が一度 mode = 0 を送るまで再始動しない。

- PC からの指令が 300 ms 途絶えた
- モータが故障コードを返した
- 有効中のモータから 200 ms 返事が無い
- 暴走 (指令と逆向きに速く回ったまま減速しない、または上限より速い、が 0.2 s 続いた)。2026-11-17 に BR で DM3519 から煙が出た件 (原因は1相の断線) から入った見張り

**CAN の線は Damiao 専用にする。** Damiao の CAN ID (0x100 + ID、0x200 + ID) は、ros2can の他のモードやロボマスと重なるため。

---

## 2. 座標系と記号

- 機体座標: $x$ 前、$y$ 左、角度は反時計回りが正、前向きが 0 (ROS と同じ)。
- 機体速度 $\boldsymbol\nu = (v_x, v_y, \omega)$。`cmd_vel` の `linear.x`, `linear.y`, `angular.z`。
- モジュール $i$ の取り付け位置 $\mathbf r_i = (x_i, y_i)$。今は1つで、`module_x/y` = (0.25, 0.25)【仮置き】。
- ステア角 $\theta_i$ (機体座標)、目標 $\theta_i^*$。可動域 $|\theta_i| \le L$ (`steer_limit` = $\pi$)。
- 車輪の周速 $s_i$ [m/s] (逆転は負)、車輪半径 $r_w$、車輪の角速度 $\Omega_i = s_i / r_w$。
- 制御周期 $\Delta t = 0.02$ s (50 Hz)。どのノードも同じ。
- 添字 $n$ は公称値 (コントローラが「そうだと思っている」値)、$r$ は参照 (目標の軌道)。

---

## 3. 全体構成 (今とこの先)

### 3.1 今 **[実装済]**

```
joy ─ tr_joy_teleop ─ cmd_vel_raw ─ tr_motion_profile (S 字) ─ cmd_vel
                                                                 │
                                                       tr_swerve_kinematics
                                         steer/angle_target │        │ drive/speed_target
                                                            ▼        ▼
                                                 tr_steer_dm2325   tr_pid (FF+PID)
                                                  ⇅ ros2can 205      │ drive/duty
                                                  DM2325 (ESC 内     ▼
                                                  で位置制御)      tr_drive_735 ⇅ ros2can (MES)
                                     steer/angle ◀─┘             drive/speed ◀─┘
```

| 層 | 周期 | 役割 |
|---|---|---|
| teleop | joy の 20 Hz | スティック → 速度指令。R1 を押している間だけ |
| S 字整形 | 50 Hz | 加速度とジャークに上限を付ける |
| 運動学 | cmd_vel ごと | 機体速度 → ステア角と車輪速度。有限ステアの向きを選ぶ |
| 操舵 | 50 Hz (ESC の中はもっと速い) | 目標角を ESC に渡す。原点合わせ |
| 駆動 | 50 Hz | 車輪速度 → duty |

### 3.2 この先の形 **[決定] / [検討中]**

```
           ┌──────────── 自己位置 (AMCL + UST-30LX)  [検討中]
           │                  │ map → odom
 参照軌道 ─┤               オドメトリ (車輪 + ステア + IMU)  [案]
           │                  │
       [MPPI] 自動で寄せる区間だけ  [決定: odom ができてから]
           │ cmd_vel_raw
 teleop ───┴─(切り替え)─ S 字整形 ─ (壁で直進補正 [案]) ─ 運動学 ─ 操舵 / 駆動
                                                         │
                                       ステアの S 字参照 [案]   駆動の DOB [案]
```

上の層ほど遅く「どこへ行くか」を決め、下の層ほど速く「言われたとおりに動かす」。BR の参照実装 (`tools/swerve_stack/MODEL.md`) と同じ考え方。

---

## 4. 現状の仕様 (層ごとの式)

### 4.1 teleop (`tr_joy_teleop`) **[実装済]**

$$
v_x = V_{\max}\,\mathrm{dz}(L_y),\qquad v_y = V_{\max}\,\mathrm{dz}(L_x),\qquad \omega = \Omega_{\max}\,\mathrm{dz}(R_x)
$$

- $V_{\max} = 0.5$ m/s、$\Omega_{\max} = 1.0$ rad/s (ソースの `#define`、初回は控えめ)。
- $\mathrm{dz}$ は不感帯 0.1。
- R1 を押していないときは 0 を送る。joy を受けたときだけ送る (`joy_node` の `autorepeat_rate` 20 Hz に頼っている)。

### 4.2 S 字整形 (`tr_motion_profile`, `jerk_limited_filter.hpp`) **[実装済]**

**目的**: 急な加速や急停止での車輪の滑りと機体の揺れを減らす。加速度 $A$ とジャーク (加速度の変化の速さ) $J$ に上限を付ける。

#### 4.2.1 1 次元の S 字の基本式 (考え方の土台)

加速度を 0 から $A$ まで傾き $J$ で上げるのにかかる時間は $T_j = A/J$。速度を $\Delta v$ 変えるとき:

- **$A$ に届く場合** ($\Delta v \ge A^2/J$):

$$
T = \frac{\Delta v}{A} + \frac{A}{J}
$$

- **$A$ に届かない場合** ($\Delta v < A^2/J$): 加速度の山は $\sqrt{J\Delta v}$ で、

$$
T = 2\sqrt{\Delta v / J}
$$

どちらでも進む距離は $D = \dfrac{v_0 + v_1}{2}\,T$ (加速度の形が左右対称なので)。

**例**: 今の値 ($A = 1.5$ m/s²、$J = A J_n = 7.5$ m/s³) で 0.5 m/s から止まると、$\Delta v = 0.5 \ge A^2/J = 0.3$ なので $T = 0.5/1.5 + 0.2 = 0.53$ s。台形 ($J = \infty$) なら 0.33 s。

#### 4.2.2 逐次版 (1 周期ずつ進める形)

目標が毎周期変わる (スティックで動かす) ので、計画を前もって作らず、毎周期「今の差 $e = v^* - v$ に間に合うように止まれる加速度」を選ぶ。

連続時間で考えると、加速度 $a$ からジャーク $J$ で 0 に戻す間に速度は $a^2/(2J)$ 進む。これがちょうど残りの差 $|e|$ になる加速度は $\sqrt{2J|e|}$。離散化 (1 周期の遅れ) を入れて直したのが次の式 (指示書 `docs/scurve_prompt.md` §3.4 の追記で合意した形):

$$
x^* = \mathrm{sign}(e)\,J\left(-\frac{\Delta t}{2} + \sqrt{\frac{\Delta t^2}{4} + \frac{2|e|}{J}}\right)
$$

$$
a \leftarrow \mathrm{clip}\big(\mathrm{clip}(x^*,\ a - J\Delta t,\ a + J\Delta t),\ -A,\ A\big),\qquad v \leftarrow v + a\,\Delta t
$$

- 目標の近くでは揃える ($|e| < J\Delta t^2$ かつ $|a| < J\Delta t$ なら $v = v^*$、$a = 0$)。
- 指示書の原文の式 ($\sqrt{2J|e|}$ をそのまま使う形) は、減速の途中で加速し直し、行き過ぎが $O(A\Delta t)$、到着が 4〜5 周期遅れた。今の式は行き過ぎが約 $0.11\,J\Delta t^2$ (今の値で 0.3 mm/s)、到着は 1 周期以内。

#### 4.2.3 ベクトル版 (今 TR で使っている形)

$v_x$, $v_y$ を軸ごとに別々に S 字にすると、加速の途中で片方だけ先に目標に届き、**速度の向きが歪む**。独ステでは速度の向きがそのままステア角なので、ステアが無駄に振れる。そこで3軸をまとめて扱う。

1. 各軸を加速度の上限で割った**正規化した空間**に移す: $\tilde\nu_i = \nu_i / A_i$。この空間では加速度のノルム $\|\tilde a\| \le 1$、ジャークのノルム $\le J_n$。ここで $J_n = J/A$ [1/s] (`jerk_norm`)。
2. 残りの差 $\tilde e = \tilde\nu^* - \tilde\nu$ の向き $\hat u = \tilde e / \|\tilde e\|$ に、欲しい加速度の大きさをとる:

$$
s = \min\!\left(1,\ J_n\left(-\frac{\Delta t}{2} + \sqrt{\frac{\Delta t^2}{4} + \frac{2\|\tilde e\|}{J_n}}\right)\right)
$$

3. 加速度の変化 $\Delta\tilde a = s\hat u - \tilde a$ を、ノルムが $J_n\Delta t$ 以下になるように縮める。
4. $\tilde a \leftarrow \tilde a + \Delta\tilde a$ を、$\|\tilde a\| \le 1$ の球に縮める (球への射影なので、変化の上限は保たれる)。
5. $\tilde\nu \leftarrow \tilde\nu + \tilde a\,\Delta t$。元の単位に戻すには $A_i$ を掛ける。

**性質**: $\tilde a$ と $\tilde e$ が同じ向きなら $\Delta\tilde a$ も同じ向きなので、**目標の向きが一定なら速度の向きは変わらない**。止まった所から斜めに走り出しても曲がらない。各軸のジャークの上限は $A_i J_n$ になる。

#### 4.2.4 値の選び方: $J_n$ と揺れ

加速度を $T_j = A/J = 1/J_n$ かけて上げ下げするのは、加速度の指令に「幅 $T_j$ の移動平均」をかけるのと同じ。移動平均の周波数特性は $f = k/T_j$ ($k = 1, 2, \dots$) で 0 になる。よって

$$
T_j = \frac{k}{f_n}\quad\Longleftrightarrow\quad J_n = \frac{f_n}{k}
$$

なら、固有振動数 $f_n$ の揺れ (機体のたわみ、上物の揺れ) を励起しない (残留振動が 0)。

**今の値 `jerk_norm` = 5.0【仮置き】は「5 Hz の揺れを消す」値。** 実機の揺れの周波数を測ったら、それに合わせるのが筋。

BR の参照実装での比較 (直進、5 Hz・減衰比 0.02 の揺れ、PID+FF+DOB、シード 3 本の平均。`tools/swerve_stack/results_profile.txt`):

| 構成 | 位置 RMS [mm] | ジャーク最大 [m/s³] | 残留振動 [mm] |
|---|---:|---:|---:|
| 台形 | 10.8 | 531 | 6.6 |
| S 字 $J_n = 2.5$ | 15.7 | 262 | 2.7 |
| S 字 $J_n = 5$ | 14.5 | 215 | 2.8 |
| S 字 $J_n = 10$ | 12.3 | 342 | 3.3 |
| S 字 $J_n = 20$ | 12.6 | 268 | 8.9 |

S 字にすると、ジャークは約 1/2、残留振動は 1/2〜1/5 になる代わりに、位置の追従は 1.3〜1.8 倍悪くなる (遅れるので)。手動の TR では位置の追従より「滑らない・揺れない」が効くので、S 字を入れた。

#### 4.2.5 止め方

| 場面 | 動き |
|---|---|
| R1 を離す | teleop が 0 を送るので、S 字で減速して止まる (0.5 m/s から約 0.53 s) |
| `cmd_vel_raw` が `timeout` (0.5 s) 来ない | 減速せずに送るのをやめ、状態を 0 に戻す。下流は今までどおり自分の timeout で止まる |
| 終了 | 送るのをやめるだけ (操舵・駆動のノードが自分で停止指令を送る) |

外したいとき (運動学や駆動だけを確かめる、すぐ止めたい) は `ros2 launch tr_dokusute unit_test.launch.py profile:=off`。teleop の `cmd_vel` がそのまま運動学に届き、加速・停止は段差になる。

### 4.3 運動学と有限ステアの角度選び (`tr_swerve_kinematics`, `swerve_kinematics.cpp`) **[実装済]**

**剛体の速度の式**: 車輪の位置での速度は $\mathbf v_i = \mathbf v + \omega\hat{\mathbf z}\times\mathbf r_i$ なので、

$$
\mathbf v_i = \begin{pmatrix} v_x - \omega y_i \\ v_y + \omega x_i \end{pmatrix},\qquad
\phi_i = \operatorname{atan2}(v_{i,y},\ v_{i,x}),\qquad |\mathbf v_i| = \sqrt{v_{i,x}^2 + v_{i,y}^2}
$$

**有限ステアの角度選び**: 向き $\phi_i + k\pi$ はどれも同じ動きになる ($k$ が奇数なら車輪を逆に回す)。その中から、可動域に入って今の角度に一番近いものを選ぶ。

$$
\theta_i^* = \operatorname*{arg\,min}_{\substack{c = \phi_i + k\pi,\ k = -3..3 \\ |c| \le L}} |c - \theta_i|,\qquad
\sigma_i = \begin{cases} +1 & k\ \text{偶数} \\ -1 & k\ \text{奇数}\end{cases}
$$

$L \ge \pi/2$ にしておけば、候補は $\pi$ おきなので必ず1つは範囲に入る。$L$ を小さくしすぎると警告を出して $\pi/2$ にする。**何周でも回れるようにしないのは、配線のねじれを防ぐため** (BR の無限ステアとの違い)。

**向きが合うまで車輪を絞る**:

$$
s_i = \sigma_i\,|\mathbf v_i|\,\max\big(0,\ \cos(\theta_i^* - \theta_i)\big)
$$

90° 以上ずれていれば車輪は回らない。$\cos$ にしているのは、「車輪の速度のうち、進みたい向きの成分」がちょうど $|\mathbf v_i|\cos(\text{ずれ})$ だから。

**止まっているとき**: $|\mathbf v_i| < 0.02$ m/s ならステアの目標を更新せず (前の向きを保つ)、車輪は 0。速度 0 のベクトルには向きが無く、atan2 が暴れるため。

**入力が無いとき**: 今のステア角が timeout (0.5 s) 届かなければ何も出さない。指令が途切れていた後は、目標を今の角度から始める (止まっている間に手で回されても急に戻らないように)。

BR の参照実装との違い: 逆転に罰則 ($p_{\rm flip}$) を付けていない。不感帯にヒステリシスが無い (BR は動き出し 0.10、止まる 0.05 m/s)。→ [7.4](#74-運動学を複数ユニット向けに直す-案)

### 4.4 操舵 (`tr_steer_dm2325`) **[実装済]**

#### 4.4.1 角度の換算

DM の出力軸の位置を $p$、ステア軸の角度を $\theta$、出力軸からステア軸への減速比を $G$ (`gear_ratio`)、向きを $\sigma_s = \pm 1$ (`sign`)、車輪が前を向くときの位置を $p_0$ (`offset_rad`) として、

$$
\theta = \frac{\sigma_s\,(p - p_0)}{G},\qquad p^* = p_0 + \sigma_s G\,\theta^*
$$

DM の位置は $\pm 12.5$ rad (P_MAX) で折り返す。`kHomingPositionLimit` = 12.0 rad を超える範囲で原点を探そうとしたら止める。

#### 4.4.2 制御

PC では PID をしない。ESC の **POS_VEL モード**に、目標位置 $p^*$ と速さの上限 `vel_limit` (5 rad/s【仮置き】、ファームの上限 45.6) を送るだけで、位置の制御は ESC の中で回る。

ESC の POS_VEL の中身は、ほぼ「速さに上限を付けた位置制御」とみなせる:

$$
\dot p \approx \mathrm{clip}\big(K_{\rm esc}(p^* - p),\ \pm v_{\rm lim}\big)
$$

$K_{\rm esc}$ も加速の仕方も分かっていない (ESC の設定次第)。→ [7.3](#73-ステアの-s-字参照-案)

#### 4.4.3 原点合わせ (`steer_homing.hpp`)

円板 (直径 $D$ = 163 mm) に、フォトセンサを遮る円弧のフラグ ($\ell$ = 64.01 mm) が付いている。DM の出力軸で見たフラグの幅は

$$
w = G\,\frac{\ell}{D/2} = \frac{64.01}{81.5} = 0.785\ \text{rad} \approx 45^\circ
$$

手順:

1. 起動時にフラグの中にいたら、$-$ 向きに回ってフラグから出る。
2. $+$ 向きに回して、フラグに入る端 $e_1$ と出る端 $e_2$ を記録する。
3. 折り返して $-$ 向きに回し、もう一度入る端 $e_3$ と出る端 $e_4$ を記録する。
4. 中心を $c = (e_1 + e_2 + e_3 + e_4)/4$ とし、$p_0 = c - \sigma_s G\,\theta_{\rm flag}$ (`flag_center_rad`【仮置き】) にする。

**なぜ往復するか**: センサの値は遅れて届く (ファームのデバウンス 3 × 5 ms など)。遅れを $\tau_d$、速さを $v_h$ とすると、端は進む向きに $v_h\tau_d$ だけ行き過ぎた所で見つかる。往復すると行き過ぎの向きが逆になるので、平均すると打ち消し合う:

$$
\frac{(e_1 + v_h\tau_d) + (e_2 + v_h\tau_d) + (e_3 - v_h\tau_d) + (e_4 - v_h\tau_d)}{4} = \frac{e_1 + e_2 + e_3 + e_4}{4}
$$

**失敗の判定**: 測った幅が $|w_{\rm meas} - w|/w > 0.3$ なら失敗にする (別の物を拾った・センサの誤動作・ギア比の設定違いに気づくため)。他に、時間切れ (30 s)、帰還かセンサの値が途絶えた、ESC の故障でも失敗にして脱力する。やり直しは `/steer/home`。

### 4.5 駆動 (`tr_pid` + `tr_drive_735`) **[実装済]**

#### 4.5.1 速度の計測

エンコーダのカウントを $c$、1 回転のカウントを $C$ (`counts_per_rev` 1024【仮置き】)、向きを $\sigma_e$ として、帰還が届くたびに

$$
v_{\rm raw} = \sigma_e\,\frac{\Delta c}{C}\cdot\frac{2\pi r_w}{\Delta t_{\rm rx}},\qquad
\hat v \leftarrow \hat v + 0.3\,(v_{\rm raw} - \hat v)
$$

後ろの式は 1 次のローパス。重み $\alpha = 0.3$ のとき、時定数はおよそ $\tau \approx \Delta t_{\rm rx}(1-\alpha)/\alpha \approx 2.3\,\Delta t_{\rm rx}$。エンコーダは PCNT が ±32767 で戻るので、`serial_rx_<ID>_unwrapped` を使う。

#### 4.5.2 制御則

$$
d = \mathrm{clip}\Big(k_{ff}\,s_r + K_p e + \mathrm{clip}\big(K_i\!\int e\,dt,\ \pm I_{\max}\big) + K_d\,\dot e,\ \pm d_{\max}\Big),\qquad e = s_r - \hat v
$$

- $d$ は duty (±255)、$s_r$ は目標の車輪速度 (`drive/speed_target`)。
- **今は $k_{ff}$ = 127.5 (= 255 / 2.0 m/s)【仮置き】、$K_p = K_i = K_d = 0$ で、フィードフォワードだけ。** エンコーダの向きと $C$ が合ってから上げる。
- I 項だけに別の上限 $I_{\max}$ (`integral_limit` 50【仮置き】) を付けている (`limited_pid.hpp`)。引っかかって溜まった I 項で飛び出さないため。中身は `common` の `PIDController` を2つ (P と D の組、I だけの組) 使い、和を $\pm d_{\max}$ で切る。I は台形則で積分する。
- 目標が timeout 来なければ何も出さない。計測値が来なければ FF だけ出す。

$k_{ff}$ の意味は [5.2](#52-駆動-ブラシ付き-dc-モータ-735) で式から説明する。

### 4.6 外乱オブザーバ (`dob_node`) **[実装済・未使用]**

機体の3軸 ($v_x, v_y, \omega$) それぞれに、公称モデル $P_n(s) = K/(Ts+1)$ (入力: 速度指令 $u$、出力: 速度 $v$) を置く。外乱 $d$ は入力側に入るとする ($v = P_n(u + d)$)。

$$
\hat d = Q(s)\big(P_n^{-1}(s)\,v - u\big),\qquad Q(s) = \frac{1}{\tau s + 1},\qquad u = u_{\rm ref} - \hat d
$$

$P_n^{-1}$ は微分を含む (プロパーでない) ので、微分を使わない形に分けて実装している:

$$
Q P_n^{-1} v = \frac{1}{K}\left(T\,\frac{s}{\tau s + 1} + \frac{1}{\tau s + 1}\right)v,\qquad
\frac{s}{\tau s+1}v = \frac{v - \mathrm{LPF}(v)}{\tau}
$$

離散化 (後退オイラー、$\alpha = \Delta t/(\tau + \Delta t)$):

$$
v_f \leftarrow v_f + \alpha(v - v_f),\quad u_f \leftarrow u_f + \alpha(u - u_f),\quad
\hat d = \frac{T\,(v - v_f)/\tau + v_f}{K} - u_f
$$

補償は軸ごとに $\pm$`max_disturbance` で切る。**`odom` (計測した機体速度) が要るので、実機ではまだ使えない。** → [7.6](#76-オドメトリを作る-案)、[7.7](#77-駆動軸の-dob-案)

### 4.7 安全のまとめ **[実装済]**

| 何が止まったら | 誰が | どう止めるか |
|---|---|---|
| joy / コントローラ | `tr_motion_profile` | 0.5 s で送るのをやめる |
| `cmd_vel` | `tr_swerve_kinematics` | 何も出さない |
| ステアの目標・帰還 | `tr_steer_dm2325` | 脱力を送る (故障ならラッチ) |
| duty | `tr_drive_735` | 0 を送る |
| PC → ESP32 | ファーム | 300 ms でラッチ (脱力) |
| ESC の返事 | ファーム | 200 ms でラッチ |
| 終了 (Ctrl+C) | 操舵・駆動のノード | 通信が切れる前 (pre-shutdown) に停止指令を3回送る |

**注意**: MES 基板 (駆動) のファームには、通信が途絶えたときに止まる仕組みが無い。最後の duty を保持し続ける。だからノードの終了時の停止指令が大事。**止めるのは Ctrl+C。Ctrl+Z (一時停止) では停止指令が出ない。**

---

## 5. プラントのモデル (理論)

コードにはまだ入っていない、「機体を数式で書くとどうなるか」。値を決めるときと、MPPI・DOB の公称モデルを作るときの土台。

### 5.1 機体 (平面 3 自由度)

$$
m\,\dot{\mathbf v} = \sum_i \mathbf F_i,\qquad I_z\,\dot\omega = \sum_i \mathbf r_i \times \mathbf F_i
$$

タイヤの力は、接地点の速度を車輪の前後 $\mathbf e_i$ と横 $\mathbf n_i$ に分けて

$$
F_{x,i} = C_x\,(r_w\Omega_i - \mathbf v_{c,i}\cdot\mathbf e_i),\qquad F_{y,i} = -C_y\,\mathbf v_{c,i}\cdot\mathbf n_i,\qquad \|\mathbf F_i\| \le \mu N_i
$$

最後の不等式が摩擦円。加速度の上限 $A$ は、本来ここから決まる: すべらない条件は大まかに $A \lesssim \mu g$ (全輪駆動で荷重が均等なら)。$\mu = 0.5$ なら 4.9 m/s² で、今の 1.5 m/s² は控えめ。ただし TR は今1輪駆動なので、駆動力が出るのは1輪分だけ。

### 5.2 駆動 (ブラシ付き DC モータ 735)

インダクタンスを無視すると、電圧 $V = (d/255)V_b$ ($V_b$ は電源電圧) に対して

$$
i = \frac{V - k_e\,\omega_m}{R},\qquad J_{\rm eq}\,\dot\Omega = \frac{k_t}{R}\big(V - k_e\,n\Omega\big)\,n - b\,\Omega - r_w F_x
$$

($n$ はモータから車輪への減速比、$\omega_m = n\Omega$)。まとめると 1 次遅れ:

$$
T_d\,\dot s + s = K_d\,d - (\text{負荷}),\qquad
T_d = \frac{J_{\rm eq}}{\dfrac{k_t k_e n^2}{R} + b},\qquad
K_d = \frac{r_w\,n\,k_t V_b / (255R)}{\dfrac{k_t k_e n^2}{R} + b}
$$

$J_{\rm eq} = J_w + \dfrac{m}{N_{\rm drive}}r_w^2$ は、車輪の慣性に「機体の質量のうち、その輪が受け持つ分」を足したもの。

**$k_{ff}$ の意味**: 負荷が無い定常では $s = K_d\,d$ なので、目標速度 $s_r$ を出す duty は

$$
d = \frac{s_r}{K_d}\quad\Longrightarrow\quad k_{ff} = \frac{1}{K_d}\ \ [\text{duty}/(\text{m/s})]
$$

今の 127.5 は「duty 255 で 2.0 m/s」と仮定した値。**実際の $K_d$ は測る** ([8.2](#82-駆動の同定-k_d-t_d-を測る))。電源電圧が下がると $K_d$ も下がる ($V_b$ に比例) ので、電圧で補正する手もある。

### 5.3 操舵

ESC の中の位置制御を、[4.4.2](#442-制御) の「速さに上限の付いた 1 次遅れ」とみなすのが今の想定。横力がステアを戻そうとするモーメント (トレール $t_p$ による $t_p F_y$) と摩擦は ESC の位置ループが吸収する。PC から見えるのは「目標を送ってから向き切るまでの時間」だけ。

---

## 6. 考えていること・やりたいこと

本人の方針として決めたこと・言っていること。

### 6.1 S 字 **[実装済]**

手動でも加速を滑らかにして、滑りと揺れを減らす。値は【仮置き】で、実機で合わせる:

- 滑るなら `accel_max` を下げる。
- 揺れるなら、揺れの周波数 $f_n$ を測って `jerk_norm` = $f_n$ にする ([4.2.4](#424-値の選び方-j_n-と揺れ))。

### 6.2 MPPI **[決定: 後で]**

**odom と自己位置ができてから**入れる。TR は手動操縦なので、使うのは「自動で寄せる区間」(例: トランスファーの前で位置を合わせる)。BR の MPPI は何周でも回れるステアを前提にしているので、そのままでは使えない → [7.8](#78-tr-向けの-mppi-案)。

### 6.3 LiDAR の割り振り **[検討中]**

手持ちは UST-30LX、TG30、LD19 の3台。

| | UST-30LX | TG30 | LD19 |
|---|---|---|---|
| 届く距離 | 30 m | 30 m | 12 m |
| 回数 | **40 Hz** | 10 Hz (設定) | 10 Hz |
| 角度の細かさ | **0.25°** | 約 0.5° | 約 0.8° |
| 見える範囲 | 270° | 360° | 360° |

- **一番性能の良い UST-30LX を自己位置 (AMCL) に使う**のは妥当。高さ 0.185 m で写るのは L1 の側面・ランプ・階段・ピラーだけ (柵は低くて写らない) なので、見える物が少なく遠い。遠くまで細かく見える UST が一番効く。
- 他の2台は TR と BR に1台ずつ載せて、直進補正 (壁に沿って向きを保つ) に使いたい。
- **1台の LiDAR で、自己位置と直進補正の両方ができる** (同じ `/scan` を2つのノードに渡せばよい)。UST を載せるロボットに、直進補正のためだけに2台目は要らない。2台目に意味があるのは、UST の後ろ 90° を補うときと、別の高さを見るとき。
- **補正に使う壁が、その高さで写るか**が先に決まる。V1.1 では外周バリア・センターディバイダーが 50 mm、境界が 100 mm。0.185 m の LiDAR にはどちらも写らない。柵に沿わせたいなら、その LiDAR は柵より低く付ける。
- BR に何を積むかは、BR の担当 (山本さん・nozomu さん) と相談する。

### 6.4 壁の検出 (`nr27_wall_detection`) **[実装済・実機の調整中]**

RANSAC で壁の直線を当てはめ、ヨーの誤差 `wall_detection/angle` と距離 `wall_detection/distance` を出す。判定がうまくいかないので、rviz で中身 (候補の面と弾いた理由) を見られるようにした。これを直進補正に使う → [7.5](#75-壁を見て直進補正-案)。

### 6.5 シムで実験する **[検討中]**

dev_ws の Gazebo (BR のシム環境) に nr27 の AMCL をつないで、LiDAR と自己位置の実験をしたい。今のシムの LiDAR は 10 Hz・640 点・12 m・360° (LD19 と TG30 の間くらい) で固定。UST との違いを試すには、xacro に機種の切り替えを足す必要がある。

---

## 7. アイデア (式つき)

採用は未定。上ほど今すぐ効く。

### 7.1 駆動の PI を極配置で決める **[案]**

[5.2](#52-駆動-ブラシ付き-dc-モータ-735) の 1 次遅れ $G(s) = K_d/(T_d s + 1)$ に PI $C(s) = K_p + K_i/s$ を付けると、閉ループの特性方程式は

$$
T_d\,s^2 + (1 + K_d K_p)\,s + K_d K_i = 0
$$

これを $s^2 + 2\zeta\omega_c s + \omega_c^2$ に合わせると

$$
K_p = \frac{2\zeta\omega_c T_d - 1}{K_d},\qquad K_i = \frac{\omega_c^2\,T_d}{K_d}
$$

- $\zeta = 0.7\sim 1$。
- $\omega_c$ は速度の計測のローパス (時定数 $\tau$) と制御周期より十分遅くする: $\omega_c \lesssim 1/(5\tau)$、かつ $\omega_c \lesssim 2\pi\cdot 50/10 \approx 30$ rad/s。
- FF ($k_{ff} = 1/K_d$) が定常分を受け持つので、フィードバックは誤差の分だけ。

### 7.2 S 字の加速度をフィードフォワードに使う **[案]**

S 字は速度だけでなく加速度 $a_r$ も持っている (`filter.accel()`)。駆動の FF に加速の分を足せる:

$$
d = k_{ff}\,s_r + k_{a}\,\dot s_r + (\text{PID}),\qquad k_a = \frac{T_d}{K_d}
$$

$\dot s_r$ は車輪の加速度の参照で、機体の加速度 $\mathbf a_r$ から $\dot{\mathbf v}_i = \mathbf a_{r,xy} + \dot\omega\,\hat z \times \mathbf r_i$ を車輪の向きに射影して得る (ステアが回っている間の項は小さいとして無視)。1 次遅れの遅れ分を先回りして打ち消す。BR の参照実装ではこれで車輪速度の誤差が約半分になった。

### 7.3 ステアの S 字参照 **[案]**

今はステアの目標角を ESC に一気に送っている。加速の仕方は ESC 任せ。代わりに、PC でジャーク制限つきの参照 $\theta_r(t)$ を作り、毎周期その途中の点を送る。

止まるまでの距離を見て減速を始める (S 字版の「止まれる速度」):

$$
d_{\rm stop}(v) = \frac{v}{2}\left(\frac{v}{A_s} + \frac{A_s}{J_s}\right)\quad (v \ge A_s^2/J_s\ \text{のとき})
$$

加速度 $a$ を 0 に戻す間 ($T = a/J_s$) にも進むので、その分を先読みする:

$$
d_{\rm ramp} = \omega_s T + \frac{a T^2}{2} - \frac{J_s T^3}{6}
$$

BR の参照実装 (`ref_profile.py` の `_update_jerk_limited`) で、この先読みを入れて 1 rad のステップの行き過ぎが 0.139 rad → 0 になった。**ただし BR の比較では、ステアの S 字は効果が小さく (ジャークが少し増えた)、既定は切りにしている。** TR で入れるのは、ESC の POS_VEL の動きで困ったとき (ステアの振れで機体が揺れる、など)。

送るときは `vel_limit` を参照の速さ $|\dot\theta_r|$ より少し大きくして、ESC の上限で参照が削られないようにする。

### 7.4 運動学を複数ユニット向けに直す **[案]**

ユニットを増やすときに要ること:

1. **向き待ちの倍率を全輪で揃える**。今は輪ごとに $\cos(\text{ずれ})$ を掛けているが、4 輪で倍率が違うと輪どうしが引っ張り合い、機体の動きが指令と違う向きに歪む。全輪に同じ倍率を掛ける:

$$
c = \min_i \max\big(0,\ \cos(\theta_i^* - \theta_i)\big),\qquad s_i = \sigma_i\,|\mathbf v_i|\,c
$$

   こうすると、どの輪も同じ割合で遅くなるので、機体速度は $c\,\boldsymbol\nu$ になって向きが保たれる (BR の MPPI の予測モデルは平均を使っている)。
2. **逆転の罰則**: 角度選びに $p_{\rm flip}[k\ \text{奇数}]$ を足して、近い角度でも逆転を避ける。駆動の向きがぱたぱた変わるのを防ぐ。
3. **不感帯のヒステリシス**: 動き出し 0.10 m/s、止まる 0.05 m/s のように2段にして、しきい値の近くでの向きの暴れを防ぐ。
4. **24 スロットをまとめて送るノード**: 今は機構ノードが `serial_tx_<ID>` の 24 スロットすべてを送っている。複数ユニットで同じ ID を共有すると、互いのスロットを 0 で上書きする。

### 7.5 壁を見て直進補正 **[案]**

`wall_detection/angle` $e_\psi$ は「ロボットがこの角度だけ反時計回りに回ると壁に正対 (または平行) になる」量。これで旋回の指令を直す:

$$
\omega_{\rm cmd} = \omega_{\rm teleop} + K_\psi\,e_\psi\qquad (\texttt{valid} = \text{true のときだけ})
$$

横の壁との距離を保つなら、目標距離 $d^*$ に対して (左の壁、`target_normal_deg` = 90 のとき)

$$
v_{y,\rm cmd} = v_{y,\rm teleop} + K_y\,(d - d^*)
$$

(左の壁に近すぎる $d < d^*$ なら右へ、つまり $v_y < 0$)。

**ゲインの上限 (遅れの余裕)**: 角度のループは「積分 1 つ + むだ時間 $\tau_d$」で、開ループは $L(s) = K_\psi e^{-s\tau_d}/s$。交差周波数は $\omega_c = K_\psi$ で、位相余裕は

$$
\mathrm{PM} = \frac{\pi}{2} - K_\psi\,\tau_d
$$

PM を 45° 以上にするには $K_\psi \le \pi/(4\tau_d)$。$\tau_d$ は「スキャン周期の半分 + LPF の時定数 + 制御周期」くらい:

| LiDAR | $\tau_d$ の目安 | $K_\psi$ の上限 | おすすめ |
|---|---|---|---|
| UST-30LX (40 Hz) | 0.0125 + 0.03 + 0.02 ≈ 0.06 s | 13 /s | 3〜6 /s |
| TG30・LD19 (10 Hz) | 0.05 + 0.03 + 0.02 ≈ 0.10 s | 7.8 /s | 2〜4 /s |

10 Hz の LiDAR で使うときは、wall_detection の値も変える: `inlier_threshold` 0.03 → 0.05 (点のばらつきが大きい)、`warm_start_max_frames` 20 → 5 (今の値は「40 Hz で 0.5 s ごとに探し直す」用)。odom や IMU があれば `use_odom_prediction: true` で間を埋める。

### 7.6 オドメトリを作る **[案]**

AMCL・DOB・MPPI のどれにも要る。各輪の計測 (速さ $\hat s_i$、角度 $\theta_i$) から、輪の速度ベクトル $\hat s_i(\cos\theta_i, \sin\theta_i)$ が得られる。これと剛体の式 [4.3](#43-運動学と有限ステアの角度選び-tr_swerve_kinematics-swerve_kinematicscpp) を並べると

$$
\underbrace{\begin{pmatrix} 1 & 0 & -y_i \\ 0 & 1 & x_i \end{pmatrix}}_{A_i}\boldsymbol\nu = \hat s_i\begin{pmatrix}\cos\theta_i \\ \sin\theta_i\end{pmatrix} =: \mathbf b_i
$$

全輪を縦に積んで最小二乗で解く:

$$
\hat{\boldsymbol\nu} = (A^\top A)^{-1}A^\top\mathbf b
$$

- **2 輪以上**あれば $A$ の階数が 3 になって解ける。残差 $\|A\hat{\boldsymbol\nu} - \mathbf b\|$ が大きければ、どれかの輪が滑っている。
- **今の 1 輪では $\omega$ が決まらない。** IMU のジャイロで $\omega$ をもらえば、$(v_x, v_y) = \mathbf b_1 + \omega(y_1, -x_1)$ で残りが出る。
- 向きは IMU のヨー (ジャイロの積分) を使う方が、車輪から出すより滑りに強い。
- 位置は $\mathbf p \leftarrow \mathbf p + R(\psi)\,\hat{\boldsymbol\nu}_{xy}\,\Delta t$ で積分し、`odom → base_link` として出す。AMCL がその上の `map → odom` を直す。

### 7.7 駆動軸の DOB **[案]**

今の `dob_node` は機体の3軸なので odom が要る。**車輪 1 軸ずつ**なら、エンコーダだけでできる。公称モデルは [5.2](#52-駆動-ブラシ付き-dc-モータ-735) の $K_d/(T_d s + 1)$ で、`dob_node` と同じ式がそのまま使える (入力は duty、出力は車輪速度)。

- 坂・段差・床の違いのような、ゆっくり変わる外乱を消す。BR の参照実装では、DOB で車輪速度の誤差がさらに半分になり、坂では IMU の重力 FF が要らなくなった。
- **DOB に渡す入力は、実際に出した値 (飽和した後の duty) にする。** 飽和する前の値を渡すと、飽和で削られた分まで外乱と見なして推定が巻き上がる。
- FF で入れた既知の負荷 (重力など) は、公称モデルの一部として DOB から引いておく。引かないと同じ負荷を二重に補償する。
- エンコーダの量子化ノイズを $T_d/\tau$ 倍に増やすので、$\tau$ (Q フィルタの時定数) は控えめに大きくする。

### 7.8 TR 向けの MPPI **[案]**

BR の MPPI (`tools/swerve_stack/mppi.py`、25 Hz、ホライズン 1 s、300 サンプル) を下敷きにして、TR の違いを入れる。

**予測モデル** (1 ステップ $\Delta t_m$):

1. 指令 $\mathbf u$ から各輪の向きを出し、**TR と同じ角度選び** (可動域 $\pm\pi$、逆転) で $\theta_i^*$ にする。$\theta_i$ は速さの上限で $\theta_i^*$ に近づく。
2. 向きが合っていない輪は進めない: $c = \min_i \max(0, \cos(\theta_i^* - \theta_i))$ ([7.4](#74-運動学を複数ユニット向けに直す-案) と同じ形)。
3. 機体速度は S 字 ([4.2.3](#423-ベクトル版-今-tr-で使っている形)) で $c\,\mathbf u$ に近づく (MPPI と実機で同じ加速の制限を使う)。
4. $\mathbf p \leftarrow \mathbf p + R(\psi)\,\boldsymbol\nu_{xy}\Delta t_m$、$\psi \leftarrow \psi + \omega\Delta t_m$。

**コスト** (BR と同じ形。2 行目が有限ステアのための項):

$$
\begin{aligned}
J = \sum_k \Big[&q_p\|\mathbf p - \mathbf p_r\|^2 + q_\psi\,\mathrm{wrap}(\psi - \psi_r)^2 + q_v\|\mathbf u - \mathbf u_r\|^2 + r_{\Delta u}\|\mathbf u_k - \mathbf u_{k-1}\|^2 \\
&+ w_{\rm travel}\sum_i|\Delta\theta_i| + w_{\rm lim}\sum_i\max(0, |\theta_i| - (L - m))^2 + w_{\rm align}\sum_i(1 - \cos(\theta_i^* - \theta_i))\Big]
\end{aligned}
$$

**更新**: 時間方向に相関したノイズ $\boldsymbol\varepsilon_{k,t} = a\boldsymbol\varepsilon_{k,t-1} + \sqrt{1-a^2}\,\mathbf n_{k,t}$ を $K$ 本作り、コスト $S_k$ で重みを付けて平均する:

$$
w_k = \frac{e^{-(S_k - \min S)/\lambda}}{\sum_j e^{-(S_j - \min S)/\lambda}},\qquad U \leftarrow U + \sum_k w_k\boldsymbol\varepsilon_k
$$

BR で分かったこと: $\lambda$ が小さいと有効サンプル数 $1/\sum w_k^2$ が 1 に近づき、指令が1本の乱数そのものになる ($\lambda$ = 20 で落ち着いた)。予測の刻みと呼び出し周期を揃える (ずれると計画が早送りになる)。

**到着の判定**: BR の S 字の比較で、到着判定で指令を 0 にした後も、S 字の止まるまでの分だけ機体が動いて許容から外れる件があった (旋回移動、シード 0 で向きの誤差 2.74°)。止まるまでの距離も入れて判定する:

$$
\text{到着} \iff \|\mathbf e_p\| + d_{\rm stop}(\|\mathbf v\|) < \varepsilon_p\ \ \text{かつ}\ \ |e_\psi| + d_{\rm stop}^{\omega}(|\omega|) < \varepsilon_\psi
$$

**前提**: odom ([7.6](#76-オドメトリを作る-案))、自己位置、参照の経路。どれもまだ無い。

---

## 8. 未確定の値と、確かめる手順

### 8.1 【仮置き】の一覧

| 値 | 場所 | 今 | 決め方 |
|---|---|---|---|
| `module_x/y` | kinematics | 0.25, 0.25 m | 図面か実測 |
| `steer_limit` | kinematics | $\pi$ | 配線が何周までねじれてよいか |
| `gear_ratio` | steer | 1.0 | 機構 (出力軸 → ステア軸) |
| `sign` | steer | 1 | DM を + に回して、ステアが反時計回りか |
| `flag_center_rad` | steer | 0.0 | 原点合わせの後、車輪が前を向く角度 |
| `vel_limit` | steer | 5 rad/s | 初回は控えめ。上げるならファーム上限 45.6 まで |
| `wheel_radius` | drive | 0.05 m | 実測 |
| `counts_per_rev` | drive | 1024 | 車輪を手で1回転させてカウントを見る |
| `duty_sign` / `encoder_sign` | drive | 1 / 1 | 前進の duty でカウントが増えるか |
| `kff` | pid | 127.5 | [8.2](#82-駆動の同定-k_d-t_d-を測る) |
| `kp/ki/kd` | pid | 0 | [7.1](#71-駆動の-pi-を極配置で決める-案) |
| `integral_limit` | pid | 50 | 坂・段差で要る duty の大きさ |
| `accel_max` | motion_profile | [1.5, 1.5, 3.0] | 滑らない範囲で |
| `jerk_norm` | motion_profile | 5.0 | 揺れの周波数 $f_n$ |
| teleop の上限 | ソース | 0.5 m/s, 1.0 rad/s | 慣れたら上げる |

### 8.2 駆動の同定 ($K_d$, $T_d$ を測る)

1. 車輪を浮かせる (負荷なし) か、床に置く (実際の負荷)。両方測ると負荷の分が分かる。
2. `tr_pid` の FF だけの状態 (kp = 0) で、duty を $d_0$ に段階的に入れる。
3. `drive/speed` を記録し、定常値 $s_\infty$ から $K_d = s_\infty/d_0$、63 % に届く時間から $T_d$ を読む。
4. $d_0$ を何点か変えて、$s_\infty$ が $d_0$ に比例するか見る。原点を通らない (小さい duty で動かない) なら、静止摩擦の分のオフセットを FF に足す: $d = k_{ff}s_r + d_{\rm static}\,\mathrm{sign}(s_r)$。

### 8.3 揺れの周波数 $f_n$ を測る

急停止 (S 字を切るか、`jerk_norm` を大きくする) をして、IMU の加速度か、機体に付けた物の揺れを記録し、周波数を読む。`jerk_norm` = $f_n$ にする ([4.2.4](#424-値の選び方-j_n-と揺れ))。

---

## 9. 既知の問題・注意

最後に確かめた時点 (2026-11-26〜27) のもの。

- **ESC から返事が来ていない。** `serial_rx_205` の 0〜5 番が全部 0 のままで、受信回数も 0。フォトセンサ (23 番) は届いているので、ESP32 と PC はつながっている。BR から持ってきた ESC (BR のモータ2: ESC_ID 0x02、MST_ID 0x012) に合わせて、ros2can の `generated_firmware/tr_damiao_205/src/config.hpp` の `DAMIAO_MOTORS` を書き換えた。書き込みの途中で、ros2can が2つ残っていてポートを取れなかった。書き込みの後に受信回数が増えるかを確かめる。増えなければ、ESC の本当の ID を USB-CAN の上位機で読む、CAN の H–L 間が約 60 Ω かを測る。
- **ros2can の `generated_firmware/tr_damiao_205/` はまだ git に入っていない。** ESC を BR に戻すときは、この行を `{0x01, 0x021, 45.6f}` に戻して書き込み直す。
- **原点合わせのノードは、帰還が一度も来ていなくても始まってしまう。** 最初に届いたメッセージ (受信回数 0) を「帰還あり」と数えるため、「DM の帰還が来ない」ではなく「途絶えた」という分かりにくいエラーになる。受信回数が一度でも増えるまで待つように直すとよい。
- **`tr_dokusute/.gitignore` に `test/` が書いてある。** このままだと、新しく足したテスト (`test_jerk_limited_filter.cpp` など) が git に入らない。既に入っているテストは追跡されたまま。意図していないなら消す。
- **735 にエンコーダがまだ付いていない (2026-11-27)。** 駆動はフィードフォワードだけ ($d = k_{ff}s_r$) で、電流制御ではなく電圧 (duty) を決めているだけ。負荷や電池の電圧で速さが変わる。`tr_drive_735` はカウントが動かなくても `drive/speed` = 0 を出し続けるので、**`kp`・`ki`・`kd` を 0 以外にすると、PID が「進んでいない」と思って duty を上限まで上げる**。エンコーダが付くまでゲインは 0 のまま。付くまでは `kff` を巻尺と時計で合わせる ([8.2](#82-駆動の同定-k_d-t_d-を測る) を距離 ÷ 時間で)。車輪からのオドメトリも作れない。
- **Ctrl+Z はプログラムを止めない** (一時停止するだけで、停止指令も出ない)。止めるのは Ctrl+C。残ったら `jobs` / `kill %1`、一時停止中なら `kill -CONT <PID>; kill <PID>`。
- **S 字を入れたので、R1 を離してから止まるまで約 0.5 s かかる** (0.5 m/s から)。すぐ止めたいときは非常停止。

---

## 10. ファイルの対応表

| 中身 | ファイル |
|---|---|
| S 字 (ベクトル版) | `include/tr_dokusute/jerk_limited_filter.hpp`、`src/tr_motion_profile_node.cpp`、`test/test_jerk_limited_filter.cpp` |
| 運動学・角度選び | `include/tr_dokusute/swerve_kinematics.hpp`、`src/swerve_kinematics.cpp`、`src/tr_swerve_kinematics_node.cpp`、`test/test_swerve_kinematics.cpp` |
| 操舵・原点合わせ | `src/tr_steer_dm2325_node.cpp`、`include/tr_dokusute/steer_homing.hpp`、`include/tr_dokusute/damiao_slots.hpp` |
| 駆動 | `src/tr_drive_735_node.cpp`、`src/tr_pid_node.cpp`、`include/tr_dokusute/limited_pid.hpp` |
| DOB | `src/dob_node.cpp` |
| 値 | `config/tr_dokusute.yaml` |
| 起動 | `launch/unit_test.launch.py` |
| BR の参照実装 (MPPI・FF・PID・DOB・S 字、Python) | `tools/swerve_stack/` (`MODEL.md` に式) |
| S 字の指示書と §3.4 の追記 | `docs/scurve_prompt.md` |
| ファーム (操舵の ESP32) | ros2can の `generated_firmware/tr_damiao_205/` |
| 壁の検出 | `nr27_wall_detection/` |
| 自己位置 | `nr27_localization/` |
