# 8. マルチターゲット追跡 — カルマンフィルタとデータ関連付け

> CFAR 検出で得られた「散発的な点群」を、時系列にまたがって同一物体の軌跡として
> つなぎ合わせるのが追跡(トラッキング)です。本章では、等速度カルマンフィルタ・
> マハラノビス距離ゲーティング・Jonker-Volgenant 法による GNN データ関連付け・トラック
> ライフサイクル管理の理論を、コード実装と対応させながら解説します。

---

## 8.1 なぜ追跡が必要か

CFAR 検出は各フレームで独立に動くため、同一フレームの出力には

- 物体の本当の反射に対応する検出
- 雑音の誤発火(クラッタ)
- CFAR サイドローブによる重複検出

が混在しています。また隣接フレーム間では、同じ物体の検出が少しずれた位置に
現れたり、1 フレームだけ消えたりします。

追跡モジュールは「検出の連続性」を管理し、

- 物体ごとに **永続的な ID** を与える
- 位置だけでなく **速度** も推定する
- 一時的に検出が途切れても **状態を外挿**して継続する
- クラッタや重複は **関連付けなし** として弾く

ことを担当します。

下図は、生のシーン(Vehicle trajectory)から **検出(Detection)→ 追跡(Tracking)
→ 物体(Object)** へと情報がまとまっていく流れを示したものです。各段で扱う属性も
併記しています。

![トラッカーアルゴリズムの全体フロー](assets/tracker-algorithm-flow.png)

> 図 8-1: トラッカーアルゴリズムの全体像。
> **Detection**(検出ごとの属性: 距離 Range・ドップラー速度 Doppler velocity・角度
> Angle・反射強度 RCS)を時系列で関連付けて **Tracking**(軌跡・速度ベクトル)とし、
> 最終的に **Object**(X,Y 座標・X,Y 速度・進行角 Heading angle・物体サイズ)としての
> 物体リストにまとめる。後側方の死角検知(blind-spot detection)を想定した例。

本リポジトリでは Detection は `processing`(CFAR・Angle FFT)、Tracking は
`tracking::Tracker`、Object(向きとサイズを持つ矩形)への集約は `shape::ShapeTracker`
が担当します。本章は中核の `tracking::Tracker`(点追跡)を解説します。

---

## 8.2 等速度カルマンフィルタ

### 8.2.1 状態ベクトルと運動モデル

トラック 1 本の状態を 4 次元ベクトル

$$
\mathbf{x} = \begin{bmatrix} x  \cr  y  \cr  v_x  \cr  v_y \end{bmatrix}
$$

で表します。$`x, y`$ は 2 次元デカルト座標 [m]、$`v_x, v_y`$ は速度 [m/s] です。

等速度(Constant Velocity, CV)モデルでは、物体は時間 $`\Delta t`$ の間に

$$
x_{k+1} = x_k + v_x \cdot \Delta t, \quad y_{k+1} = y_k + v_y \cdot \Delta t, \quad v_{x,k+1} = v_{x,k}, \quad v_{y,k+1} = v_{y,k}
$$

と移動すると仮定します。行列形式にすると

$$
\mathbf{x}_{k+1} = F(\Delta t)\thinspace \mathbf{x}_k + \mathbf{w}_k
$$

ただし **状態遷移行列** $`F`$ は

$$
F(\Delta t) = \begin{bmatrix} 1 & 0 & \Delta t & 0  \cr 0 & 1 & 0 & \Delta t  \cr 0 & 0 & 1 & 0  \cr 0 & 0 & 0 & 1 \end{bmatrix}
$$

プロセスノイズ $`\mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, Q)`$ は
実際の運動と等速度仮定のずれ(加速・減速・旋回)をモデル化します。

> **実機との対応**: 本リポジトリは直進シーン向けに **CV(等速度・4 次元)** へ
> 簡略化しています。「一定加速度(Constant Acceleration, CA)」モデルでは加速度を
> 状態に持つ必要があり、状態は $`[x, y, v_x, v_y, a_x, a_y]`$ の **6 次元** になります
> (4 次元は CV であって CA ではない点に注意)。車載の実トラッカー(例: TI GTrack の
> 2D トラッカー)は CA / 6 状態が一般的です。

### 8.2.2 プロセスノイズ行列 Q

「各軸に独立な白色加速度ノイズ」モデルを採用します。
加速度の連続時間標準偏差を $`\sigma_a`$ [m/s²] とすると、
離散時間のプロセスノイズ行列は

$$
Q(\Delta t) = \sigma_a^2 {\def\arraystretch{1.5}\begin{bmatrix} \dfrac{\Delta t^4}{4} & 0 & \dfrac{\Delta t^3}{2} & 0  \cr 0 & \dfrac{\Delta t^4}{4} & 0 & \dfrac{\Delta t^3}{2}  \cr \dfrac{\Delta t^3}{2} & 0 & \Delta t^2 & 0  \cr 0 & \dfrac{\Delta t^3}{2} & 0 & \Delta t^2 \end{bmatrix}}
$$

> **導出の概略**: 加速度 $`a(t) \sim \mathcal{N}(0, \sigma_a^2)`$ が $`[0, \Delta t]`$ に
> 作用するとき、位置誤差は $`\int_0^{\Delta t}(\Delta t - \tau)\thinspace a(\tau)\thinspace d\tau`$、
> 速度誤差は $`\int_0^{\Delta t} a(\tau)\thinspace d\tau`$ であり、両者の分散・共分散を
> 計算すると上記の構造が得られます。

$`\sigma_a`$ を大きくするほど Q が大きくなり、フィルタは **観測を強く信頼**(速く反応)
します。小さいほど **予測を強く信頼**(滑らかになる)。

実装 (`kalman.cpp:47`):

```cpp
Q(0,0) = dt4/4;  Q(1,1) = dt4/4;
Q(2,2) = dt2;    Q(3,3) = dt2;
Q(0,2) = Q(2,0) = dt3/2;
Q(1,3) = Q(3,1) = dt3/2;
return sa2 * Q;
```

### 8.2.3 観測モデル

本リポジトリのトラッカーは、検出・クラスタリング前段が出力した
**デカルト点群 $`(x, y)`$** を観測として受け取ります:

$$
\mathbf{z}_k = H\thinspace \mathbf{x}_k + \mathbf{v}_k, \quad \mathbf{v}_k \sim \mathcal{N}(\mathbf{0}, R)
$$

**観測行列** $`H`$ は状態から位置だけを取り出す $`2\times4`$ 行列:

$$
H = \begin{bmatrix} 1 & 0 & 0 & 0  \cr 0 & 1 & 0 & 0 \end{bmatrix}
$$

**観測ノイズ共分散** $`R`$ は位置測定精度 $`\sigma_r`$ [m] をパラメータとして

$$
R = \sigma_r^2 \thinspace  I_2
$$

ここで観測 $`\mathbf{z} = (x, y)`$ と状態 $`\mathbf{x}`$ の関係が **線形**($`H`$ が定数行列)
なので、本リポジトリは **線形カルマンフィルタ**(`KalmanCV`)で更新できます。

> **実機との対応**: レーダーが物理的に観測するのは **極座標** $`(R, \theta, \dot r)`$
> = 距離・方位角・視線速度であり、これをデカルト状態に結びつける観測関数 $`h(\cdot)`$ は
> **非線形** です。そのため実機では $`h`$ を動作点まわりで線形化(ヤコビアン $`H`$)して
> 更新する **拡張カルマンフィルタ(EKF)** が用いられます。本リポジトリは、前段で
> 検出を **デカルト点群に変換済み** とみなすことで観測写像を線形化し、EKF ではなく
> 線形 KF で済ませている、という簡略化です(観測が最初からデカルトなら EKF は不要)。

### 8.2.4 実機との対応(参考)— DPU パイプラインと EKF グループトラッカー

実機(車載 BSD/LCA/RCTA など)では、トラッカーは下図の **DPU パイプライン** の
一段として位置づけられます。

![Radar front-end → Detection DPU → Tracker DPU → Warning algorithm の DPU パイプライン](assets/tracker-pipeline-position.png)

> 図 8-2: 実機の処理パイプライン。**Detection DPU**(Range/Doppler/Angle FFT →
> CFAR → クラスタリング)が出力する点群を **Tracker DPU** が時系列で関連付け、
> **Warning algorithm**(BSD/LCA/RCTA)が警報を判断する。

本リポジトリの線形 CV カルマンフィルタに対し、量産の **グループトラッカー(例: TI
GTrack)** は次の点が異なります(§8.2.1・§8.2.3 の注記も参照):

- **入力は極座標** $`\mathbf{z} = [R,\ \theta,\ \dot r]`$(距離・方位角・視線速度)+ SNR/RCS、
  **出力はデカルト**(X,Y 座標・速度ベクトル・進行角・物体サイズ・永続 ID)
- **運動モデルは CA(等加速度・6 状態)** $`\mathbf{x}=[x,y,v_x,v_y,a_x,a_y]`$
- 観測が非線形なので **EKF**:予測(CA で外挿)→ 更新(イノベーション =
  観測残差、観測関数 $`h(\cdot)`$ を動作点でヤコビアン線形化)のサイクルを回す
- **グループトラッカー**:1 物体からの複数反射点を 1 グループ(クラスタ)として扱い、
  2D 運動を時間方向に追跡。グループの広がり(dispersion)も推定する
- 予測精度のため **自車速度・ヨーレート** を車両入力信号として用いる

> 本リポジトリは、これらを **線形 KF + CV(4 状態)+ デカルト観測** に簡略化した
> 教育用実装です。EKF・CA・極座標観測・グループ分散は実装していません(前段で
> デカルト点群へ変換済みとみなすため線形 KF で足ります)。

---

## 8.3 カルマンフィルタのサイクル

各フレームで 2 段階のサイクルを繰り返します。

```
  フレーム k-1                フレーム k
  ┌──────────────┐            ┌──────────────┐
  │  x̂_{k-1|k-1} │   予測     │  x̂_{k|k-1}   │
  │  P_{k-1|k-1} │ ──────────►│  P_{k|k-1}   │
  └──────────────┘            └──────┬───────┘
                                     │  観測 z_k
                                     ▼
                              ┌──────────────┐
                              │  x̂_{k|k}    │
                              │  P_{k|k}     │
                              └──────────────┘
```

### 8.3.1 予測ステップ (Predict)

$$
\hat{\mathbf{x}}_{k|k-1} = F(\Delta t)\thinspace \hat{\mathbf{x}}_{k-1|k-1}
$$

$$
P_{k|k-1} = F(\Delta t)\thinspace P_{k-1|k-1}\thinspace F(\Delta t)^\top + Q(\Delta t)
$$

実装 (`kalman.cpp:89`):

```cpp
t.x = F * t.x;
t.P = F * t.P * F.transpose() + Q;
```

### 8.3.2 更新ステップ (Update)

新たな観測 $`\mathbf{z}_k`$ が得られたとき、以下の順で更新します。

**イノベーション(残差)**:

$$
\mathbf{y} = \mathbf{z}_k - H\thinspace \hat{\mathbf{x}}_{k|k-1}
$$

**イノベーション共分散**:

$$
S = H\thinspace P_{k|k-1}\thinspace H^\top + R
$$

**カルマンゲイン**:

$$
K = P_{k|k-1}\thinspace H^\top\thinspace S^{-1}
$$

**状態更新**:

$$
\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + K\thinspace \mathbf{y}
$$

**共分散更新**:

$$
P_{k|k} = (I - K H)\thinspace P_{k|k-1}
$$

カルマンゲイン $`K`$ は「予測の不確かさ $`P_{k|k-1}`$ が大きいほど / 観測ノイズ
$`R`$ が小さいほど観測を信頼する」という重み付けになっています。

実装 (`kalman.cpp:110`):

```cpp
const Eigen::Vector2d y = z - H * t.x;
const Eigen::Matrix2d S = H * t.P * H.transpose() + R;
const Eigen::Matrix<double, 4, 2> K = t.P * H.transpose() * S.inverse();
t.x = t.x + K * y;
t.P = (I - K * H) * t.P;
```

### 8.3.3 初期化

最初の観測 $`\mathbf{z}_0 = (x_0, y_0)`$ からトラックを生成するとき:

$$
\hat{\mathbf{x}}_0 = \begin{bmatrix} x_0  \cr  y_0  \cr  0  \cr  0 \end{bmatrix}, \quad P_0 = \begin{bmatrix} \sigma_r^2 & 0 & 0 & 0  \cr 0 & \sigma_r^2 & 0 & 0  \cr 0 & 0 & \sigma_{v,\text{init}}^2 & 0  \cr 0 & 0 & 0 & \sigma_{v,\text{init}}^2 \end{bmatrix}
$$

位置の初期不確かさは観測精度 $`\sigma_r`$ そのもの、速度の初期不確かさは
大きな値($`\sigma_{v,\text{init}} = 10`$ m/s)に設定します。
1 回の観測だけでは速度がわからないためです。

---

## 8.4 データ関連付け (Data Association)

1 フレームに複数の検出と複数のトラックがある場合、「どの検出がどのトラック
に対応するか」を決める問題が **データ関連付け** です。

### 8.4.1 マハラノビス距離とゲーティング

ユークリッド距離ではなく **マハラノビス距離** を用いることで、
トラックの位置不確かさ楕円を考慮した関連付けができます。

予測済みトラックと候補検出 $`\mathbf{z}`$ の間のマハラノビス距離の2乗は

$$
d^2(\mathbf{z}) = \mathbf{y}^\top S^{-1} \mathbf{y}, \quad \mathbf{y} = \mathbf{z} - H\thinspace \hat{\mathbf{x}}_{k|k-1}
$$

ここで $`S = H P_{k|k-1} H^\top + R`$ はイノベーション共分散です。

**ゲーティング**: $`d^2 > \chi^2_\text{gate}`$ となる検出はそのトラックに
関連付けられません。本実装の既定値は

$$
\chi^2_\text{gate} = 9.21
$$

これは自由度 2 のカイ二乗分布の 99 パーセンタイルです。つまり「真の関連付けが
ゲートを通過する確率は 99%」という意味を持ちます。

```
           予測位置
              ○     ← トラックの予測位置
           ┌──┴───┐
         ┌─┤  楕円  ├─┐
         │ │  ゲート│ │
         │ └────────┘ │
     ×   │      ●    │     ×
  (弾く) │  (関連付け)│  (弾く)
         └────────────┘
```

### 8.4.2 Jonker-Volgenant 法による大域最近傍 (GNN) 割り当て

ゲートを通過した検出とトラックの組み合わせを **コスト行列** として表現します。
行をトラック、列を検出として要素はマハラノビス距離の 2 乗 $`d^2`$、
ゲート外の組み合わせは $`+\infty`$ とします:

$$
C_{ij} = \begin{cases} d^2(\mathbf{z}_j;\thinspace \text{track}_i) & \text{if } d^2 \le \chi^2_\text{gate}  \cr +\infty & \text{otherwise} \end{cases}
$$

**Jonker-Volgenant (JV) 法** はこのコスト行列に対して、**総コストを最小化する
1 対 1 の割り当て** を多項式時間で求めます。これが GNN (Global Nearest Neighbour)
データ関連付けです。

> **アルゴリズムの呼称について**: 線形割当問題 (LAP) を **最適に**解く手法には、
> **ハンガリアン法(Kuhn-Munkres)** と **Jonker-Volgenant 法(JV、最短路/オークション系)**
> があり、**両者は別アルゴリズム**です(JV の方が一般に高速)。本リポジトリの割当
> ソルバ(`hungarian_assign` / `hungarian.cpp`)は **JV スタイルの拡張路法** で実装
> されています([reference/tracking.md](../reference/tracking.md) §4.3 参照)。関数名は
> 歴史的経緯で `hungarian` を冠していますが、実体は JV です。

$$
\text{find } \pi^{\ast} = \arg\min_{\pi} \sum_i C_{i,\pi(i)} \quad \text{s.t. } \pi \text{ は 1 対 1}
$$

局所最近傍(各トラックが独立に最も近い検出を取る)と異なり、GNN は
「近い検出が複数のトラックに使われない」ことを保証します。

実装 (`tracker.cpp:97`):

```cpp
auto assignment = hungarian_assign(cost, n_tracks, n_meas);
```

$`+\infty`$ はコスト行列の「禁止辺」として扱われ、割当ソルバの実装内では
数値的安定のために有限大値(big-M)に置き換えて計算されます
(`hungarian.hpp` コメント参照)。

---

## 8.5 トラックのライフサイクル

トラックは以下の 4 状態を遷移します。

```
              新規検出
                │
                ▼
          ┌─────────────┐
          │  Tentative  │  M-of-N 規則を待つ仮トラック
          └──────┬──────┘
      M hits 達成│             N フレーム内に未達成
                 ├──────────────────────────────► Deleted
                 ▼
          ┌─────────────┐
          │  Confirmed  │  確定済み、積極的に関連付け
          └──────┬──────┘
       miss 発生 │             miss == 0 に戻る
                 ▼           ◄───────────────────┐
          ┌─────────────┐                        │
          │   Coasted   │  外挿のみで生存 ────────┘
          └──────┬──────┘
  miss ≥ max_misses│
                   ▼
              Deleted
```

### 8.5.1 M-of-N 確定規則

仮トラック (Tentative) は **ヒット数が $`M`$ に達した時点で** 確定 (Confirmed) へ
昇格します。$`M`$ に届かないまま観測ウィンドウ $`N`$ フレームを使い切ると削除されます。
これが **M-of-N 規則** です。実装は「$`\text{hits} \ge M`$」を先に判定するため、
$`\text{frames\textunderscore alive} \ge N`$ になっていても $`\text{hits} \ge M`$ なら確定します
(`tracker.cpp` の Tentative 判定)。

$$
\text{Tentative} \to \text{Confirmed} \quad \text{if} \quad \text{hits} \ge M
$$

$$
\text{Tentative} \to \text{Deleted} \quad \text{if} \quad \text{frames\textunderscore alive} \ge N \land \text{hits} < M
$$

既定値: $`M = 3`$, $`N = 5`$。雑音の誤発火が 5 フレーム中 3 回以上関連付けられることは
稀なため、クラッタに由来する仮トラックのほとんどは削除されます。

### 8.5.2 外挿 (Coasting)

確定トラックが 1 フレーム以上関連付けに失敗すると **Coasted** 状態に移行します。
Coasted 状態でも予測は毎フレーム継続されるため、物体が一時的に遮蔽されたり
検出が欠落しても、運動モデルに基づいて位置を外挿し続けます。

$$
\text{Coasted} \to \text{Deleted} \quad \text{if} \quad \text{misses} \ge \text{max\textunderscore misses}
$$

既定値: $`\text{max\textunderscore misses} = 5`$。つまり連続 5 フレームの検出欠落で削除。

再び関連付けが成立すれば Confirmed に戻ります。

### 8.5.3 スポーン抑制

JV 割り当て後、未割り当ての検出からは新規仮トラックが生成されます。
ただし、**既存の非削除トラックの半径 $`r_\text{spawn}`$ 以内にある検出はスキップ**
します。

$$
\Vert \mathbf{z} - \hat{\mathbf{x}}_{k|k-1}^{(i)}[0:2]\Vert _2 < r_\text{spawn} \Rightarrow \text{新規トラック生成をスキップ}
$$

既定値: $`r_\text{spawn} = 1.5`$ m。これにより、CFAR サイドローブが強反射源の
周辺に複数の誤検出を生じさせても、重複トラックが次々と生成されることを防ぎます。

---

## 8.6 1 フレームの処理フロー

`Tracker::step()` が呼ばれると、以下の 4 ステップが順に実行されます。

```
入力: 検出点群 z_1 … z_M
         │
         ▼
 ① predict(now)
    ────────────────────────────────────────────────────────────────
    全トラックに対して x̂ = F x̂, P = F P Fᵀ + Q を適用
    Δt = now − last_time
         │
         ▼
 ② associate_and_update(measurements, now)
    ────────────────────────────────────────────────────────────────
    コスト行列 C を構築(マハラノビス^2, ゲート外は+∞)
    hungarian_assign で最適割り当て π* を計算
    割り当て成立  → カルマン update, hits++, misses=0
    割り当てなし  → misses++
    戻り値: 未割り当ての検出インデックスリスト
         │
         ▼
 ③ spawn_new_tracks(unassigned, now)
    ────────────────────────────────────────────────────────────────
    未割り当て検出ごとに:
      既存トラックから r_spawn 以上離れていれば新規 Tentative を生成
         │
         ▼
 ④ prune()
    ────────────────────────────────────────────────────────────────
    Tentative: M 達成 → Confirmed / N 超過未達 → Deleted
    Confirmed: misses > 0 → Coasted
    Coasted:   misses=0 → Confirmed / misses≥max → Deleted
    Deleted トラックをベクタから除去

         │
         ▼
出力: confirmed_tracks() — Confirmed / Coasted のトラック群
       [id, x, y, vx, vy, P, state]
```

---

## 8.7 パラメータ一覧

| パラメータ | シンボル | 既定値 | 意味 |
|------------|----------|--------|------|
| `measurement_noise_std` | $`\sigma_r`$ | 0.5 m | 観測ノイズ標準偏差 |
| `process_noise_std` | $`\sigma_a`$ | 1.0 m/s² | プロセスノイズ(加速度 σ) |
| `gate_chi2` | $`\chi^2_\text{gate}`$ | 9.21 | マハラノビス^2 ゲートしきい値 |
| `spawn_min_distance_m` | $`r_\text{spawn}`$ | 1.5 m | スポーン抑制半径 |
| `min_hits_to_confirm` | $`M`$ | 3 | M-of-N 規則の M |
| `n_window_for_confirm` | $`N`$ | 5 | M-of-N 規則の N(ウィンドウ幅) |
| `max_misses_before_delete` | — | 5 | 削除までの連続ミス回数 |

---

## 8.8 コードとの対応

| 概念 | C++ シンボル | ソースファイル |
|------|-------------|---------------|
| 状態ベクトル / 共分散 | `Track::x`, `Track::P` | `include/radarcore/tracking/track.hpp` |
| 状態遷移行列 $`F`$ | `KalmanCV::transition` | `src/tracking/kalman.cpp:40` |
| プロセスノイズ $`Q`$ | `KalmanCV::process_noise` | `src/tracking/kalman.cpp:47` |
| 予測ステップ | `KalmanCV::predict` | `src/tracking/kalman.cpp:89` |
| 更新ステップ | `KalmanCV::update` | `src/tracking/kalman.cpp:110` |
| マハラノビス距離 | `KalmanCV::mahalanobis_sq` | `src/tracking/kalman.cpp:103` |
| 最適割り当て(Jonker-Volgenant) | `hungarian_assign` | `src/tracking/hungarian.cpp` |
| トラックライフサイクル | `Tracker::prune` | `src/tracking/tracker.cpp:191` |
| 1 フレーム処理 | `Tracker::step` | `src/tracking/tracker.cpp:35` |

---

## 8.9 実機グループトラッカー(TI GTrack / BSD リファレンス設計)の詳細

§8.2.4 で「実機のトラッカーは EKF・等加速度(CA)・極座標観測のグループトラッカー
である」と触れました。ここでは、車載ミリ波レーダーの後側方死角検知(BSD)向け
リファレンス設計 **TI TIDEP-01034** の資料をもとに、実機トラッカーの全体像を 6 枚の
図で詳説します。各項では、本リポジトリの簡略実装(線形 KF + CV + デカルト観測)が
**どこまで対応し、何を省いているか**も併記します。

> 出典: すべての図は「Reference design for entry-level blind-spot detection using
> millimeter-wave radar (TI TIDEP-01034)」に基づく概念図で、量産実機の実アルゴリズム
> そのものではありません。本リポジトリのシミュレータは §8.1〜8.8 の簡略構成です。

### 8.9.1 トラッカーの役割とパイプライン上の位置

![トラッカーの役割と処理パイプライン上の位置(入力=点群、出力=物体リスト)](assets/tracker-role-pipeline.png)

> 図 8-3: トラッカーの役割とパイプライン上の位置。**Radar front-end**(生 IQ)→
> **Detection DPU**(Range/Doppler/Angle FFT → CFAR → クラスタリング)→
> **Tracker DPU**(フレーム間の関連付け・追跡)→ **Warning algorithm**(BSD/LCA/RCTA)。

検出(Detection)は毎サイクル「点」しか出力せず、**物体ごとの連続性や同一性を持ち
ません**。トラッカーはその検出点をフレーム間でつなぎ、各物体に**永続 ID** と
**位置・速度**の状態量を与えます。

- **トラッカーへの入力(検出出力 / 点群)**: 距離 $`R`$・ドップラー速度(視線速度)・
  方位角 $`\theta`$・SNR / RCS(反射強度)
- **トラッカーの出力(トラック / 物体リスト)**: $`X, Y`$ デカルト座標・$`X, Y`$ 速度ベクトル・
  進行角(Heading)・物体サイズ・**永続トラック ID**
- BSD デモでは AoA2D DPU と Group Tracker DPU の間に**動的クラッタ除去 DPU**が入り、
  静止物(路面反射など)を除いた「major points」だけをトラッカーに渡します(→ §8.9.6)。
  Group Tracker は 1 物体からの複数反射点を **1 グループ(クラスタ)** として扱い、
  **等加速度(CA)モデル**で 2D 運動を時間追跡します。

> **本リポジトリとの対応**: 入力の点群化(CFAR + Angle FFT)は `processing`、点追跡は
> `tracking::Tracker`、向き・サイズを持つ矩形への集約は `shape::ShapeTracker` が担当。
> 図 8-3 は §8.2.4 の 図 8-2(DPU パイプライン)を、入出力属性まで含めて詳しくした版です。

### 8.9.2 拡張カルマンフィルタ(EKF)による予測と更新

![EKF の予測(事前推定)と更新(イノベーション→補正)のサイクル](assets/tracker-ekf-predict-update.png)

> 図 8-4: Group Tracker の状態推定の中核である EKF。毎フレーム「**(1) 予測**」→
> 「**(2) 更新**」のサイクルを回す。

- **(1) 予測(Prediction)**: 事前状態推定(**CA モデル**で次フレームの位置・速度を外挿)
  + 事前共分散推定(プロセスノイズを加味して推定の不確かさ=誤差共分散を更新)。
  **トラックごとに実行**。
- **(2) 更新(Updating)**: イノベーション(観測残差)とカルマンゲインの計算 → 予測と
  実観測の差を信頼度で重み付けして状態・共分散を補正(観測を取り込んだ**事後推定**へ
  収束)。**マルチポイント対応**としてグループの広がり(dispersion)も推定。
- 状態ベクトル $`\mathbf{x} = [x, y, v_x, v_y, a_x, a_y]`$(2D の位置・速度・加速度=CA)、
  観測 $`\mathbf{z} = [R,\ \theta,\ \dot r]`$(距離・方位角・視線速度=**極座標**)。観測モデルが
  **非線形**なので、EKF が動作点まわりで **1 次近似(ヤコビアン線形化)** して更新する。
- 予測精度のため **自車速度・ヨーレート** が重要な入力(ボデー系 ECU では車両情報の
  分解能が粗いため、KF がその不足精度を補正する)。

> **本リポジトリとの対応**: §8.3 の予測・更新サイクルそのもの。ただし本リポジトリは
> **CV(4 状態)+ デカルト観測**のため、EKF ではなく**線形カルマンフィルタ**
> (`KalmanCV`)で済みます。CA(6 状態)・極座標観測・グループ分散(dispersion)は
> 未実装です(§8.2.1・§8.2.3 の注記参照)。

### 8.9.3 データ関連付けと新規トラックの割り当て

![Gating → Scoring → Assignment(GNN/Jonker-Volgenant)とアロケーション](assets/tracker-data-association.png)

> 図 8-5: データ関連付けの 3 段(**Gating → Scoring → Assignment**)と、残り点からの
> 新規トラック割り当て(Allocation)。マルチターゲット追跡の心臓部。

各フレームの検出点を「**既存トラックの更新**」「**新規トラック生成**」「**クラッタとして
棄却**」に振り分けます。

- **Gating(ゲーティング)**: 予測トラック位置の周りに探索範囲「ゲート」を設定。
  **マハラノビス距離(カイ二乗)** がしきい値以下の検出のみ関連付け候補とし、ゲート外は
  そのトラックの更新に使わない。→ §8.4.1
- **Scoring(スコアリング)**: ゲート内の各「検出 × トラック」ペアに尤度ベースのコスト
  (=予測からのずれ)を付与。ずれが小さいほど低コスト=もっともらしい対応。これを
  **コスト行列**にまとめて次段へ渡す。→ §8.4.2
- **Assignment(割り当て)**: コスト行列を **GNN(大域最近傍)** で 1 対 1 最適割り当て。
  **Jonker-Volgenant 法**(線形割当ソルバ)が総コストを最小化。禁止辺は有限大値
  (big-M)で表して数値的に安定化。→ §8.4.2
- **Allocation(新規トラックの割り当て)**: どのトラックにも関連付かなかった残り点を
  クラスタリングし、人/車両として認識できるかを「allocation tests」で判定。認識されれば
  仮トラックを生成。
- **スポーン抑制**: 強物体の CFAR サイドローブが複数セルに現れると重複トラックが増殖する。
  既存トラックに十分近い検出点からの新規生成を抑制し、「**1 物体 = 1 トラック**」を保つ。→ §8.5.3

> **本リポジトリとの対応**: マハラノビスゲート `KalmanCV::mahalanobis_sq`、GNN 割り当て
> `hungarian_assign`(実体は JV 系、§8.4.2 参照)、スポーン抑制 `spawn_min_distance_m`
> が対応。ただし Allocation の**人/車両判定は持たず**、未割り当て点は距離条件のみで
> 新規 Tentative 化します。

### 8.9.4 トラックのライフサイクル(状態遷移と保守)

![FREE → DETECT/Tentative → ACTIVE/Confirmed の状態遷移と M-of-N・Coast・削除](assets/tracker-lifecycle-states.png)

> 図 8-6: トラックの状態遷移。**FREE → DETECT/Tentative → ACTIVE/Confirmed** の 3 状態を
> 遷移し、誤検出による増殖を防ぎつつ一時的な非検出をまたいで追跡を維持する。

- **FREE**: 未使用スロット(検出点なし)。**DETECT / Tentative**: 検証中の仮トラック
  (M-of-N 確定待ち)。**ACTIVE / Confirmed**: 確定トラック(警報判断に使用)。
- 遷移: 検出割り当て → 生成、**M 回以上ヒット → 確定**、ミスが一定数を超過 → 削除(FREE へ)。
- **M-of-N 確定**: 直近 $`N`$ フレームで $`M`$ 回以上ヒットした仮トラックのみ確定。単発の
  誤検出が確定トラックへ昇格するのを防ぐ。→ §8.5.1
- **Miss budget / Coast**: 確定トラックが更新を外すと **Coast(外挿)** 状態へ移り、最大
  回数まで予測のみで追跡を継続(物体を失わない)。→ §8.5.2
- **Deletion(pruning)**: Coast が許容回数を超えたトラックは削除。確定に至らない仮
  トラックもタイムアウトで破棄。
- **CLI パラメータ: `appStateParams`**(確定に必要なヒット数 $`M`$、観測窓 $`N`$、削除までの
  許容ミス数など)。ゲートが狭すぎると履歴が切れるため、プロセスノイズ・ゲートカイ
  二乗と併せて調整する。

> **本リポジトリとの対応**: §8.5 の Tentative / Confirmed / Coasted / Deleted と一致
> (実装は `Tracker::prune`)。実機の **FREE** は固定スロットプール方式ですが、本
> リポジトリはトラックを動的に生成/破棄します。既定 $`M=3,\ N=5,\ \text{max\textunderscore misses}=5`$(§8.7)。

### 8.9.5 GTrack のパラメータセット

![GTrack の 5 つのパラメータセット(Scenery/Gating/Alloc/State/gtrack)](assets/tracker-gtrack-params.png)

> 図 8-7: Group Tracker(GTrack)の挙動を規定する **5 つのパラメータセット**。テスト
> シナリオとシーン要件に合わせて調整する。

1. **`appSceneryParams`**(シーナリ): トラッカーが動作する物理空間の寸法と、レーダーの
   向き・位置を定義。バウンディングボックス外の測定点は不使用。
2. **`appGatingParams`**(ゲーティング): 追跡対象の最大体積・最大速度=既存トラックと
   測定点を関連付ける範囲を規定。
3. **`appAllocParams`**(アロケーション): 未関連付けの残り点をクラスタリングし、新規の
   人/車両として認識するか判定(新規トラック検出)。
4. **`appStateParams`**(ステート): 追跡インスタンスの状態遷移(FREE / DETECT / ACTIVE)を制御。
5. **`gtrack`(最大加速度など)**: 最大の横/縦/上下加速度、扱う点数・トラック数の上限を指定。

> **チューニング指針**: ゲートを広げると追跡の継続性は上がるが誤関連付けが増え、狭める
> と履歴が切れやすい。BSD デモの CLI 既定値(ゲートカイ二乗・プロセスノイズ標準偏差・
> 削除までの許容ミスなど)は本シミュレータのテストシナリオに対して経験的に調整している。

> **本リポジトリとの対応**: §8.7 のパラメータ表が相当。本リポジトリは
> `appGatingParams`→`gate_chi2`、`appStateParams`→$`M`$/$`N`$/`max_misses`、
> `gtrack`→`process_noise_std`、スポーン→`spawn_min_distance_m` に集約した最小構成で、
> `appSceneryParams`(空間境界)や `appAllocParams`(人/車判定)に相当する機能は持ちません。

### 8.9.6 動的クラッタ除去(トラッカー前段の静止物フィルタ)

![静止物は速度プロファイル Vr(θ)=Vs·cos(θ+α) 上に並ぶ / AoA2D→クラッタ除去→Group Tracker](assets/tracker-dynamic-clutter-removal.png)

> 図 8-8: 動的クラッタ除去。路面・静止物からの反射(動的クラッタ)をトラッカー**前段**で
> 取り除き、追跡対象の移動物(major points)だけをトラッカーに渡す。

- **原理(静止物は速度プロファイル上に並ぶ)**: 自車が速度 $`V_s`$ で走るとき、静止物の
  視線速度は方位角 $`\theta`$ に対して正弦状に分布する:

$$
V_r(\theta) = V_s \cdot \cos(\theta + \alpha) \qquad (V_s:\ \text{センサ速度},\ \ \alpha:\ \text{センサ取付角})
$$

  視線速度 × 方位角の平面では、**静止点はすべてこの 1 本の正弦曲線(速度プロファイル)上
  に並びます**。$`V_s, \alpha`$ が既知なら、この曲線上の点を静止物として容易に除去できます。
- **処理フロー(BSD データパス)**: **AoA2D DPU**(検出点をデカルト点群へ変換)→
  **動的クラッタ除去 DPU**($`V_s, \alpha`$ を推定し、速度プロファイル上の静止点を除去)→
  **Group Tracker DPU**(残りの major points のみで追跡)。
- **除去の効果**: 路面・ガードレール等の静止反射を排除し、移動物だけをトラッカーへ渡す
  ことで、**誤検知(フォルスポジティブ)を直接削減**。除去した点は GUI に残す選択も可能。
- **前提と信頼性向上**: BSD デモは自車後方の近距離路面反射から速度プロファイルを推定
  (「近距離の路面反射はほぼ常に存在する」という仮定)。さらに信頼性を上げるには、
  車両のオドメトリや地面付近の他センサから、より確かな $`V_s, \alpha`$ を得る。

> **本リポジトリとの対応**: この $`V_r(\theta)=V_s\cos(\theta+\alpha)`$ と速度プロファイルの
> 考え方は、第 5 章 [§5.4.3「動的クラッタ除去」](05-fft-in-radar.md) と同一です。本
> リポジトリは専用の動的クラッタ除去 DPU を**持たず**、静止クラッタは後段のクラスタ
> リング/トラッカーで吸収する構成です([reference/architecture.md](../reference/architecture.md)
> の比較表参照)。

---

## 8.10 まとめ

- **カルマンフィルタ(CV モデル)** が各トラックの位置・速度を逐次推定する。
  予測ステップで $`Q(\Delta t)`$ によるノイズを加算し、更新ステップで
  カルマンゲイン $`K`$ によって観測と予測を最適混合する
- **マハラノビスゲーティング** が不確かさ楕円を考慮して明らかに無関係な
  検出を事前に除外する
- **Jonker-Volgenant (JV) 法による GNN** がゲートを通過した全組み合わせに対して
  総コスト最小の 1 対 1 割り当てを求める(JV とハンガリアン法は別アルゴリズム)
- **M-of-N 規則** でクラッタ由来の仮トラックを抑制し、
  **外挿(Coasting)** で一時的な検出欠落を吸収する
- **スポーン抑制** で CFAR サイドローブによる重複トラックを防ぐ

---

[← 前: 07. パイプライン全体図](07-pipeline-overview.md) ・ [↑ 目次](../README.md)
