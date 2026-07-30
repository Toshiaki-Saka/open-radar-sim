# リファレンス: `tracking` モジュール

> マルチターゲット追跡の全構成要素を詳述します。
> [`intro/08-tracking.md`](../intro/08-tracking.md) で理論を把握してから
> 本ドキュメントを参照すると、設計判断の意図がつかみやすくなります。

---

## 目次

1. [モジュール構成](#1-モジュール構成)
2. [Track — トラック状態とライフサイクル属性](#2-track--トラック状態とライフサイクル属性)
3. [KalmanCV — 等速度カルマンフィルタ](#3-kalman-cv--等速度カルマンフィルタ)
4. [hungarian_assign — 最適割り当てソルバ](#4-hungarian_assign--最適割り当てソルバ)
5. [TrackerConfig — チューニングパラメータ](#5-trackerconfig--チューニングパラメータ)
6. [Tracker — 統括トラッカー](#6-tracker--統括トラッカー)
7. [ShapeTracker との関係](#7-shapetracker-との関係)
8. [数値的な注意点](#8-数値的な注意点)
9. [テストカバレッジ](#9-テストカバレッジ)
10. [パラメータ調整指針](#10-パラメータ調整指針)

---

## 1. モジュール構成

```
include/radarcore/tracking/
  track.hpp          ← TrackState / Track 構造体
  kalman.hpp         ← KalmanCV クラス (予測・更新・マハラノビス)
  hungarian.hpp      ← hungarian_assign 関数
  tracker.hpp        ← TrackerConfig / Tracker クラス

src/tracking/
  kalman.cpp
  hungarian.cpp
  tracker.cpp
```

依存関係:

```
Tracker
  ├── KalmanCV   (predict / update / mahalanobis_sq)
  ├── hungarian_assign
  └── Track      (状態量・ライフサイクル属性を直接読み書き)
```

---

## 2. Track — トラック状態とライフサイクル属性

ヘッダ: `include/radarcore/tracking/track.hpp`

### 2.1 TrackState 列挙型

```cpp
enum class TrackState {
    Tentative,   // 仮: 初期化直後、確定待ち
    Confirmed,   // 確定: 本物の物体として昇格済み
    Coasted,     // 外挿: 確定後に連続ミス発生
    Deleted,     // 削除: prune() で除去待ち
};
```

各状態の意味と内部処理上の扱い:

| 状態 | 意味 | `predict` | `associate_and_update` | `confirmed_tracks()` |
|------|------|-----------|------------------------|----------------------|
| Tentative | 確定前の仮トラック | 実行 | 参加する | 含まない |
| Confirmed | 確定済み | 実行 | 参加する | **含む** |
| Coasted | 更新を逃した確定 | 実行 | 参加する | **含む** |
| Deleted | 削除予約 | スキップ | スキップ(`+∞`扱い) | 含まない |

> **注意**: Tentative も関連付けに参加します。
> ただし未確定なので `confirmed_tracks()` には現れません。

### 2.2 Track 構造体フィールド

```cpp
struct Track {
    std::uint64_t id;                  // トラックの永続 ID (1から単調増加)
    TrackState    state;               // 現在のライフサイクル状態
    double        last_update_time_s;  // 最後にカルマン update() を呼んだ時刻 [s]

    StateVec x;   // 状態ベクトル [x, y, vx, vy] (4次元)
    StateCov P;   // 誤差共分散行列 (4×4)

    int hits;          // 累積関連付け回数 (init_track で 1 に初期化)
    int misses;        // 連続ミス回数 (update() が呼ばれるたびに 0 にリセット)
    int frames_alive;  // スポーンからのフレーム総数
};
```

#### `hits` と `misses` の更新規則

| イベント | `hits` | `misses` |
|----------|--------|----------|
| `init_track` | 1 に初期化 | 0 に初期化 |
| `KalmanCV::update` 成功 | `++hits` | `misses = 0` |
| 関連付けなし(miss) | 変化なし | `++misses` |

`hits` は累積で減らないため、一度確定したトラックが Coasted 後に再関連付け
されても `hits` は増え続けます。M-of-N 確定には `hits >= M` のみを使い、
`hits` の**リセットはしません**。

#### `frames_alive` の更新規則

`predict()` が呼ばれるたびに `++frames_alive` します
(`tracker.cpp:55`)。最初のフレームで `spawn_new_tracks` が
`frames_alive = 1` に設定します。

M-of-N ウィンドウ超過の判定に使います:
`frames_alive >= n_window_for_confirm && hits < min_hits_to_confirm`
のとき Deleted に遷移。

---

## 3. KalmanCV — 等速度カルマンフィルタ

ヘッダ: `include/radarcore/tracking/kalman.hpp`
実装: `src/tracking/kalman.cpp`

### 3.1 モデルの定義

**状態ベクトル**:

$$
\mathbf{x} = \begin{bmatrix} x  \cr  y  \cr  v_x  \cr  v_y \end{bmatrix}
$$

**観測ベクトル**:

$$
\mathbf{z} = \begin{bmatrix} x_\text{obs}  \cr  y_\text{obs} \end{bmatrix}
$$

**状態方程式**:

$$
\mathbf{x}_{k+1} = F(\Delta t)\thinspace \mathbf{x}_k + \mathbf{w}_k, \quad \mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, Q(\Delta t))
$$

**観測方程式**:

$$
\mathbf{z}_k = H\thinspace \mathbf{x}_k + \mathbf{v}_k, \quad \mathbf{v}_k \sim \mathcal{N}(\mathbf{0}, R)
$$

### 3.2 `transition(dt)` — 状態遷移行列 $`F`$

$$
F(\Delta t) = \begin{bmatrix} 1 & 0 & \Delta t & 0  \cr 0 & 1 & 0 & \Delta t  \cr 0 & 0 & 1 & 0  \cr 0 & 0 & 0 & 1 \end{bmatrix}
$$

等速度モデルの積分を行列化したもの。$`x \leftarrow x + v_x \Delta t`$、
$`v_x \leftarrow v_x`$ という関係が $`(1,3)`$ 要素と $`(3,3)`$ 要素に表れています。

実装 (`kalman.cpp:40`):

```cpp
Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
F(0, 2) = dt;
F(1, 3) = dt;
```

### 3.3 `process_noise(dt)` — プロセスノイズ行列 $`Q`$

「等速度モデルで説明できない加速・減速・旋回」を表す。
軸ごとに独立な白色加速度ノイズ $`\sigma_a`$ [m/s²] を仮定すると、

$$
Q(\Delta t) = \sigma_a^2 \begin{bmatrix} \tfrac{\Delta t^4}{4} & 0 & \tfrac{\Delta t^3}{2} & 0  \cr [4pt] 0 & \tfrac{\Delta t^4}{4} & 0 & \tfrac{\Delta t^3}{2}  \cr [4pt] \tfrac{\Delta t^3}{2} & 0 & \Delta t^2 & 0  \cr [4pt] 0 & \tfrac{\Delta t^3}{2} & 0 & \Delta t^2 \end{bmatrix}
$$

**導出**: 連続時間加速度 $`a(\tau) \sim \mathcal{N}(0, \sigma_a^2)`$ が
$`[0, \Delta t]`$ に作用したとき、位置と速度の変化は

$$
\delta x = \int_0^{\Delta t} (\Delta t - \tau)\thinspace a(\tau)\thinspace d\tau, \quad \delta v = \int_0^{\Delta t} a(\tau)\thinspace d\tau
$$

これらの分散・共分散を計算すると:

$$
\mathrm{Var}[\delta x] = \sigma_a^2 \frac{\Delta t^4}{4}, \quad \mathrm{Var}[\delta v] = \sigma_a^2 \Delta t^2, \quad \mathrm{Cov}[\delta x, \delta v] = \sigma_a^2 \frac{\Delta t^3}{2}
$$

$`x`$ 軸と $`y`$ 軸が独立なのでブロック対角構造になります。

実装 (`kalman.cpp:47`):

```cpp
const double sa2 = proc_std_ * proc_std_;
Q(0,0) = Q(1,1) = sa2 * dt4 / 4.0;
Q(2,2) = Q(3,3) = sa2 * dt2;
Q(0,2) = Q(2,0) = Q(1,3) = Q(3,1) = sa2 * dt3 / 2.0;
```

### 3.4 観測行列 $`H`$ と観測ノイズ $`R`$

$$
H = \begin{bmatrix} 1 & 0 & 0 & 0  \cr  0 & 1 & 0 & 0 \end{bmatrix}, \quad R = \sigma_r^2 I_2
$$

$`H`$ は状態から $`(x, y)`$ だけを取り出す射影行列です。
関数として定義はされず、`kalman.cpp` 内の無名名前空間に `H_matrix()` として
キャッシュされます。

### 3.5 `init_track(t, z, t0)` — トラック初期化

最初の観測 $`\mathbf{z} = (x_0, y_0)^\top`$ から Track を生成します。

$$
\hat{\mathbf{x}}_0 = \begin{bmatrix} x_0  \cr  y_0  \cr  0  \cr  0 \end{bmatrix}
$$

$$
P_0 = \begin{bmatrix} \sigma_r^2 & 0 & 0 & 0  \cr 0 & \sigma_r^2 & 0 & 0  \cr 0 & 0 & 100 & 0  \cr 0 & 0 & 0 & 100 \end{bmatrix}
$$

速度の初期不確かさを $`100\ [\text{m/s}]^2`$（標準偏差 10 m/s）にする理由:
1 フレームの観測だけでは速度がわからないため、意図的に大きな値を設定します。
更新を重ねるにつれてカルマンゲインが速度成分を素早く修正し、数フレームで
正しい速度に収束します。

実装 (`kalman.cpp:70`):

```cpp
t.P(2, 2) = 100.0;   // (10 m/s)^2
t.P(3, 3) = 100.0;
t.hits = 1;
t.misses = 0;
```

### 3.6 `predict(t, dt)` — 予測ステップ

$$
\hat{\mathbf{x}}_{k|k-1} = F(\Delta t)\thinspace \hat{\mathbf{x}}_{k-1|k-1}
$$

$$
P_{k|k-1} = F(\Delta t)\thinspace P_{k-1|k-1}\thinspace F(\Delta t)^\top + Q(\Delta t)
$$

`dt <= 0` の場合は何もしません（初回フレームで `last_time` が未設定の場合の
保護）。

実装 (`kalman.cpp:89`):

```cpp
const Eigen::Matrix4d F = transition(dt);
const Eigen::Matrix4d Q = process_noise(dt);
t.x = F * t.x;
t.P = F * t.P * F.transpose() + Q;
```

### 3.7 `innovation_covariance(t)` — イノベーション共分散 $`S`$

$$
S = H\thinspace P_{k|k-1}\thinspace H^\top + R
$$

$`S`$ は $`2 \times 2`$ 行列で、予測誤差楕円の「観測空間への投影」に
観測ノイズを加えたものです。`mahalanobis_sq` と `update` の両方で使います。
呼び出し元で再利用できるよう独立メソッドとして公開しています。

### 3.8 `mahalanobis_sq(t, z)` — マハラノビス距離の 2 乗

$$
d^2 = \mathbf{y}^\top S^{-1} \mathbf{y}, \quad \mathbf{y} = \mathbf{z} - H\thinspace \hat{\mathbf{x}}_{k|k-1}
$$

**実装上の注意**: $`S^{-1}`$ の直接計算ではなく、
`S.ldlt().solve(y)` を使って $`S^{-1}\mathbf{y}`$ を数値的に安定して求めます
(`kalman.cpp:107`)。$`S`$ は半正定値なので LDLT 分解が適しています。

### 3.9 `update(t, z, now)` — 更新ステップ

$$
\mathbf{y} = \mathbf{z} - H\thinspace \hat{\mathbf{x}}_{k|k-1} \quad (\text{イノベーション})
$$

$$
S = H\thinspace P_{k|k-1}\thinspace H^\top + R \quad (\text{イノベーション共分散})
$$

$$
K = P_{k|k-1}\thinspace H^\top\thinspace S^{-1} \quad (\text{カルマンゲイン, } 4 \times 2)
$$

$$
\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + K\thinspace \mathbf{y}
$$

$$
P_{k|k} = (I_4 - K H)\thinspace P_{k|k-1}
$$

副作用として `t.last_update_time_s = now`, `++t.hits`, `t.misses = 0`
を実行します。

**カルマンゲインの直感的解釈**:
- $`P_{k|k-1}`$ が大きい(予測の不確かさが大) → $`K`$ が大きい → **観測を強く信頼**
- $`R`$ が小さい(観測ノイズが小) → $`S`$ が小さい → $`K`$ が大きい → **観測を強く信頼**
- $`\Delta t`$ が大きい(長時間予測) → $`Q`$ により $`P_{k|k-1}`$ が増大 → $`K`$ が大きい

---

## 4. hungarian_assign — 最適割り当てソルバ

ヘッダ: `include/radarcore/tracking/hungarian.hpp`
実装: `src/tracking/hungarian.cpp`

### 4.1 入出力仕様

```cpp
std::vector<int> hungarian_assign(
    std::span<const double> cost,  // 行優先(n_rows × n_cols)
    int n_rows,                    // トラック数
    int n_cols                     // 検出数
);
// 戻り値: サイズ n_rows のベクタ。result[i] = 割り当てられた列インデックス。
//         -1 なら行 i は未割り当て(n_rows > n_cols のときのみ発生)。
```

### 4.2 矩形割り当て問題

$`m`$ 本のトラック(行)と $`n`$ 個の検出(列)について、総コスト最小の 1 対 1 対応を求めます:

$$
\pi^{\ast} = \arg\min_{\pi} \sum_{i=1}^{m} C_{i,\pi(i)} \quad \text{s.t. } \pi \text{ は単射}
$$

- $`m < n`$ のとき: 全トラックが割り当てられる($`n - m`$ 個の検出が余る)
- $`m > n`$ のとき: 最大 $`n`$ 本のトラックが割り当てられ、$`m - n`$ 本が `-1`
- $`m = n`$ のとき: 全行が割り当てられる

### 4.3 Jonker-Volgenant 法(拡張路法)

実装は Jonker-Volgenant スタイルの **拡張路 (augmenting path)** アルゴリズムです。
双対変数 $`u_i`$($`i`$ 行), $`v_j`$($`j`$ 列)を管理し、
スラック行列 $`a_{ij} - u_i - v_j`$ を利用して最短拡張路を探索します。
時間計算量は $`O(n^3)`$ です。

#### 矩形行列の正方化

行と列の数が異なる場合は $`n = \max(m, n')`$ の**正方行列にパディング**します:

- $`m < n'`$（トラック < 検出): ダミー行をゼロコストで追加 →
  余った検出を「コストなし」で受け取り、実際には未割り当てとして返す
- $`m > n'`$（トラック > 検出): ダミー列を `kBig` コストで追加 →
  余ったトラックは強制的にダミー列に割り当てられ、結果では `-1` に変換される

(`hungarian.cpp:78`)

### 4.4 禁止辺と big-M 値

`+inf` の要素は**禁止辺**（ゲート外のペア）を表します。
ただし直接 $`\infty`$ を双対変数の演算に混ぜると数値的に不安定になるため、
`+inf` を有限の big-M 値に変換して扱います:

```cpp
const double kBig = (max_finite + 1.0) * 1e6 + 1e6;
// max_finite: コスト行列中の最大有限値
```

(`hungarian.cpp:57`)

割り当て結果の後処理で、`kBig` 以上のコストの割り当てを `-1` に変換します
(`hungarian.cpp:139`)。これにより、禁止辺には実際に割り当てが発生しません。

---

## 5. TrackerConfig — チューニングパラメータ

ヘッダ: `include/radarcore/tracking/tracker.hpp`

```cpp
struct TrackerConfig {
    double measurement_noise_std{0.5};   // [m]
    double process_noise_std{1.0};       // [m/s²]
    double gate_chi2{9.21};
    double spawn_min_distance_m{1.5};    // [m]
    int    min_hits_to_confirm{3};
    int    n_window_for_confirm{5};
    int    max_misses_before_delete{5};
};
```

### 5.1 `measurement_noise_std` ($`\sigma_r`$)

観測ノイズ標準偏差 [m]。`KalmanCV` に渡され $`R = \sigma_r^2 I_2`$ を構成します。

- 大きくすると: 観測を信頼せず、予測に従う → 滑らかだが応答が遅い
- 小さくすると: 観測を強く信頼 → 素早く反応するが雑音を拾いやすい

CFAR 検出の距離精度 (距離分解能の半分程度) に合わせるのが基本です。

### 5.2 `process_noise_std` ($`\sigma_a`$)

プロセスノイズ標準偏差 [m/s²]。`KalmanCV` に渡され $`Q(\Delta t)`$ を構成します。

- 大きくすると: 状態遷移を信頼せず、大きな加速変動を許容 → 応答が速い
- 小さくすると: 等速度モデルを強く信頼 → 直進車両に最適だが旋回に弱い

対象が歩行者ならば大きめ(5 m/s² 以上)、高速道路の車両ならば小さめを推奨。

### 5.3 `gate_chi2`

マハラノビス距離の 2 乗に対するゲートしきい値。
自由度 2 のカイ二乗分布の累積確率との対応:

| `gate_chi2` | 累積確率 |
|-------------|---------|
| 4.61 | 90% |
| 5.99 | 95% |
| 9.21 | 99% (既定) |
| 13.82 | 99.9% |

「真の関連付けがゲートを通る確率」の意味を持ちます。既定の 9.21 は
「物理的に正しいペアを 99% の確率で通過させる」設定です。

- 大きくすると: ゲートが広くなり、誤関連付けが増える可能性
- 小さくすると: ゲートが狭くなり、本物の検出もはじく可能性

### 5.4 `spawn_min_distance_m` ($`r_\text{spawn}`$)

スポーン抑制半径 [m]。未割り当て検出が既存の非削除トラックから
この距離以内にある場合、新規トラックを生成しません。

**目的**: CFAR のサイドローブが強反射源の周囲に複数の誤検出を生じさせても、
同一物体を指す重複トラックが際限なく生まれることを防ぎます。

`0.0` に設定するとスポーン抑制は無効になります。

### 5.5 `min_hits_to_confirm` ($`M`$) と `n_window_for_confirm` ($`N`$)

M-of-N 確定規則のパラメータ。

$$
\text{Tentative} \to \text{Confirmed} \thickspace \Leftrightarrow\thickspace  \text{hits} \ge M
$$

$$
\text{Tentative} \to \text{Deleted} \thickspace \Leftrightarrow\thickspace \text{frames\_alive} \ge N \thickspace \land\thickspace  \text{hits} < M
$$

| $`M`$ | $`N`$ | 意味 |
|-----|-----|------|
| 3 | 5(既定) | 5フレーム以内に3回ヒットで確定 |
| 1 | 1 | 即時確定(テスト用、誤トラックが増える) |
| 5 | 8 | 厳格(誤確定が減るが応答が遅い) |

クラッタ率が高い環境では $`M`$ を大きく、$`N`$ を大きくするとよいです。

### 5.6 `max_misses_before_delete`

確定トラックが何連続ミスで削除されるかの上限。
外挿(Coasting)を何フレーム続けるかの制御です。

- 大きくすると: 遮蔽や検出欠落に強くなるが、消えた物体のトラックが残る
- 小さくすると: 消えた物体を素早く削除するが、一時的な検出欠落で消えやすい

---

## 6. Tracker — 統括トラッカー

ヘッダ: `include/radarcore/tracking/tracker.hpp`
実装: `src/tracking/tracker.cpp`

### 6.1 状態遷移の完全定義

```
新規検出(未割り当て、スポーン抑制なし)
        │
        ▼
   [Tentative]
   hits++  ← 関連付け成功のたびに
   frames_alive++ ← predict() ごとに
        │
        │ hits >= M
        ├──────────────────────────► [Confirmed]
        │                                  │
        │ frames_alive >= N && hits < M    │ misses > 0 (関連付けなし)
        └──────────────► [Deleted]         ▼
                                      [Coasted]
                                           │
                                           │ misses = 0 (再関連付け)
                                           ├────────────► [Confirmed]
                                           │
                                           │ misses >= max_misses
                                           └────────────► [Deleted]
```

### 6.2 `predict(now)`

```
for each track (state != Deleted):
    dt = now - last_time_s
    KalmanCV::predict(track, dt)
    ++track.frames_alive
last_time_s = now
```

**初回呼び出し時** (`has_last_time_ == false`): `dt` は定義できないため、
`last_time_s` を設定するだけで予測は実行しません。

### 6.3 `associate_and_update(measurements, now)`

**ステップ 1 — コスト行列の構築**:

```
C[i][j] = mahalanobis_sq(track[i], z[j])  if d² <= gate_chi2
         = +inf                             otherwise
         (state == Deleted のトラックの行は全て +inf)
```

行数 = トラック数 ($`m`$)、列数 = 検出数 ($`n`$)。

**ステップ 2 — Jonker-Volgenant (JV) 割り当て**:

```cpp
auto assignment = hungarian_assign(cost, n_tracks, n_meas);
```

**ステップ 3 — 更新またはミス処理**:

```
for each track i:
    j = assignment[i]
    if j == -1 or cost[i][j] == +inf:
        ++track.misses                          // miss
    else:
        KalmanCV::update(track, z[j], now)      // 更新
        mark z[j] as used
```

コスト行列が `+inf` の組み合わせは、JV ソルバが big-M に置き換えた上で
割り当てを返す場合があります。このため**割り当て結果を再度コストで確認**し、
`+inf` のものは miss として扱います(`tracker.cpp:109`)。

**戻り値**: `meas_used` フラグが立っていない検出インデックスのリスト
(新規トラックの候補)。

### 6.4 `spawn_new_tracks(measurements, unassigned_idx, now)`

未割り当て検出ごとに:

1. **スポーン抑制チェック**: 全非削除トラックとのユークリッド距離が
   $`r_\text{spawn}`$ 未満なら **スキップ**
2. 新規 `Track` を生成、`id = next_id_++`、`state = Tentative`
3. `KalmanCV::init_track` で初期化
4. `frames_alive = 1` に設定
5. `tracks_` ベクタに push

スポーン抑制は Tentative を含む**全非削除トラック**を対象とします。
これにより、同一フレームで複数の CFAR サイドローブ検出が来ても、
最初の 1 つでスポーンされた Tentative トラックが残りを抑制します
(`tracker.cpp:169`)。

### 6.5 `prune()`

各トラックの状態を判定して遷移させ、Deleted を除去します。

```
for each track:
    if Tentative:
        hits >= M          → Confirmed
        frames_alive >= N  → Deleted  (M 未達)

    if Confirmed and misses > 0:
        → Coasted

    if Coasted:
        misses == 0        → Confirmed  (再関連付け)
        misses >= max_miss → Deleted

// Deleted トラックをベクタから erase
tracks_.erase(remove_if(...Deleted...), tracks_.end())
```

**Tentative の確定判定**: `frames_alive >= N` のチェックが先に来るように
見えますが、実装は `hits >= M` を先に評価します。つまり `frames_alive >= N`
であっても `hits >= M` なら Confirmed に昇格します(`tracker.cpp:197`)。

### 6.6 `step(measurements, now)`

4 ステップを順に呼ぶワンショットインターフェイス:

```cpp
void Tracker::step(std::span<const Measurement> measurements, double now) {
    predict(now);
    auto unassigned = associate_and_update(measurements, now);
    spawn_new_tracks(measurements, unassigned, now);
    prune();
}
```

### 6.7 `confirmed_tracks()`

```cpp
// state が Confirmed または Coasted のトラックをコピーして返す
```

Coasted(外挿中)を含む理由: 一時的な検出欠落で外挿しているトラックも
「実在する物体」として追跡継続中のため、下流に渡す必要があります。
可視化では Coasted を破線矩形で区別します(`tools-visualization.md`)。

---

## 7. ShapeTracker との関係

`shape::ShapeTracker` は `tracking` モジュールの部品を直接再利用します。

| 機能 | `tracking::Tracker` | `shape::ShapeTracker` |
|------|---------------------|------------------------|
| 追跡対象 | デカルト検出点 $`(x,y)`$ | `OrientedBox` (矩形) |
| 関連付けコスト | マハラノビス距離 $`d^2`$ | 重心ユークリッド距離 $`d^2`$ |
| ゲーティング | $`d^2 \le \chi^2_\text{gate}`$ | $`d \le 6.0\ \text{m}`$ (固定) |
| 位置・速度 | `KalmanCV` で推定 | `KalmanCV` を直接使用 |
| サイズ・角度 | 扱わない | EMA で平滑化 |
| 状態型 | `TrackState` | `ObjectState`(ミラー) |
| ライフサイクル | `Tracker::prune` | `ShapeTracker::step` 内に直接実装 |

`ShapeTracker` は `Tracker` クラスを `motion_` メンバとして持ちますが、
`step` の中では `Tracker::step` を呼ばず、`KalmanCV::predict/update` と
`hungarian_assign` を**直接**呼んでいます。
これはサイズ・ヘディング角の EMA 更新を関連付けと同じループで行うためです。

---

## 8. 数値的な注意点

### 8.1 LDLT 分解による $`S^{-1}\mathbf{y}`$

`mahalanobis_sq` では `S.ldlt().solve(y)` を使います。
$`S`$ は理論上は対称半正定値ですが、浮動小数点誤差で厳密に正定値でない場合も
LDLT は安定して動作します。`S.inverse()` の直接呼び出しは使いません。

一方 `update` の実装では `S.inverse()` を使っています(`kalman.cpp:115`)。
これは $`2 \times 2`$ の小行列なので逆行列の直接計算が数値的に安全です。

### 8.2 big-M 値の計算

```cpp
const double kBig = (max_finite + 1.0) * 1e6 + 1e6;
```

`max_finite` は入力コスト行列中の最大有限値。こうすることで big-M が
「実際のコストの何倍か」ではなく、入力に依存した適切なスケールになります。
全要素が `+inf` の場合(トラックが 0 本または検出が 0 個)でも
`max_finite = 0` により `kBig = 1e6 + 1e6` になり正常動作します。

### 8.3 `predict` の `dt <= 0` ガード

`KalmanCV::predict` は `dt <= 0` のとき即座にリターンします。
複数センサーや ROS bag の再生で同一タイムスタンプが重複して届いた場合でも
$`Q`$ がゼロになったり $`P`$ が壊れることを防ぎます。

---

## 9. テストカバレッジ

### `test_kalman.cpp`

| テスト名 | 検証内容 |
|----------|---------|
| `InitTrackPlacesPositionAtMeasurement` | `init_track` が観測位置に状態を置く |
| `PredictAdvancesPositionByVelocity` | 既知速度からの予測が正確 |
| `UpdatePullsStateTowardMeasurement` | 更新が状態を観測方向に引き寄せる |
| `MahalanobisIsSmallForExpectedMeasurement` | 近い点のマハラノビス距離が遠い点より小さい |
| `ConvergesUnderNoiselessTrack` | ノイズなし観測で 60 フレーム後に真速度に収束 |

### `test_hungarian.cpp`

| テスト名 | 検証内容 |
|----------|---------|
| `SquareIdentityCost` | 恒等コストで対角割り当て |
| `MinimisesTotalCost` | 総コスト最小(手計算と一致) |
| `RectangularMoreColsThanRows` | 列多(検出多)の矩形行列 |
| `RectangularMoreRowsThanCols` | 行多(トラック多)、余行は `-1` |
| `ForbiddenEdgesRejected` | `+inf` の辺が割り当てに使われない |
| `EmptyInputs` | 0 行・0 列の境界値 |

### `test_tracker.cpp`

| テスト名 | 検証内容 |
|----------|---------|
| `SingleTargetBecomesConfirmed` | 1 物体が確定、速度推定が正確 |
| `NoMeasurementsLeaveTracksEmpty` | 検出なしでは確定トラックゼロ |
| `TwoTargetsAssociateCorrectly` | 2 物体が混同されず追跡される |
| `CoastsThenDeletesAfterMissBudget` | 確定後 N ミスで削除される |
| `NoisyMeasurementsStillTrackTrueVelocity` | ノイズあり観測でも速度収束 |
| `SpawnSuppressionKeepsSidelobesOut` | サイドローブ重複検出で 1 トラックのみ確定 |

---

## 10. パラメータ調整指針

### ケース: クラッタが多い(誤トラックが頻発する)

| パラメータ | 方向 | 理由 |
|------------|------|------|
| `gate_chi2` | 小さく(例: 5.99) | ゲートを絞り、誤関連付けを減らす |
| `min_hits_to_confirm` | 大きく(例: 4〜5) | クラッタは連続して現れにくい |
| `n_window_for_confirm` | 大きく(例: 7〜8) | 確定ウィンドウを広げて観察期間を延ばす |
| `spawn_min_distance_m` | 大きく(例: 2.0) | サイドローブ由来の重複スポーンを抑制 |

### ケース: 物体が頻繁に遮蔽される

| パラメータ | 方向 | 理由 |
|------------|------|------|
| `max_misses_before_delete` | 大きく(例: 10) | 遮蔽中も外挿でトラックを保持 |
| `process_noise_std` | 大きく | 遮蔽中の運動モデルの信頼を下げる |

### ケース: 速度推定がふらつく

| パラメータ | 方向 | 理由 |
|------------|------|------|
| `measurement_noise_std` | 大きく | 観測の重みを下げ、速度推定を滑らかに |
| `process_noise_std` | 小さく | 等速度モデルへの信頼を上げる |

### ケース: 初期速度推定の収束が遅い

初期 $`P_{22} = P_{33} = 100\ [\text{m/s}]^2`$ は変更できませんが、
`measurement_noise_std` を小さくすることで観測への反応を速め、
速度推定の収束を早めることができます。

---

[← intro/08-tracking.md](../intro/08-tracking.md) ・ [↑ 目次](../README.md) ・ [architecture.md](architecture.md)
