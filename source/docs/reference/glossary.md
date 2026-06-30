# 用語集

`open-radar-sim` のドキュメントとコードで用いる、レーダー信号処理・検出・
追跡の用語をまとめる。実機の用例は TI TIDEP-01034(JAJU937)に基づく。

---

## 信号・FMCW 関連

| 用語 | 英語 | 説明 |
|------|------|------|
| FMCW | Frequency-Modulated Continuous Wave | 周波数変調連続波。周波数を時間とともに変えた信号を連続送信するレーダー方式。 |
| チャープ | Chirp | 周波数が直線的に変化する 1 本の送信信号(ランプ)。 |
| デチャープ | Dechirp / Mixing | 受信エコーを送信チャープとミキシングし、距離・速度に比例したビート信号を得る処理。 |
| ビート信号 | Beat signal | デチャープ後に得られる、距離とドップラーに対応した低周波信号。 |
| スロープ | Slope | チャープの周波数変化率 = 帯域幅 / チャープ時間。 |
| 帯域幅 | Bandwidth (B) | チャープで掃引する周波数幅。距離分解能を決める。 |
| IF | Intermediate Frequency | 中間周波数。デチャープ後のベースバンド信号帯域。 |
| ADC | Analog-to-Digital Converter | アナログ/ディジタル変換器。 |
| IQ 信号 | In-phase / Quadrature | 反射波の振幅・周波数・位相変化を表す複素信号。I・Q 両方を使う本質は **ビート/ドップラー周波数の符号(向き)を一意化** できること。実信号(I のみ)はスペクトルがエルミート対称になり正負周波数を分離できず、接近/離反を判別できない。複素化で符号付きドップラーが得られ、非曖昧帯域も倍化する。約 3 dB のコヒーレント利得は副次効果。 |
| MMIC | Monolithic Microwave IC | ミリ波集積回路。送受信の RF フロントエンド。 |

## アンテナ・MIMO 関連

| 用語 | 英語 | 説明 |
|------|------|------|
| ULA | Uniform Linear Array | 等間隔リニアアレイ。受信アンテナを等間隔に並べた配列。 |
| MIMO | Multiple-Input Multiple-Output | 複数送信×複数受信。少ない物理アンテナで大きな仮想アレイを作る。 |
| BPM | Binary Phase Modulation | 2 値位相変調。MIMO で送信アンテナを多重化する方式の一つ。 |
| 仮想アレイ | Virtual array | 送受信アンテナの組み合わせで構成される実効的なアンテナ配列。 |
| FOV | Field of View | レーダーが検知可能な角度範囲。TIDEP-01034 は水平 ±60 度。 |
| ボアサイト | Boresight | アンテナの正面方向。方位角 0 度。 |
| RCS | Radar Cross Section | レーダー反射断面積。物体がどれだけ強く電波を反射するかの指標。 |
| EIRP | Equivalent Isotropically Radiated Power | 等価等方輻射電力。 |

## 処理・FFT 関連

| 用語 | 英語 | 説明 |
|------|------|------|
| FFT | Fast Fourier Transform | 高速フーリエ変換。 |
| 距離方向 FFT | Range FFT | チャープ内サンプル列の FFT。ビート周波数→距離。 |
| ドップラー方向 FFT | Doppler FFT | チャープ間の同一距離ビン列の FFT。位相進み→速度。 |
| 角度方向 FFT | Angle FFT | 受信チャネル方向の FFT。アンテナ間位相→方位角。 |
| Range-Doppler マップ | Range-Doppler Map | 距離×速度の 2 次元強度マップ。 |
| レーダーキューブ | Radar Cube | [距離]×[ドップラー]×[アンテナ]の 3 次元データ。 |
| 距離分解能 | Range resolution | 2 目標を距離方向で分離できる最小差 = c/(2B)。 |
| 速度分解能 | Velocity resolution | 2 目標を速度方向で分離できる最小差。フレーム長で決まる。 |
| 窓関数 | Window function | FFT 前に乗じてサイドローブを抑える関数(Hann ほか)。 |
| サイドローブ | Side lobe | 強い反射の裾。弱い目標を覆い隠す原因。 |
| ナイキスト | Nyquist | サンプリング定理の限界周波数。これを超えると折り返しが起きる。 |
| Vmax | Maximum unambiguous velocity | あいまいさなく測定できる最大速度。 |

## 検出関連

| 用語 | 英語 | 説明 |
|------|------|------|
| Detection | Detection | 1 フレームの検出処理(FFT〜検出リスト)。物体の連続性は持たない。 |
| CFAR | Constant False Alarm Rate | 定誤警報率検出。周辺ノイズに応じた適応しきい値で検出する。 |
| CA-CFAR | Cell-Averaging CFAR | セル平均型 CFAR。トレーニングセルの平均でノイズを推定する。 |
| CUT | Cell Under Test | CFAR で判定対象とする注目セル。 |
| ガードセル | Guard cell | CUT のすぐ隣。目標エネルギーのノイズ推定への漏れを防ぐため除外する。 |
| トレーニングセル | Training cell | CUT 周辺のノイズ推定に使うセル。 |
| ピークグループ化 | Peak grouping | 隣接 CFAR セルを 1 検出に統合する処理。 |
| クラスタリング | Clustering | 近接した検出点を 1 つのグループに束ねる処理。 |
| 補間 | Interpolation | FFT ビン間の真のピーク位置を推定し精度を上げる処理。 |
| ポイントクラウド | Point cloud | 検出リスト。距離・速度・方位角・SNR を持つ点の集合。 |
| SNR | Signal-to-Noise Ratio | 信号対雑音比。 |
| SCR | Signal-to-Clutter Ratio | 信号対クラッタ比。 |
| クラッタ | Clutter | 目標以外からの不要反射(路面・ガードレールなど)。 |
| 動的クラッタ | Dynamic clutter | 自車移動により速度を持って見える静止物の反射。 |
| 速度プロファイル | Velocity profile | 静止物の径方向速度が方位角に対して描く正弦曲線。 |
| 誤検知 | False Positive (FP) | 対象物がないのに検出/警報すること。 |
| 不検知 | False Negative (FN) | 対象物があるのに検出/警報しないこと。 |

## 追跡関連

| 用語 | 英語 | 説明 |
|------|------|------|
| Tracker | Tracker / Tracking | 検出点を時系列で結び、物体に永続 ID と状態を与える処理。 |
| トラック | Track | 1 つの被追跡物体。位置・速度の状態と ID を持つ。 |
| GTrack | Group Tracker | 複数の反射点を 1 物体(グループ)として追跡する追跡器。 |
| EKF | Extended Kalman Filter | 拡張カルマンフィルタ。非線形な観測モデルを線形化して扱う。 |
| カルマンゲイン | Kalman gain | 予測と観測をどの重みで混ぜるかを決める係数。 |
| イノベーション | Innovation | 観測と予測の差(観測残差)。 |
| プロセスノイズ | Process noise | 運動モデルの不確かさ。共分散行列 Q で表す。 |
| 状態ベクトル | State vector | 追跡対象の状態。本実装では [x, y, vx, vy]。 |
| ゲーティング | Gating | 予測位置の周りに探索範囲を設け、関連付け候補を絞る処理。 |
| マハラノビス距離 | Mahalanobis distance | 共分散を考慮した統計的距離。ゲート判定に使う。 |
| データ関連付け | Data association | 検出点と既存トラックの対応づけ。 |
| GNN | Global Nearest Neighbor | 大域最近傍。総コスト最小の 1 対 1 割り当て。 |
| 線形割当 (LAP) | Linear Assignment Problem | 総コスト最小の 1 対 1 割り当てを求める問題。最適解法に **ハンガリアン法(Kuhn-Munkres)** と **Jonker-Volgenant 法(JV)** があり、両者は別アルゴリズム(本リポジトリの `hungarian_assign` は実体は JV)。 |
| M-of-N 確定 | M-of-N confirmation | 直近 N 回中 M 回ヒットしたトラックを確定する規則。 |
| Coast | Coasting | 更新を逃したトラックを予測のみで継続する状態。 |
| スポーン抑制 | Spawn suppression | 既存トラック近傍の検出からの新規生成を抑える処理。 |

## システム・車載関連

| 用語 | 英語 | 説明 |
|------|------|------|
| ADAS | Advanced Driver Assistance System | 先進運転支援システム。 |
| BSD | Blind Spot Detection | 死角検出。隣接車線後方の車両をドライバーに警告する。 |
| LCA | Lane Change Assist | 車線変更支援。 |
| RCTA | Rear Cross Traffic Alert | 後方クロストラフィックアラート。 |
| ACC | Adaptive Cruise Control | 車間距離制御付きクルーズコントロール。 |
| AEB | Autonomous Emergency Braking | 衝突被害軽減ブレーキ。 |
| ECU | Electronic Control Unit | 電子制御ユニット。 |
| CAN / CAN-FD | Controller Area Network (Flexible Data-rate) | 車載ネットワーク規格。 |
| DPU | Data Processing Unit | TIDEP-01034 の処理段の単位(Range DPU など)。 |
| HWA | Hardware Accelerator | レーダー処理用ハードウェアアクセラレータ。 |
| NCAP | New Car Assessment Programme | 新車アセスメントプログラム(安全性評価)。 |
| DGPS | Differential GPS | 高精度の位置計測用の差動 GPS。 |

---

関連ドキュメント:
入門編 [`../intro/`](../intro/)(フーリエ・FFT・FMCW)、
[`architecture.md`](architecture.md)、
[`signal-synthesis.md`](signal-synthesis.md)、
[`detection-pipeline.md`](detection-pipeline.md)、
[`object-shape.md`](object-shape.md)。
