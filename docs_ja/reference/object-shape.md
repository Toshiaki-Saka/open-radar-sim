# 物体形状の抽出と追跡(shape モジュール)

`radarcore::shape` は、レーダーのポイントクラウドから**物体の形状(向きの
ある矩形)**を推定し、時系列で追跡するモジュールである。

従来の `tracking` モジュールが「1 検出点 = 1 トラック」で点を追うのに対し、
`shape` モジュールは「複数の点の集まり = 1 物体」として扱い、車両の幅・
長さ・ヘディング角・参照点まで推定する。実機の車載レーダー GUI が表示する
「VCAN Tracks(ID / Size W×L / Head / Ref.P / Pos)」に相当する出力を生成する。

理論的背景は入門編
[06. FMCW レーダーの基礎](../intro/06-fmcw-basics.md) や
[05. レーダーでの FFT](../intro/05-fft-in-radar.md) を、用語は
[`glossary.md`](glossary.md) を参照。

---

## 1. なぜ「点群」ではなく「形状」を追うのか

レーダーから車両を見ると、見えるのは車体の 2 面——側面と前/後面——だけで、
ポイントクラウドは **L 字状**に分布する。点を 1 つずつ追うだけでは、
「その物体がどれくらいの大きさで、どちらを向いているか」が分からない。

`shape` モジュールは、L 字に並んだ点群に**向きのある矩形(OrientedBox)**を
当てはめることで、点群を 1 台の車両として表現する。これにより、警報判定や
経路予測に必要な「物体の外形と進行方向」が得られる。

```
   レーダーから見た車両の点群        L 字フィッティングで矩形を推定
                                    ┌────────────────────┐
       · · · · · · · ·              │ · · · · · · · · ·   │ ← 側面
                     ·              │                  ·  │
                     ·       ───▶   │                  ·  │ ← 前/後面
                     ·              └────────────────────┘
                                       幅 W・長さ L・ヘディング角
```

---

## 2. 処理の流れ

```
  ポイントクラウド (PointCloud2D, ~640 点/フレーム)
        │
        ▼
  ┌──────────────────────┐   shape/euclidean_cluster.cpp
  │ ユークリッドクラスタ │   空間的に近い点を 1 物体候補にまとめる
  │ リング               │   (密度ベース、DBSCAN 相当)
  └──────────┬───────────┘
             │  PointCluster のリスト
             ▼
  ┌──────────────────────┐   shape/l_shape_fit.cpp
  │ L 字フィッティング   │   各クラスタに向きのある矩形を当てはめ、
  │                      │   幅・長さ・ヘディング角を推定
  └──────────┬───────────┘
             │  OrientedBox のリスト
             ▼
  ┌──────────────────────┐   shape/shape_tracker.cpp
  │ 形状トラッカー       │   矩形を時系列で追跡。中心は等速度カルマン、
  │                      │   サイズ・角度は EMA で平滑化
  └──────────┬───────────┘
             │  TrackedObject のリスト(ID・位置・速度・サイズ・参照点)
             ▼
       警報判定 / 可視化

  ※ クラスタリング + L 字フィットの 2 段は、shape/object_extractor.cpp の
    extract_objects() で一括実行できる。
```

---

## 3. 各コンポーネント

### 3.1 PointCloud2D / OrientedBox(`point_cloud.hpp`)

- **`Point2D`** — デカルト座標 `(x, y)` の 1 検出点。強度(SNR)も保持できる。
- **`PointCloud2D`** — `Point2D` の集まり。1 フレーム分の点群。
- **`OrientedBox`** — 形状推定の出力。中心 `(cx, cy)`、長さ `length`、幅
  `width`、ヘディング角 `heading_rad` を持つ「向きのある矩形」。`length` は
  常に長い辺、`width` は短い辺。`corners()` で 4 隅の座標、
  `nearest_corner_to_origin()` でレーダーに最も近い隅(参照点)が得られる。
- **`BoxCorner`** — 矩形の 4 隅(FrontLeft / FrontRight / RearLeft /
  RearRight)。実機 GUI の「Ref.P」に対応する。

### 3.2 ユークリッドクラスタリング(`euclidean_cluster.hpp`)

ポイントクラウドを、距離 `eps_m` 以内に隣接点がある点どうしのまとまりに
分割する密度ベースの手法(DBSCAN のクラスタリング部分)。一様な空間
グリッドで近傍探索を高速化し、~640 点規模でおおむね O(N) で動作する。

`processing/cluster.hpp` との違い:あちらは Range-Doppler セル平面で隣接
CFAR セルを「1 物体 = 1 点」に潰す。こちらはデカルト座標の点群を「1 物体
= 複数点のクラスタ」としてまとめ直す。形状推定は複数点を必要とするため、
点を 1 つに潰さずグループとして残す。

### 3.3 L 字フィッティング(`l_shape_fit.hpp`)

点クラスタに向きのある矩形を当てはめ、幅・長さ・ヘディング角を推定する。
**探索ベースの矩形当てはめ**(Zhang ら, 2017)を用いる。

1. 矩形の向き θ を 0〜90 度きざみで回す(矩形は 90 度の回転対称)。
2. 各 θ で全点を矩形の 2 辺方向に射影する。
3. 当てはまりの良さを採点する。採点基準は 2 種類:
   - **Variance** — 各辺への射影残差の分散の小ささ。素直で頑健(既定)。
   - **Closeness** — 点と最近接辺との近さ(Zhang らの "closeness" 基準)。
4. 最良の θ を選び(必要なら細探索)、射影範囲から矩形を復元する。

最小外接矩形と違い、L 字フィッティングは外れ値に強く、向きが安定する。
L 字の頂点(2 面が交わる角)が矩形の 1 隅として自然に求まるため、参照点も
そのまま得られる。

> 参考: X. Zhang, W. Xu, C. Dong, J. M. Dolan, "Efficient L-Shape Fitting
> for Vehicle Detection Using Laser Scanners", IEEE IV, 2017.

### 3.4 オブジェクト抽出(`object_extractor.hpp`)

`extract_objects()` は、クラスタリングと L 字フィットを 1 関数で実行する
高水準エントリポイント。サイズゲート(長すぎる/短すぎる箱を棄却)も行う。
CLI や形状トラッカーはこれを呼ぶだけで「点群 → 物体形状リスト」を得られる。

### 3.5 形状トラッカー(`shape_tracker.hpp`)

フレームごとの `OrientedBox` を時系列で追跡し、各物体に永続的な ID を与える。

- **中心の運動** — 等速度カルマンフィルタ(`tracking::KalmanCV`)で平滑化・
  外挿。点群追跡で実績のあるカルマン演算をそのまま再利用する。
- **関連付け** — 物体中心の最近傍を Jonker-Volgenant 法(`hungarian_assign`、
  実体は JV)で解く。
- **サイズ・ヘディング角** — 運動モデルを持たないため、各フレームの L 字
  フィット結果を指数移動平均(EMA)で平滑化する。レーダーの L 字フィットは
  フレーム間でばらつくため、生値のままだと矩形がちらつく。EMA はこれを抑える。
  ヘディング角は ±180 度を跨ぐので、角度補間で平滑化する。
- **ライフサイクル** — M-of-N 確定、Coast(外挿)、削除、スポーン抑制。
  `tracking` モジュールと同じ考え方。

`TrackedObject` の各フィールドは、実機 GUI 表示と次のように対応する。

| TrackedObject | 実機 GUI |
|---------------|----------|
| `id` | ID |
| `box.width` / `box.length` | Size W / L |
| `box.heading_rad` | Head |
| `reference_corner` | Ref.P(原点に最も近い隅) |
| `box.cx` / `box.cy` | C.Pos(中心位置) |
| `reference_point()` | R.Pos(参照点の座標) |
| `vx` / `vy` | 速度ベクトル |

---

## 4. CLI デモ(Demo E: `radar_pipeline_cli`)

このモジュール(クラスタリング → L字フィット → 形状追跡)を含むエンドツーエンドの
デモは **Demo E** の `apps/cli_pipeline`(`radar_pipeline_cli`)である。合成ポイント
クラウド(複数車両の L 字反射 + クラッタ + ノイズ)を毎フレーム生成し、抽出 → 追跡を
回して、フレームごとに `frame_XXX_cloud.csv` / `frame_XXX_boxes.csv` / `meta.json` を
書き出す。

```sh
# フレームごとの CSV を出力(build/demo_outputs/ 配下)
radar_pipeline_cli --frames 20 --out build/demo_outputs

# Range-Doppler マップ CSV も併せて出力
radar_pipeline_cli --frames 20 --save-rdmap --out build/demo_outputs
```

確定オブジェクトは `frame_XXX_boxes.csv` の 1 行
(`id, state, cx, cy, vx, vy, length, width, heading_rad, ref_corner, ref_x, ref_y, support`)
として出力される。下は 1 物体分を読みやすく並べた例:

```
  ID    1 (180)
  Sts   Confirmed
  Head  0.01 rad (+0.3 deg)
  Size  W:2.17m  L:4.81m
  Ref.P Rear Right Corner [3]
  Speed vx:-7.18  vy:+0.54 m/s
             LNG        LAT
  C.Pos    +33.57m     +4.12m
  R.Pos    +31.18m     +3.02m
```

---

## 5. 既知の制約

- **L 字フィットの前提** — 物体が L 字状に見えること(2 面が観測される
  こと)を仮定する。1 面しか見えない場合や点が少ない場合、矩形の長さ・
  向きの推定は不安定になる。
- **ヘディングの前後あいまいさ** — 矩形は幾何だけでは前後を区別できない。
  既定では「+length 軸が原点から遠ざかる向き」に正規化し、形状トラッカーが
  フレーム間の連続性で前後を安定させる。ドップラー速度を使った確定的な
  前後判定は未実装。
- **3 次元・仰角** — このページの処理は方位角平面(2 次元)のみ。3 次元版は
  [`imaging-radar.md`](imaging-radar.md) を参照。
- **クラスタの分離・併合** — 近接して走る 2 台が 1 クラスタに併合される、
  あるいは点が疎な 1 台が分裂する場合がある。`eps_m` とサイズゲートで
  ある程度は防げるが、完全ではない。

---

関連ドキュメント:
[`architecture.md`](architecture.md)、
[`signal-synthesis.md`](signal-synthesis.md)、
[`detection-pipeline.md`](detection-pipeline.md)、
入門編 [07. パイプライン全体図](../intro/07-pipeline-overview.md)。
