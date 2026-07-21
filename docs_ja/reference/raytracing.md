# scene モジュール — 2 次元レイトレーシング(別解析手法)

`radarcore::scene` は、**信号波合成を経由しないもう一つの解析経路**を提供します。
本流の `signal → processing` パイプラインに対し、ここでは **幾何形状の世界**で
直接「どの方向に何があるか」を求めます。

CLI は `radar_raytrace_cli` で、本流とは独立に動かせます。

---

## 1. 位置づけ

```
                    本流(信号レベル)
  シーン真値 ──→ ① 信号合成 ──→ ② FFT ──→ ③ CFAR ──→ 点群 ──→ 形状追跡

                       別解析手法
  シーン幾何 ──→ レイトレーシング ──→ 検出 ──→ (同じ後段に接続可能)
```

両者の関係:

| 観点 | 本流(`signal + processing`) | レイトレ(`scene`) |
|------|-----------------------------|--------------------|
| 入力 | 点反射体のリスト(`TargetSpec`) | 円・線分・壁などの幾何形状 |
| 経由 | IQ 信号波 + 雑音 + FFT + CFAR | レイと幾何形状の交差判定 |
| 出力 | 距離・速度・角度・SNR の検出 | 距離・角度の検出(速度は別途与える) |
| 雑音 | 信号レベルで自然に発生 | なし(あえて加えない設計) |
| 用途 | 実機に近い挙動の再現、信号処理アルゴリズムの検証 | 教育、デバッグ、本流結果のクロスチェック |

**「本流の答え合わせ」と「アルゴリズムの直感的理解」の両方で役立ちます。**

---

## 2. 主な API

| 型・関数 | 役割 |
|----------|------|
| `Vec2` | 2 次元ベクトル(`include/radarcore/scene/geometry.hpp`) |
| `Ray2D` | レイ(始点 + 方向)(`geometry.hpp`) |
| `Circle`, `LineSegment`, `WorldObject` | 幾何形状(`objects.hpp`) |
| `intersect_circle`, `intersect_segment` | レイと形状の交差判定(`intersection.hpp`) |
| `RadarRayTracer2D` | 角度掃引によるシーン走査(`raytracer.hpp`) |
| `DynamicScene` | 時間発展するシーン(等速直線運動)(`dynamic_scene.hpp`) |
| `scene_to_targets` | レイトレ結果を `signal::TargetSpec` 形式へ変換(`scene_to_targets.hpp`) |

---

## 3. レイトレーサの使い方

最小例:

```cpp
#include "radarcore/scene/raytracer.hpp"

radarcore::scene::RadarRayTracer2D tracer;
tracer.add_circle({{20.0, 5.0}, 0.5});      // 半径 0.5 m の点目標
tracer.add_segment({{10.0, -5.0}, {30.0, -5.0}});  // 壁

// 視野 ±60°、ビーム 241 本でシーンを掃引
auto scan = tracer.scan(/*fov_deg=*/120.0,
                        /*ray_count=*/241,
                        /*max_bounce=*/1);

for (const auto& d : scan.detections) {
    // d.range_m, d.azimuth_rad, d.hit_point …
}
```

`max_bounce` を増やすと反射を多段(2 次反射まで)考慮できます。
ガラスやコーナーキューブの簡易シミュレーションに有用です。

---

## 4. 動的シーンと本流との接続

時間発展シーン(`DynamicScene`)は、各物体の **位置・速度・幾何形状** を
持ち、任意時刻 $`t`$ のスナップショットを取れます。

```cpp
radarcore::scene::DynamicScene world;
world.add_object(/* 等速直線運動する円目標 */);
auto snap = world.snapshot(/*t_s=*/0.5);
```

このスナップショットを `scene_to_targets` で `signal::TargetSpec` のリストに
変換すれば、**本流のパイプラインに食わせる入力** になります。
レイトレ → 信号合成 → FFT → CFAR、と接続することで「幾何形状を物理に基づいて
信号化する」ハイブリッド経路も組めます。

---

## 5. 注意点

- レイトレ単独では **雑音もクラッタも生まれません**。本流のような「散発的な
  ~640 点群」を作るには、信号レベルの雑音を加える本流経路が必要です。
- 2 次元です。仰角は扱いません(将来の 3 次元化は
  [`architecture.md`](architecture.md) §「将来設計」参照)。
- 速度情報はシーン側で与える必要があります(レイの幾何だけでは決まらない)。

---

## 6. 関連

- 入門: [07. パイプライン全体図](../intro/07-pipeline-overview.md) §7.3
- 別経路: [signal-synthesis.md](signal-synthesis.md), [detection-pipeline.md](detection-pipeline.md)
- 形状追跡(共通の後段): [object-shape.md](object-shape.md)
