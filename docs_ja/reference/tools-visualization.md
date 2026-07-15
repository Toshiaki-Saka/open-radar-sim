# Python 可視化ツール — `tools/viz/render.py`

`radar_pipeline_cli` が出力する CSV を読み込み、点群・矩形・トラック軌跡・
Range-Doppler マップを **静止画(PNG 連番)と動画(MP4 / GIF)** で表示する
Python スクリプトです。

依存: `matplotlib`、`numpy`、(動画化に)`imageio[ffmpeg]`。

---

## 1. 役割

C++ 側は **数値の正しさ** を担当し、可視化の柔軟さは Python 側に任せる、という
2 言語分担です。設計理由:

- 可視化は **試行錯誤の頻度が高い**(色・凡例・スケール調整)。Python の
  matplotlib なら数行で書き換えられます。
- 動画化は **ffmpeg まわりのお世話** が必要で、これも Python の `imageio`
  が担当する方がシンプル。
- C++ の `radar_pipeline_cli` は CSV を吐くだけで、可視化のことを知らずに済む。

---

## 2. 入力ファイル

`radar_pipeline_cli --out DIR` で書き出される、以下のファイル群を読みます。

| ファイル | 内容 |
|----------|------|
| `meta.json` | チャープ・アレイ設定、フレーム数、雑音 σ、CFAR しきい値 |
| `frame_XXX_cloud.csv` | フレーム XXX の点群(`x, y, range_m, velocity_mps, azimuth_rad, snr`) |
| `frame_XXX_boxes.csv` | フレーム XXX の確定オブジェクト(`id, state, cx, cy, vx, vy, length, width, heading_rad, ref_corner, ref_x, ref_y, support`) |
| `frame_XXX_rdmap.csv` | (任意)Range-Doppler 振幅マップ |

`--save-rdmap` を付けて `radar_pipeline_cli` を起動した場合だけ `rdmap` CSV が
出ます。

---

## 3. 使い方

```bash
# 依存パッケージのインストール(初回のみ)
pip install -r tools/viz/requirements.txt

# 基本: PNG 連番だけ
python tools/viz/render.py --in build/demo_outputs

# 動画(MP4 + GIF)も生成
python tools/viz/render.py --in build/demo_outputs --movie

# 軸範囲を狭めて拡大表示
python tools/viz/render.py --in build/demo_outputs --xlim -5,35 --ylim -15,15

# fps を変える
python tools/viz/render.py --in build/demo_outputs --movie --fps 20
```

出力は `--in` で指定したディレクトリの中の `plots/` サブディレクトリに集まります。

| 出力ファイル | 内容 |
|--------------|------|
| `frame_XXX.png` | 各フレームの図(点群 + 矩形 + ID/サイズ/速度ラベル) |
| `rdmap_XXX.png` | Range-Doppler マップ([dB] 表示)(`--save-rdmap` 時のみ) |
| `pipeline.gif` | 連番をまとめた GIF |
| `pipeline.mp4` | 連番をまとめた MP4(ffmpeg がある場合) |

---

## 4. 図の見方

### `frame_XXX.png`

```
       ┌──────────────────────────────┐
       │                          ◇   │ ← トラック ID と矩形
       │      ▲ radar      ●ID 1    │
       │     ●●              ▼      │
       │     ●●●●           ●●●●     │ ← 点群(SNR で色分け)
       │   ●● ●●●     ●●●●● ●●●●   │
       │           ●●●●●●● ●●●●     │
       └──────────────────────────────┘
                                    SNR colorbar
```

- 赤い ▲ … 自車レーダーの位置(原点)
- 散らばった小さい点 … 検出点群。色は **SNR が高いほど明るい色**
  (`viridis` カラーマップ)
- 縁取りされた矩形 … 確定オブジェクト(L字フィットで推定された幅・長さ・ヘディング)
- 矩形上の小さな丸 … 参照点(原点に最も近い角)
- 矩形から伸びる矢印 … ヘディング方向
- 矩形の上の白いラベル … `ID + サイズ + (vx, vy)`
- 実線の矩形 … `confirmed` 状態 / 破線 … `coasted` 状態(外挿中)

### `rdmap_XXX.png`(任意)

横軸が距離、縦軸が速度の **Range-Doppler マップ**。`magma` カラーマップで
[dB] 表示。物体は明るいピーク、雑音床は暗い背景になります。

---

## 5. 内部構造(概要)

```
render.py
├── load_cloud(path)      … *_cloud.csv を構造化配列で読む
├── load_boxes(path)      … *_boxes.csv を辞書のリストで読む
├── box_corners(...)      … OrientedBox の 4 隅を計算
├── render_frame(...)     … 1 フレームの PNG を描く
├── render_rdmap(...)     … RD マップを画像化(任意)
└── main()                … 全フレームを処理 + 動画化
```

すべて 300 行弱の単一ファイル。配色や凡例を変えたい場合は `render_frame` の
中身を直接編集してください。

---

## 6. よくある拡張

- **Range-Doppler の重ね合わせ**: 検出セルを RD マップに ★ で重ねる
- **トラック軌跡の追従線**: フレーム間を結ぶ折れ線を追加(`render.py` に
  `track_history` を貯めるだけ)
- **複数シーン並べ**: 4 つのサブプロットを敷いて 4 シナリオを並列表示

これらは Python なので、本番コードを変えずに試せます。

---

## 7. 関連

- 入門: [07. パイプライン全体図](../intro/07-pipeline-overview.md) §7.4
- 出力する側: `radar_pipeline_cli`(`apps/cli_pipeline/main.cpp`)
