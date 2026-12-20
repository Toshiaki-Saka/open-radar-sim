# Examples

> **English version: [README.md](README.md)**

## シーンファイル (`scenes/`)

`DynamicScene` クラス (JSON パーサ付き) が読み込める、等速直線運動ターゲットを
記述したシーンファイルです。ライブラリの JSON シーン形式の使い方を示す例として
利用できます。

| ファイル | 内容 |
|----------|------|
| `scenes/two_targets.json` | 2 ターゲット (異なる距離・速度) |
| `scenes/wall_occlusion.json` | 壁による遮蔽を含む 2 ターゲット |

```cpp
// 使用例 (C++)
#include "radarcore/scene/dynamic_scene.hpp"
auto scene = radarcore::scene::parse_scene_json("scenes/two_targets.json");
auto targets = scene.snapshot(/*t=*/0.0);
```

## HTML ビューア (`radar_viewer.html`)

ブラウザで開くだけで、デモ A–F の結果を対話的に見られます(インストール・通信不要)。
結果の例を内蔵しています。手元の結果を見るには「結果フォルダを開く」で
`build/demo_outputs` を選びます。表示言語は日本語です。

## デモの実行方法

**Windows** では、リポジトリルート (`open-radar-sim/`) にある `build_and_run.ps1`
が全デモをまとめて実行します。

```powershell
# open-radar-sim/ ディレクトリで実行
.\build_and_run.ps1                     # 全デモ A–F を実行
.\build_and_run.ps1 -SkipBuild -Demo 5  # デモ E のみ再実行
```

**Linux / macOS** ではリポジトリルートでビルドした後、各バイナリを直接呼んでください。

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release -DRADARCORE_BUILD_APPS=ON
cmake --build build -j

./build/bin/radar_signal_cli --sig 150 --base 200 --period 0.0005 --window 4096 --json
./build/bin/radar_2dfft_cli --json
./build/bin/radar_angle_cli --json
./build/bin/radar_raytrace_cli --fov 90 --rays 121 --json
./build/bin/radar_pipeline_cli --frames 20 --out build/demo_outputs
./build/bin/radar_imaging_cli --out build/demo_outputs/imaging
```

各バイナリに `--help` または引数なしで実行するとヘルプが表示されます。

## Python 可視化

デモ A–D の JSON 出力を可視化する Python コードは `build_and_run.ps1` に
インライン埋め込みされています。デモ E の CSV 出力は `tools/viz/render.py`
で可視化します。

```bash
pip install -r tools/viz/requirements.txt
python tools/viz/render.py --in build/demo_outputs --movie
```
