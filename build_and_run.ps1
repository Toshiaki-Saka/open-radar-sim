<#
.SYNOPSIS
    open-radar-sim — ビルド・シミュレーション・デモ表示 一括スクリプト

.DESCRIPTION
    3 本の exe をそれぞれパラメータ付きでビルド・実行し、結果を可視化します。

    実行するデモ:
      [A] radar_signal_cli   — 生 FFT スペクトル (ミキシング → 差周波数 + 和周波数)
      [B] radar_2dfft_cli    — 2次元FFT (Range-Doppler マップ)
      [C] radar_angle_cli    — 角度推定 (ULA 位相差法)
      [D] radar_raytrace_cli — 2D レイトレーシング
      [E] radar_pipeline_cli — FMCW フルパイプライン（IQ 合成→FFT→CFAR→形状追跡）

.EXAMPLE
    # デフォルト設定でビルドから全デモ実行・グラフ表示まで
    .\build_and_run.ps1

.EXAMPLE
    # ビルドをスキップして、パイプラインフレーム数だけ変えて再実行
    .\build_and_run.ps1 -SkipBuild -PipelineFrames 40

.EXAMPLE
    # デバッグビルド、レイ数を増やして実行、PNG を自動で開く
    .\build_and_run.ps1 -BuildType Debug -RaytraceRays 361 -ShowPlots
#>

[CmdletBinding()]
param (
    # ---- ビルド ---------------------------------------------------------------
    [ValidateSet('Release','Debug')]
    [string]$BuildType    = 'Release',   # cmake ビルド構成
    [switch]$SkipBuild,                  # cmake をスキップ（ビルド済みの場合）
    [switch]$CleanBuild,                 # build/ を削除してクリーンビルド

    # ---- デモ選択 -------------------------------------------------------------
    [ValidateRange(1,5)]
    [int[]]$Demo = @(),                  # 実行するデモ番号 (1=A, 2=B, 3=C, 4=D, 5=E); 省略時は全デモ

    # ---- デモ A : radar_signal_cli ---------------------------------------------
    [int]   $SignalWindow  = 4096,       # FFT ウィンドウサイズ（サンプル数）
    [int]   $SignalSampleRateKHz = 1000, # サンプルレート [kHz]

    # ---- デモ B : radar_2dfft_cli --------------------------------------------
    [int]   $TwodNchirp  = 64,          # チャープ数
    [int]   $TwodNsample = 512,         # 1チャープのサンプル数

    # ---- デモ C : radar_angle_cli (角度推定) ------------------------------------
    # (パラメータなし — ターゲット・アンテナ設定は main.cpp 内で固定)

    # ---- デモ D : radar_raytrace_cli ------------------------------------------
    [double]$RaytraceFov   = 90.0,      # 視野角 [deg]
    [int]   $RaytraceRays  = 121,       # レイ本数
    [int]   $RaytraceBounce = 1,        # 最大バウンス数

    # ---- デモ E : radar_pipeline_cli ------------------------------------------
    [int]   $PipelineFrames  = 100,     # シミュレーションフレーム数
    [double]$PipelineDt      = 0.1,     # フレーム間隔 [s]
    [int]   $PipelineNchirp  = 128,     # 1 フレームのチャープ数
    [int]   $PipelineNsample = 512,     # 1 チャープのサンプル数
    [int]   $PipelineNrx     = 4,       # 受信チャネル数
    [double]$PipelineNoise   = 1.0,     # IQ 白色雑音 σ（大きいほどクラッタ多）
    [double]$PipelineCfarThr = 2.2,     # CFAR しきい係数（大きいほど検出を絞りクラッタを抑制）
    [int]   $PipelineSeed    = 1,       # 乱数シード
    [switch]$PipelineSaveRdmap,         # Range-Doppler マップ CSV も保存

    # ---- 表示 -----------------------------------------------------------------
    [switch]$ShowPlots,                  # 生成した PNG を既定のビューアで開く
    [switch]$Movie                       # パイプライン結果を MP4/GIF にまとめる
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# ---------------------------------------------------------------------------
# パス定義
# ---------------------------------------------------------------------------
# 生成される成果物のディレクトリ構成（すべて source/build/ 配下）:
#
#   source/build/                         ← $BuildDir  (CMake の生成物ルート)
#   ├─ bin/<Release|Debug>/*.exe          ← $BinDir    ステップ1でビルドする 5 本の CLI exe
#   │     radar_signal_cli / radar_2dfft_cli / radar_angle_cli /
#   │     radar_raytrace_cli / radar_pipeline_cli
#   └─ demo_outputs/                      ← $OutDir    全デモの成果物ルート
#      ├─ spectrum_raw.json               デモA: 生FFTスペクトル（可視化の入力データ）
#      ├─ 2dfft.json                      デモB: Range-Doppler データ（同上）
#      ├─ angle.json                      デモC: 角度推定データ（同上）
#      ├─ scan.json                       デモD: レイトレーシングデータ（同上）
#      ├─ demoA_spectrum_raw.png          デモA: 生FFTスペクトル図
#      ├─ demoB_rdmap.png                 デモB: 2次元FFT / Range-Doppler マップ図
#      ├─ demoC_angle.png                 デモC: 角度推定（ULA 位相差法）図
#      ├─ demoD_scan.png                  デモD: 2D レイトレーシング図
#      ├─ meta.json                       デモE: チャープ/アレイ設定とフレーム一覧
#      ├─ frame_XXX_cloud.csv             デモE: フレームごとの CFAR 点群
#      ├─ frame_XXX_boxes.csv             デモE: フレームごとの確定オブジェクト矩形
#      ├─ frame_XXX_rdmap.csv             デモE: Range-Doppler マップ（-PipelineSaveRdmap 指定時のみ）
#      └─ plots/                          ← $PlotDir   デモE の描画・動画の出力先
#         ├─ frame_XXX.png                デモE: フレームごとの図（点群+矩形+ID/サイズ）
#         ├─ rdmap_XXX.png                デモE: Range-Doppler 画像（rdmap CSV がある場合）
#         ├─ pipeline.gif                 デモE: 全フレーム連結アニメ（-Movie 指定時のみ）
#         └─ pipeline.mp4                 デモE: 同上 MP4（-Movie 指定時 & ffmpeg がある場合）
#
# 注:
#   - JSON/CSV は各 CLI exe が、PNG/動画は Python(matplotlib/render.py)が生成します。
#   - デモ A〜D の PNG は $OutDir 直下、デモ E の PNG/動画は $PlotDir 配下です。
#   - -CleanBuild 指定時は $BuildDir ごと削除されるため、上記成果物もすべて消えます。
$RepoRoot  = $PSScriptRoot
$SourceDir = Join-Path $RepoRoot 'source'
$BuildDir  = Join-Path $SourceDir 'build'
$OutDir    = Join-Path $BuildDir 'demo_outputs'   # デモ A〜E の JSON/CSV と デモ A〜D の PNG
$PlotDir   = Join-Path $OutDir 'plots'            # デモ E のフレーム PNG / 動画

# -SkipBuild 時は既存ビルドのフォルダを自動検出（Release → Debug の順）
function Resolve-BinDir([string]$BuildType, [bool]$SkipBuild) {
    $explicit = Join-Path $BuildDir "bin\$BuildType"
    if (-not $SkipBuild) { return $explicit }   # ビルド時は指定構成に従う

    if (Test-Path (Join-Path $explicit 'radar_signal_cli.exe')) { return $explicit }

    foreach ($fallback in @('Release','Debug')) {
        $dir = Join-Path $BuildDir "bin\$fallback"
        if (Test-Path (Join-Path $dir 'radar_signal_cli.exe')) {
            Write-Host "  [info] $BuildType の exe が見つからないため $fallback を使用します" -ForegroundColor DarkYellow
            return $dir
        }
    }
    return $explicit   # 見つからなくても後続のエラーに任せる
}

$BinDir    = Resolve-BinDir $BuildType $SkipBuild.IsPresent
$ExeSignal   = Join-Path $BinDir 'radar_signal_cli.exe'
$Exe2dFFT    = Join-Path $BinDir 'radar_2dfft_cli.exe'
$ExeAngle    = Join-Path $BinDir 'radar_angle_cli.exe'
$ExeRaytrace = Join-Path $BinDir 'radar_raytrace_cli.exe'
$ExePipeline = Join-Path $BinDir 'radar_pipeline_cli.exe'

# ---------------------------------------------------------------------------
# ヘルパ関数
# ---------------------------------------------------------------------------
function Write-Header([string]$Text) {
    Write-Host ''
    Write-Host ('=' * 70) -ForegroundColor Cyan
    Write-Host "  $Text" -ForegroundColor Cyan
    Write-Host ('=' * 70) -ForegroundColor Cyan
}

function Write-Step([string]$Text) {
    Write-Host ">> $Text" -ForegroundColor Yellow
}

function Invoke-Exe([string]$Exe, [string[]]$ArgList) {
    Write-Step "$([System.IO.Path]::GetFileName($Exe)) $($ArgList -join ' ')"
    & $Exe @ArgList
    if ($LASTEXITCODE -ne 0) {
        throw "$Exe が終了コード $LASTEXITCODE で失敗しました。"
    }
}

function Open-FileIfRequested([string]$Path) {
    if ($ShowPlots -and (Test-Path $Path)) {
        Start-Process $Path
    }
}

function Should-RunDemo([int]$n) {
    return ($Demo.Count -eq 0) -or ($n -in $Demo)
}

# ---------------------------------------------------------------------------
# ステップ 0: クリーンビルド（要求時）
# ---------------------------------------------------------------------------
if ($CleanBuild -and (Test-Path $BuildDir)) {
    Write-Header 'クリーンビルド: build/ を削除します'
    Remove-Item -Recurse -Force $BuildDir
    Write-Host "  削除完了: $BuildDir"
}

# ---------------------------------------------------------------------------
# ステップ 1: CMake ビルド
# ---------------------------------------------------------------------------
if (-not $SkipBuild) {
    Write-Header "ステップ 1: CMake ビルド ($BuildType)"

    Push-Location $SourceDir
    try {
        if (-not (Test-Path $BuildDir)) {
            Write-Step 'cmake configure'
            cmake -B build `
                  -DCMAKE_BUILD_TYPE=$BuildType `
                  -DRADARCORE_BUILD_APPS=ON `
                  -DRADARCORE_BUILD_TESTS=OFF `
                  -DRADARCORE_BUILD_C_API=OFF
        } else {
            Write-Step 'cmake configure (既存 build/ を再利用)'
            cmake -B build -DCMAKE_BUILD_TYPE=$BuildType
        }

        Write-Step 'cmake --build'
        cmake --build build --config $BuildType -j
    } finally {
        Pop-Location
    }

    # exe の存在確認
    foreach ($exe in @($ExeSignal, $Exe2dFFT, $ExeAngle, $ExeRaytrace, $ExePipeline)) {
        if (-not (Test-Path $exe)) {
            throw "ビルド後に exe が見つかりません: $exe"
        }
    }
    Write-Host '  ビルド完了' -ForegroundColor Green
} else {
    Write-Host '  -SkipBuild が指定されたためビルドをスキップします' -ForegroundColor DarkGray
    foreach ($exe in @($ExeSignal, $Exe2dFFT, $ExeAngle, $ExeRaytrace, $ExePipeline)) {
        if (-not (Test-Path $exe)) {
            throw "exe が見つかりません（先にビルドしてください）: $exe"
        }
    }
}

# 出力ディレクトリ作成
New-Item -ItemType Directory -Force -Path $OutDir  | Out-Null
New-Item -ItemType Directory -Force -Path $PlotDir | Out-Null

# ---------------------------------------------------------------------------
# ステップ 2: デモ A — radar_signal_cli（生 FFT スペクトル）
# ---------------------------------------------------------------------------
if (Should-RunDemo 1) {
Write-Header 'ステップ 2 [デモ A] radar_signal_cli — IQ ミキシング（差周波数・和周波数）'
Write-Host "  受信信号  : 150 Hz  |  LO (ミキサ): 200 Hz"
Write-Host "  期待ピーク: |200-150|=50 Hz  /  200+150=350 Hz"
Write-Host "  サンプルレート: 2 kHz (period=0.0005 s)  ウィンドウ: $SignalWindow サンプル"

$sigRawJson = Join-Path $OutDir 'spectrum_raw.json'

# テキスト出力（コンソール確認）
Invoke-Exe $ExeSignal @('--sig', 150, '--base', 200, '--period', 0.0005, '--window', $SignalWindow)

# JSON 出力（可視化用）
Write-Step "JSON 保存 -> $sigRawJson"
& $ExeSignal --sig 150 --base 200 --period 0.0005 --window $SignalWindow `
    --json | Out-File -Encoding utf8 $sigRawJson
} # /デモ A

# ---------------------------------------------------------------------------
# ステップ 3: デモ B — radar_2dfft_cli（2次元 FFT / Range-Doppler マップ）
# ---------------------------------------------------------------------------
if (Should-RunDemo 2) {
Write-Header 'ステップ 3 [デモ B] radar_2dfft_cli — 2次元FFT (Range-Doppler マップ)'
Write-Host "  77 GHz / BW=1 GHz / 64 chirps x 512 samples"
Write-Host "  Target-A: 15 m  +8 m/s (接近)  |  Target-B: 15 m  -5 m/s (遠ざかる)  ← 同一距離!"

$twodJson = Join-Path $OutDir '2dfft.json'

Invoke-Exe $Exe2dFFT @('--nchirp', $TwodNchirp, '--nsample', $TwodNsample)

Write-Step "JSON 保存 -> $twodJson"
& $Exe2dFFT --nchirp $TwodNchirp --nsample $TwodNsample `
    --json | Out-File -Encoding utf8 $twodJson
} # /デモ B

# ---------------------------------------------------------------------------
# ステップ 4: デモ C — radar_angle_cli（角度推定: ULA 位相差法）
# ---------------------------------------------------------------------------
if (Should-RunDemo 3) {
Write-Header 'ステップ 4 [デモ C] radar_angle_cli — 角度推定 (ULA 位相差法)'
Write-Host "  77 GHz  1TX / 2RX  d=0.000625 m  (d/lambda=0.1604)"
Write-Host "  Target-1: 10 m  45 deg  |  Target-2: 20 m  60 deg"

$angleJson = Join-Path $OutDir 'angle.json'

Invoke-Exe $ExeAngle @()

Write-Step "JSON 保存 -> $angleJson"
& $ExeAngle --json | Out-File -Encoding utf8 $angleJson
} # /デモ C

# ---------------------------------------------------------------------------
# ステップ 5: デモ D — radar_raytrace_cli（2D レイトレーシング）
# ---------------------------------------------------------------------------
if (Should-RunDemo 4) {
Write-Header 'ステップ 5 [デモ D] radar_raytrace_cli — 2D レイトレーシング'
Write-Host "  FOV    : $RaytraceFov deg"
Write-Host "  レイ数 : $RaytraceRays"
Write-Host "  バウンス: $RaytraceBounce"

$scanJson = Join-Path $OutDir 'scan.json'

Invoke-Exe $ExeRaytrace @('--fov', $RaytraceFov, '--rays', $RaytraceRays, '--bounce', $RaytraceBounce)

Write-Step "JSON 保存 -> $scanJson"
& $ExeRaytrace --fov $RaytraceFov --rays $RaytraceRays --bounce $RaytraceBounce `
    --json | Out-File -Encoding utf8 $scanJson
} # /デモ D

# ---------------------------------------------------------------------------
# ステップ 6: デモ E — radar_pipeline_cli（FMCW フルパイプライン）
# ---------------------------------------------------------------------------
if (Should-RunDemo 5) {
Write-Header 'ステップ 6 [デモ E] radar_pipeline_cli — FMCW フルパイプライン'
Write-Host "  フレーム数: $PipelineFrames  dt=$PipelineDt s"
Write-Host "  チャープ  : $PipelineNchirp chirps x $PipelineNsample samples  Nrx=$PipelineNrx"
Write-Host "  ノイズ σ  : $PipelineNoise  CFAR しきい: $PipelineCfarThr"

$pipeArgs = @(
    '--frames',   $PipelineFrames,
    '--dt',       $PipelineDt,
    '--nchirp',   $PipelineNchirp,
    '--nsample',  $PipelineNsample,
    '--nrx',      $PipelineNrx,
    '--noise',    $PipelineNoise,
    '--cfar-thr', $PipelineCfarThr,
    '--seed',     $PipelineSeed,
    '--out',      $OutDir
)
if ($PipelineSaveRdmap) { $pipeArgs += '--save-rdmap' }

Push-Location $SourceDir
try {
    Invoke-Exe $ExePipeline $pipeArgs
} finally {
    Pop-Location
}
} # /デモ E

# ---------------------------------------------------------------------------
# ステップ 7: Python 可視化
# ---------------------------------------------------------------------------
Write-Header 'ステップ 7: Python 可視化'

$pyRender = Join-Path $SourceDir 'tools\viz\render.py'

# --- 信号 / レイトレーシングの PNG 生成（非インタラクティブ） ---
Write-Step '信号・レイトレーシング PNG を生成'
$vizScript = @'
import matplotlib
matplotlib.use('Agg')
import json, sys
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

out = Path(sys.argv[1])
demos = set(int(x) for x in sys.argv[2].split(',')) if len(sys.argv) > 2 else {1,2,3,4}

# ---- Demo A: mixing spectrum ----
if 1 in demos:
    d = json.loads((out / 'spectrum_raw.json').read_text())
    fig, ax = plt.subplots(figsize=(9, 4))
    fk = [f/1e3 for f in d['freq']]
    ax.plot(fk, d['amp'], lw=1.0, label='|FFT|')
    peaks = d.get('peaks', [])
    if peaks:
        ax.scatter([fk[p] for p in peaks], [d['amp'][p] for p in peaks],
                   color='red', s=50, zorder=5, label='peaks')
    ax.set_title('Demo A: Mixing  (receive 150 Hz x LO 200 Hz  ->  50 Hz + 350 Hz)')
    ax.set_xlabel('Frequency [kHz]'); ax.set_ylabel('Amplitude')
    ax.grid(alpha=0.3); ax.legend()
    fig.tight_layout()
    fig.savefig(str(out / 'demoA_spectrum_raw.png'), dpi=120)
    plt.close(fig)
    print('  saved: demoA_spectrum_raw.png')

# ---- Demo B: 2D FFT (Range-Doppler map) ----
if 2 in demos:
    d = json.loads((out / '2dfft.json').read_text())
    rng_m   = np.array(d['range_m'])
    vel_mps = np.array(d['velocity_mps'])
    rfft    = np.array(d['range_fft'])
    rdmap   = np.array(d['rdmap'])
    tgts    = d['targets']

    fig2, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 5))
    ax1.imshow(rfft, aspect='auto', origin='lower',
               extent=[rng_m[0], rng_m[-1], 0, rfft.shape[0]], cmap='viridis')
    for tgt in tgts:
        ax1.axvline(tgt['range_m'], color='red', lw=1.2, linestyle='--', alpha=0.8,
                    label=f"{tgt['name']} {tgt['range_m']:.0f}m")
    ax1.set_title('Step 1: Range FFT  [Chirp Index x Range]', fontsize=11)
    ax1.set_xlabel('Range [m]'); ax1.set_ylabel('Chirp Index')
    ax1.legend(fontsize=9, loc='upper right'); ax1.grid(alpha=0.2)

    vmax = float(np.percentile(rdmap, 99)) or 1.0
    ax2.imshow(rdmap, aspect='auto', origin='lower',
               extent=[rng_m[0], rng_m[-1], vel_mps[0], vel_mps[-1]],
               cmap='hot', vmin=0, vmax=vmax)
    for tgt in tgts:
        ax2.plot(tgt['range_m'], tgt['velocity_mps'], 'c+', ms=14, mew=2,
                 label=f"{tgt['name']} ({tgt['range_m']:.0f}m, {tgt['velocity_mps']:+.0f}m/s)")
    ax2.set_title('Step 2: Range-Doppler Map  [Velocity x Range]', fontsize=11)
    ax2.set_xlabel('Range [m]'); ax2.set_ylabel('Doppler Velocity [m/s]')
    ax2.axhline(0, color='white', lw=0.6, linestyle='--', alpha=0.5)
    ax2.legend(fontsize=9, loc='upper right'); ax2.grid(alpha=0.15)
    fig2.suptitle('Demo B: 2D FFT  same range 15m  |  Target-A +8m/s  vs  Target-B -5m/s', fontsize=12)
    fig2.tight_layout()
    fig2.savefig(str(out / 'demoB_rdmap.png'), dpi=130)
    plt.close(fig2)
    print('  saved: demoB_rdmap.png')

# ---- Demo C: Angle estimation (ULA phase-difference) ----
if 3 in demos:
    d = json.loads((out / 'angle.json').read_text())
    tgts    = d['targets']
    rng_m   = np.array(d['range_m'])
    rng_mag = np.array(d['range_mag'])
    spec1   = d['angle_spectrum_t1']
    spec2   = d['angle_spectrum_t2']

    fig3, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 5))

    ax1b = ax1.twinx()
    ax1.plot(rng_m, rng_mag, lw=1.5, color='steelblue', label='Range magnitude (RX0)')
    colors = ['tab:red', 'tab:green']
    for idx, tgt in enumerate(tgts):
        rm    = tgt['range_m']
        dphi  = tgt['phase_diff_deg']
        est   = tgt['azimuth_deg_est']
        truth = tgt['azimuth_deg_truth']
        ax1.axvline(rm, color=colors[idx], lw=1.5, linestyle='--', alpha=0.8)
        ax1b.scatter([rm], [dphi], color=colors[idx], s=80, zorder=6,
                     label=f"{tgt['name']}: Dphi={dphi:.1f}deg -> az={est:.1f}deg (truth={truth:.0f}deg)")
    ax1.set_xlabel('Range [m]'); ax1.set_ylabel('Magnitude', color='steelblue')
    ax1b.set_ylabel('Phase difference [deg]', color='dimgray')
    ax1.set_title('Range FFT Magnitude  +  Phase diff between RX0 and RX1', fontsize=10)
    ax1.legend(loc='upper left', fontsize=9)
    ax1b.legend(loc='upper right', fontsize=8)
    ax1.grid(alpha=0.3)

    az1 = np.array(spec1['azimuth_deg'])
    m1  = np.array(spec1['magnitude'])
    az2 = np.array(spec2['azimuth_deg'])
    m2  = np.array(spec2['magnitude'])
    if m1.max() > 0: m1 = m1 / m1.max()
    if m2.max() > 0: m2 = m2 / m2.max()
    ax2.plot(az1, m1, lw=2, color='tab:red',   label='T1: 10m  truth=45deg')
    ax2.plot(az2, m2, lw=2, color='tab:green', label='T2: 20m  truth=60deg', linestyle='--')
    for tgt in tgts:
        ax2.axvline(tgt['azimuth_deg_truth'], color='gray',   lw=1.0, linestyle=':',  alpha=0.8)
        ax2.axvline(tgt['azimuth_deg_est'],   color='orange', lw=1.5, linestyle='-', alpha=0.7)
    ax2.set_xlabel('Azimuth [deg]'); ax2.set_ylabel('Normalized Magnitude')
    ax2.set_title('Angle-FFT Spectrum  (gray=truth, orange=estimate)', fontsize=10)
    ax2.legend(fontsize=9); ax2.grid(alpha=0.3)

    d_m = d['d_m']; lam = d['lambda_m']
    fig3.suptitle(
        f"Demo C: Angle Estimation  1TX/2RX  d={d_m*1000:.3f}mm  lam={lam*1000:.3f}mm  d/lam={d['d_over_lambda']:.4f}",
        fontsize=11)
    fig3.tight_layout()
    fig3.savefig(str(out / 'demoC_angle.png'), dpi=130)
    plt.close(fig3)
    print('  saved: demoC_angle.png')

# ---- Demo D: Ray tracing ----
if 4 in demos:
    d = json.loads((out / 'scan.json').read_text())
    fig4, ax = plt.subplots(figsize=(9, 7))
    for w in d['scene']['walls']:
        ax.plot([w['p1'][0], w['p2'][0]], [w['p1'][1], w['p2'][1]], color='black', lw=2)
    for t in d['scene']['targets']:
        ax.add_patch(plt.Circle(t['center'], t['radius'], fill=True, alpha=0.4, color='tab:blue'))
        ax.text(t['center'][0], t['center'][1], t['name'], ha='center', va='center', fontsize=9)
    for pp in d['paths']:
        if len(pp) < 2: continue
        xs, ys = zip(*pp)
        ax.plot(xs, ys, color='tab:orange', lw=0.4, alpha=0.4)
    for det in d['detections']:
        last = det['path_points'][-1]
        ax.scatter([last[0]], [last[1]], color='red', s=12, zorder=5)
    rx, ry = d['scene']['radar_pos']
    ax.scatter([rx], [ry], color='black', marker='^', s=100, zorder=10, label='radar')
    ax.set_aspect('equal')
    n_det = len(d['detections']); n_tgt = len(d['scene']['targets'])
    ax.set_title(f'Demo D: 2D Ray Tracing  {n_tgt} targets / {n_det} detections')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.grid(alpha=0.3); ax.legend(loc='upper left')
    fig4.tight_layout()
    fig4.savefig(str(out / 'demoD_scan.png'), dpi=120)
    plt.close(fig4)
    print('  saved: demoD_scan.png')
'@

$vizDemos = if ($Demo.Count -eq 0) { '1,2,3,4' } else { ($Demo | Where-Object { $_ -le 4 } | Sort-Object) -join ',' }
if ($vizDemos -ne '') {
    python -c $vizScript $OutDir $vizDemos
}

# --- パイプライン結果の PNG + 動画 生成 ---
if (Should-RunDemo 5) {
    Write-Step 'パイプライン フレーム PNG を生成'
    $renderArgs = @('--in', $OutDir, '--out', $PlotDir)
    if ($Movie) { $renderArgs += '--movie' }

    Push-Location $SourceDir
    try {
        python $pyRender @renderArgs
    } finally {
        Pop-Location
    }
}

# ---------------------------------------------------------------------------
# ステップ 8: 結果サマリ & PNG を開く
# ---------------------------------------------------------------------------
Write-Header '完了 — 出力ファイル一覧'

$outputFiles = @()
if (Should-RunDemo 1) { $outputFiles += @{ Tag = 'デモ A'; Path = Join-Path $OutDir 'demoA_spectrum_raw.png';   Desc = '生 FFT スペクトル' } }
if (Should-RunDemo 2) { $outputFiles += @{ Tag = 'デモ B'; Path = Join-Path $OutDir 'demoB_rdmap.png';          Desc = '2次元FFT Range-Dopplerマップ' } }
if (Should-RunDemo 3) { $outputFiles += @{ Tag = 'デモ C'; Path = Join-Path $OutDir 'demoC_angle.png';          Desc = '角度推定 (ULA 位相差法)' } }
if (Should-RunDemo 4) { $outputFiles += @{ Tag = 'デモ D'; Path = Join-Path $OutDir 'demoD_scan.png';           Desc = '2D レイトレーシング' } }
if (Should-RunDemo 5) {
    $outputFiles += @{ Tag = 'デモ E'; Path = Join-Path $PlotDir 'frame_000.png'; Desc = 'パイプライン frame 000' }
    $outputFiles += @{ Tag = 'デモ E'; Path = Join-Path $PlotDir "frame_$('{0:D3}' -f ($PipelineFrames - 1)).png"; Desc = "パイプライン frame $($PipelineFrames - 1) (最終)" }
}
if ($Movie) {
    $outputFiles += @{ Tag = 'デモ E'; Path = Join-Path $PlotDir 'pipeline.mp4'; Desc = 'パイプライン動画 (MP4)' }
    $outputFiles += @{ Tag = 'デモ E'; Path = Join-Path $PlotDir 'pipeline.gif'; Desc = 'パイプライン動画 (GIF)' }
}

foreach ($f in $outputFiles) {
    $exists = Test-Path $f.Path
    $mark   = if ($exists) { '[OK]' } else { '[--]' }
    $color  = if ($exists) { 'Green' } else { 'DarkGray' }
    Write-Host ("  {0,-6} {1,-10} {2}" -f $mark, $f.Tag, $f.Path) -ForegroundColor $color
}

Write-Host ''
Write-Host '  全フレーム PNG: ' -NoNewline
Write-Host $PlotDir -ForegroundColor Cyan

if ($ShowPlots) {
    Write-Host ''
    Write-Step 'PNG を既定のビューアで開きます'
    foreach ($f in $outputFiles) {
        if ((Test-Path $f.Path) -and $f.Path.EndsWith('.png')) {
            Start-Process $f.Path
            Start-Sleep -Milliseconds 300
        }
    }
}

Write-Host ''
Write-Host '  デモ完了。' -ForegroundColor Green
