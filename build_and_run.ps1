<#
.SYNOPSIS
    open-radar-sim — build / simulate / demo-display all-in-one script

.DESCRIPTION
    Builds and runs 6 exe files each with their own parameters, then visualizes the results.

    Demos to run:
      [A] radar_signal_cli   — raw FFT spectrum (mixing -> difference frequency + sum frequency)
      [B] radar_2dfft_cli    — 2D FFT (Range-Doppler map)
      [C] radar_angle_cli    — angle estimation (ULA phase-difference method)
      [D] radar_raytrace_cli — 2D ray tracing
      [E] radar_pipeline_cli — FMCW full pipeline (IQ synthesis -> FFT -> CFAR -> shape tracking)
      [F] radar_imaging_cli  — 4D imaging radar (MIMO -> azimuth + elevation -> 3D boxes)

.EXAMPLE
    # Build and run all demos with default settings, all the way to showing the graphs
    .\build_and_run.ps1

.EXAMPLE
    # Skip the build and re-run changing only the number of pipeline frames
    .\build_and_run.ps1 -SkipBuild -PipelineFrames 40

.EXAMPLE
    # Debug build, run with more rays, and open the PNGs automatically
    .\build_and_run.ps1 -BuildType Debug -RaytraceRays 361 -ShowPlots
#>

[CmdletBinding()]
param (
    # ---- Build ---------------------------------------------------------------
    [ValidateSet('Release','Debug')]
    [string]$BuildType    = 'Release',   # cmake build configuration
    [switch]$SkipBuild,                  # skip cmake (when already built)
    [switch]$CleanBuild,                 # delete build/ and do a clean build

    # ---- Demo selection -------------------------------------------------------
    [ValidateRange(1,6)]
    [int[]]$Demo = @(),                  # demo numbers to run (1=A, 2=B, 3=C, 4=D, 5=E, 6=F); when omitted, all demos

    # ---- Demo A : radar_signal_cli ---------------------------------------------
    [int]   $SignalWindow  = 4096,       # FFT window size (number of samples)
    [int]   $SignalSampleRateKHz = 1000, # sample rate [kHz]

    # ---- Demo B : radar_2dfft_cli --------------------------------------------
    [int]   $TwodNchirp  = 64,          # number of chirps
    [int]   $TwodNsample = 512,         # number of samples per chirp

    # ---- Demo C : radar_angle_cli (angle estimation) ------------------------------------
    # (no parameters — target/antenna settings are fixed inside main.cpp)

    # ---- Demo D : radar_raytrace_cli ------------------------------------------
    [double]$RaytraceFov   = 90.0,      # field of view [deg]
    [int]   $RaytraceRays  = 121,       # number of rays
    [int]   $RaytraceBounce = 1,        # maximum number of bounces

    # ---- Demo E : radar_pipeline_cli ------------------------------------------
    [int]   $PipelineFrames  = 100,     # number of simulation frames
    [double]$PipelineDt      = 0.1,     # frame interval [s]
    [int]   $PipelineNchirp  = 128,     # number of chirps per frame
    [int]   $PipelineNsample = 512,     # number of samples per chirp
    [int]   $PipelineNrx     = 4,       # number of receive channels
    [double]$PipelineNoise   = 1.0,     # IQ white-noise sigma (larger = more clutter)
    [double]$PipelineCfarThr = 2.2,     # CFAR threshold factor (larger = fewer detections, suppresses clutter)
    [int]   $PipelineSeed    = 1,       # random seed
    [switch]$PipelineSaveRdmap,         # also save the Range-Doppler map CSV

    # ---- Demo F : radar_imaging_cli -------------------------------------------
    [int]   $ImagingFrames = 20,        # number of simulation frames
    [ValidateSet('imaging','compact')]
    [string]$ImagingArray  = 'imaging', # 32x16 or 8x2 virtual array
    [ValidateSet('nls','esprit','fft')]
    [string]$ImagingMethod = 'nls',     # angle estimator

    # ---- Display -----------------------------------------------------------------
    [switch]$ShowPlots,                  # open the generated PNGs in the default viewer
    [switch]$Movie                       # combine the pipeline results into an MP4/GIF
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# ---------------------------------------------------------------------------
# Path definitions
# ---------------------------------------------------------------------------
# Directory layout of the generated artifacts (all under build/):
#
#   build/                                <- $BuildDir  (CMake generated-output root)
#   ├─ bin/<Release|Debug>/*.exe          <- $BinDir    the 6 CLI exe files built in step 1
#   │     radar_signal_cli / radar_2dfft_cli / radar_angle_cli /
#   │     radar_raytrace_cli / radar_pipeline_cli / radar_imaging_cli
#   └─ demo_outputs/                      <- $OutDir    root of all demo artifacts
#      ├─ spectrum_raw.json               Demo A: raw FFT spectrum (input data for visualization)
#      ├─ 2dfft.json                      Demo B: Range-Doppler data (same as above)
#      ├─ angle.json                      Demo C: angle-estimation data (same as above)
#      ├─ scan.json                       Demo D: ray-tracing data (same as above)
#      ├─ demoA_spectrum_raw.png          Demo A: raw FFT spectrum figure
#      ├─ demoB_rdmap.png                 Demo B: 2D FFT / Range-Doppler map figure
#      ├─ demoC_angle.png                 Demo C: angle estimation (ULA phase-difference method) figure
#      ├─ demoD_scan.png                  Demo D: 2D ray tracing figure
#      ├─ meta.json                       Demo E: chirp/array settings and frame list
#      ├─ frame_XXX_cloud.csv             Demo E: per-frame CFAR point cloud
#      ├─ frame_XXX_boxes.csv             Demo E: per-frame confirmed object rectangles
#      ├─ frame_XXX_rdmap.csv             Demo E: Range-Doppler map (only when -PipelineSaveRdmap is given)
#      ├─ imaging/                        <- $ImagingDir  Demo F: CSV, meta.json and plots/
#      └─ plots/                          <- $PlotDir   output destination for Demo E rendering / movies
#         ├─ frame_XXX.png                Demo E: per-frame figure (point cloud + rectangles + ID/size)
#         ├─ rdmap_XXX.png                Demo E: Range-Doppler image (when rdmap CSV exists)
#         ├─ pipeline.gif                 Demo E: all-frames concatenated animation (only when -Movie is given)
#         └─ pipeline.mp4                 Demo E: same as above in MP4 (when -Movie is given & ffmpeg is available)
#
# Notes:
#   - JSON/CSV are generated by each CLI exe; PNG/movies are generated by Python (matplotlib/render.py).
#   - Demo A-D PNGs are directly under $OutDir; Demo E PNGs/movies are under $PlotDir.
#   - When -CleanBuild is given, the entire $BuildDir is deleted, so all of the above artifacts are removed too.
$RepoRoot  = $PSScriptRoot
$BuildDir  = Join-Path $RepoRoot 'build'
$OutDir    = Join-Path $BuildDir 'demo_outputs'   # JSON/CSV for Demos A-E and PNGs for Demos A-D
$PlotDir   = Join-Path $OutDir 'plots'            # Demo E frame PNGs / movies
$ImagingDir = Join-Path $OutDir 'imaging'         # Demo F CSV / PNG / movie

# When -SkipBuild is set, auto-detect the existing build folder (Release, then Debug)
function Resolve-BinDir([string]$BuildType, [bool]$SkipBuild) {
    $explicit = Join-Path $BuildDir "bin\$BuildType"
    if (-not $SkipBuild) { return $explicit }   # when building, follow the specified configuration

    if (Test-Path (Join-Path $explicit 'radar_signal_cli.exe')) { return $explicit }

    foreach ($fallback in @('Release','Debug')) {
        $dir = Join-Path $BuildDir "bin\$fallback"
        if (Test-Path (Join-Path $dir 'radar_signal_cli.exe')) {
            Write-Host "  [info] $BuildType exe not found, using $fallback instead" -ForegroundColor DarkYellow
            return $dir
        }
    }
    return $explicit   # even if not found, leave it to the subsequent error
}

$BinDir    = Resolve-BinDir $BuildType $SkipBuild.IsPresent
$ExeSignal   = Join-Path $BinDir 'radar_signal_cli.exe'
$Exe2dFFT    = Join-Path $BinDir 'radar_2dfft_cli.exe'
$ExeAngle    = Join-Path $BinDir 'radar_angle_cli.exe'
$ExeRaytrace = Join-Path $BinDir 'radar_raytrace_cli.exe'
$ExePipeline = Join-Path $BinDir 'radar_pipeline_cli.exe'
$ExeImaging  = Join-Path $BinDir 'radar_imaging_cli.exe'

# ---------------------------------------------------------------------------
# Helper functions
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
        throw "$Exe failed with exit code $LASTEXITCODE."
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
# Step 0: Clean build (when requested)
# ---------------------------------------------------------------------------
if ($CleanBuild -and (Test-Path $BuildDir)) {
    Write-Header 'Clean build: deleting build/'
    Remove-Item -Recurse -Force $BuildDir
    Write-Host "  Deletion complete: $BuildDir"
}

# ---------------------------------------------------------------------------
# Step 1: CMake build
# ---------------------------------------------------------------------------
if (-not $SkipBuild) {
    Write-Header "Step 1: CMake build ($BuildType)"

    Push-Location $RepoRoot
    try {
        if (-not (Test-Path $BuildDir)) {
            Write-Step 'cmake configure'
            cmake -B build `
                  -DCMAKE_BUILD_TYPE=$BuildType `
                  -DRADARCORE_BUILD_APPS=ON `
                  -DRADARCORE_BUILD_TESTS=OFF `
                  -DRADARCORE_BUILD_C_API=OFF
        } else {
            Write-Step 'cmake configure (reusing existing build/)'
            cmake -B build -DCMAKE_BUILD_TYPE=$BuildType
        }

        Write-Step 'cmake --build'
        cmake --build build --config $BuildType -j
    } finally {
        Pop-Location
    }

    # Verify the exe files exist
    foreach ($exe in @($ExeSignal, $Exe2dFFT, $ExeAngle, $ExeRaytrace, $ExePipeline, $ExeImaging)) {
        if (-not (Test-Path $exe)) {
            throw "exe not found after build: $exe"
        }
    }
    Write-Host '  Build complete' -ForegroundColor Green
} else {
    Write-Host '  -SkipBuild was specified, skipping the build' -ForegroundColor DarkGray
    foreach ($exe in @($ExeSignal, $Exe2dFFT, $ExeAngle, $ExeRaytrace, $ExePipeline, $ExeImaging)) {
        if (-not (Test-Path $exe)) {
            throw "exe not found (please build first): $exe"
        }
    }
}

# Create output directories
New-Item -ItemType Directory -Force -Path $OutDir  | Out-Null
New-Item -ItemType Directory -Force -Path $PlotDir | Out-Null

# ---------------------------------------------------------------------------
# Step 2: Demo A — radar_signal_cli (raw FFT spectrum)
# ---------------------------------------------------------------------------
if (Should-RunDemo 1) {
Write-Header 'Step 2 [Demo A] radar_signal_cli — IQ mixing (difference frequency / sum frequency)'
Write-Host "  Receive signal : 150 Hz  |  LO (mixer): 200 Hz"
Write-Host "  Expected peaks : |200-150|=50 Hz  /  200+150=350 Hz"
Write-Host "  Sample rate: 2 kHz (period=0.0005 s)  window: $SignalWindow samples"

$sigRawJson = Join-Path $OutDir 'spectrum_raw.json'

# Text output (console check)
Invoke-Exe $ExeSignal @('--sig', 150, '--base', 200, '--period', 0.0005, '--window', $SignalWindow)

# JSON output (for visualization)
Write-Step "Saving JSON -> $sigRawJson"
& $ExeSignal --sig 150 --base 200 --period 0.0005 --window $SignalWindow `
    --json | Out-File -Encoding utf8 $sigRawJson
} # /Demo A

# ---------------------------------------------------------------------------
# Step 3: Demo B — radar_2dfft_cli (2D FFT / Range-Doppler map)
# ---------------------------------------------------------------------------
if (Should-RunDemo 2) {
Write-Header 'Step 3 [Demo B] radar_2dfft_cli — 2D FFT (Range-Doppler map)'
Write-Host "  77 GHz / BW=1 GHz / 64 chirps x 512 samples"
Write-Host "  Target-A: 15 m  +8 m/s (approaching)  |  Target-B: 15 m  -5 m/s (receding)  <- same range!"

$twodJson = Join-Path $OutDir '2dfft.json'

Invoke-Exe $Exe2dFFT @('--nchirp', $TwodNchirp, '--nsample', $TwodNsample)

Write-Step "Saving JSON -> $twodJson"
& $Exe2dFFT --nchirp $TwodNchirp --nsample $TwodNsample `
    --json | Out-File -Encoding utf8 $twodJson
} # /Demo B

# ---------------------------------------------------------------------------
# Step 4: Demo C — radar_angle_cli (angle estimation: ULA phase-difference method)
# ---------------------------------------------------------------------------
if (Should-RunDemo 3) {
Write-Header 'Step 4 [Demo C] radar_angle_cli — angle estimation (ULA phase-difference method)'
Write-Host "  77 GHz  1TX / 2RX  d=0.000625 m  (d/lambda=0.1604)"
Write-Host "  Target-1: 10 m  45 deg  |  Target-2: 20 m  60 deg"

$angleJson = Join-Path $OutDir 'angle.json'

Invoke-Exe $ExeAngle @()

Write-Step "Saving JSON -> $angleJson"
& $ExeAngle --json | Out-File -Encoding utf8 $angleJson
} # /Demo C

# ---------------------------------------------------------------------------
# Step 5: Demo D — radar_raytrace_cli (2D ray tracing)
# ---------------------------------------------------------------------------
if (Should-RunDemo 4) {
Write-Header 'Step 5 [Demo D] radar_raytrace_cli — 2D ray tracing'
Write-Host "  FOV     : $RaytraceFov deg"
Write-Host "  Rays    : $RaytraceRays"
Write-Host "  Bounces : $RaytraceBounce"

$scanJson = Join-Path $OutDir 'scan.json'

Invoke-Exe $ExeRaytrace @('--fov', $RaytraceFov, '--rays', $RaytraceRays, '--bounce', $RaytraceBounce)

Write-Step "Saving JSON -> $scanJson"
& $ExeRaytrace --fov $RaytraceFov --rays $RaytraceRays --bounce $RaytraceBounce `
    --json | Out-File -Encoding utf8 $scanJson
} # /Demo D

# ---------------------------------------------------------------------------
# Step 6: Demo E — radar_pipeline_cli (FMCW full pipeline)
# ---------------------------------------------------------------------------
if (Should-RunDemo 5) {
Write-Header 'Step 6 [Demo E] radar_pipeline_cli — FMCW full pipeline'
Write-Host "  Frames    : $PipelineFrames  dt=$PipelineDt s"
Write-Host "  Chirps    : $PipelineNchirp chirps x $PipelineNsample samples  Nrx=$PipelineNrx"
Write-Host "  Noise sigma: $PipelineNoise  CFAR threshold: $PipelineCfarThr"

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

Push-Location $RepoRoot
try {
    Invoke-Exe $ExePipeline $pipeArgs
} finally {
    Pop-Location
}
} # /Demo E

# ---------------------------------------------------------------------------
# Demo F — radar_imaging_cli (4D imaging radar)
# ---------------------------------------------------------------------------
if (Should-RunDemo 6) {
Write-Header 'Step 6b [Demo F] radar_imaging_cli — 4D imaging radar'
Invoke-Exe $ExeImaging @(
    '--frames', $ImagingFrames,
    '--array',  $ImagingArray,
    '--method', $ImagingMethod,
    '--out',    $ImagingDir
)
} # /Demo F

# ---------------------------------------------------------------------------
# Step 7: Python visualization
# ---------------------------------------------------------------------------
Write-Header 'Step 7: Python visualization'

$pyRender = Join-Path $RepoRoot 'tools\viz\render.py'

# --- Generate signal / ray-tracing PNGs (non-interactive) ---
Write-Step 'Generating signal / ray-tracing PNGs'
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

# --- Generate pipeline-result PNGs + movie ---
if (Should-RunDemo 5) {
    Write-Step 'Generating pipeline frame PNGs'
    $renderArgs = @('--in', $OutDir, '--out', $PlotDir)
    if ($Movie) { $renderArgs += '--movie' }

    Push-Location $RepoRoot
    try {
        python $pyRender @renderArgs
    } finally {
        Pop-Location
    }
}

if (Should-RunDemo 6) {
    Write-Step 'Generating imaging radar PNGs'
    $imagingArgs = @('--in', $ImagingDir)
    if ($Movie) { $imagingArgs += '--movie' }
    python (Join-Path $RepoRoot 'tools\viz\render_3d.py') @imagingArgs
}

# ---------------------------------------------------------------------------
# Step 8: Result summary & open PNGs
# ---------------------------------------------------------------------------
Write-Header 'Done — output file list'

$outputFiles = @()
if (Should-RunDemo 1) { $outputFiles += @{ Tag = 'Demo A'; Path = Join-Path $OutDir 'demoA_spectrum_raw.png';   Desc = 'raw FFT spectrum' } }
if (Should-RunDemo 2) { $outputFiles += @{ Tag = 'Demo B'; Path = Join-Path $OutDir 'demoB_rdmap.png';          Desc = '2D FFT Range-Doppler map' } }
if (Should-RunDemo 3) { $outputFiles += @{ Tag = 'Demo C'; Path = Join-Path $OutDir 'demoC_angle.png';          Desc = 'angle estimation (ULA phase-difference method)' } }
if (Should-RunDemo 4) { $outputFiles += @{ Tag = 'Demo D'; Path = Join-Path $OutDir 'demoD_scan.png';           Desc = '2D ray tracing' } }
if (Should-RunDemo 5) {
    $outputFiles += @{ Tag = 'Demo E'; Path = Join-Path $PlotDir 'frame_000.png'; Desc = 'pipeline frame 000' }
    $outputFiles += @{ Tag = 'Demo E'; Path = Join-Path $PlotDir "frame_$('{0:D3}' -f ($PipelineFrames - 1)).png"; Desc = "pipeline frame $($PipelineFrames - 1) (final)" }
}
if (Should-RunDemo 6) {
    $outputFiles += @{ Tag = 'Demo F'; Path = Join-Path $ImagingDir "plots\frame_$('{0:D3}' -f ($ImagingFrames - 1)).png"; Desc = '4D imaging radar (final frame)' }
    if ($Movie) { $outputFiles += @{ Tag = 'Demo F'; Path = Join-Path $ImagingDir 'plots\imaging.gif'; Desc = '4D imaging radar movie (GIF)' } }
}
if ($Movie) {
    $outputFiles += @{ Tag = 'Demo E'; Path = Join-Path $PlotDir 'pipeline.mp4'; Desc = 'pipeline movie (MP4)' }
    $outputFiles += @{ Tag = 'Demo E'; Path = Join-Path $PlotDir 'pipeline.gif'; Desc = 'pipeline movie (GIF)' }
}

foreach ($f in $outputFiles) {
    $exists = Test-Path $f.Path
    $mark   = if ($exists) { '[OK]' } else { '[--]' }
    $color  = if ($exists) { 'Green' } else { 'DarkGray' }
    Write-Host ("  {0,-6} {1,-10} {2}" -f $mark, $f.Tag, $f.Path) -ForegroundColor $color
}

Write-Host ''
Write-Host '  All frame PNGs: ' -NoNewline
Write-Host $PlotDir -ForegroundColor Cyan

if ($ShowPlots) {
    Write-Host ''
    Write-Step 'Opening PNGs in the default viewer'
    foreach ($f in $outputFiles) {
        if ((Test-Path $f.Path) -and $f.Path.EndsWith('.png')) {
            Start-Process $f.Path
            Start-Sleep -Milliseconds 300
        }
    }
}

Write-Host ''
Write-Host '  Demos complete.' -ForegroundColor Green
