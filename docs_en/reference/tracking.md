# Reference: the `tracking` module

> A detailed description of every component of multi-target tracking.
> Reading [`intro/08-tracking.md`](../intro/08-tracking.md) to grasp the theory
> first makes it easier to understand the intent behind the design decisions
> here.

---

## Table of contents

1. [Module structure](#1-module-structure)
2. [Track — track state and lifecycle attributes](#2-track--track-state-and-lifecycle-attributes)
3. [KalmanCV — constant-velocity Kalman filter](#3-kalmancv--constant-velocity-kalman-filter)
4. [hungarian_assign — optimal assignment solver](#4-hungarian_assign--optimal-assignment-solver)
5. [TrackerConfig — tuning parameters](#5-trackerconfig--tuning-parameters)
6. [Tracker — the orchestrating tracker](#6-tracker--the-orchestrating-tracker)
7. [Relationship to ShapeTracker](#7-relationship-to-shapetracker)
8. [Numerical notes](#8-numerical-notes)
9. [Test coverage](#9-test-coverage)
10. [Parameter tuning guide](#10-parameter-tuning-guide)

---

## 1. Module structure

```
include/radarcore/tracking/
  track.hpp          ← TrackState / Track structs
  kalman.hpp         ← KalmanCV class (predict / update / Mahalanobis)
  hungarian.hpp      ← hungarian_assign function
  tracker.hpp        ← TrackerConfig / Tracker classes

src/tracking/
  kalman.cpp
  hungarian.cpp
  tracker.cpp
```

Dependencies:

```
Tracker
  ├── KalmanCV   (predict / update / mahalanobis_sq)
  ├── hungarian_assign
  └── Track      (state and lifecycle attributes read/written directly)
```

---

## 2. Track — track state and lifecycle attributes

Header: `include/radarcore/tracking/track.hpp`

### 2.1 The TrackState enum

```cpp
enum class TrackState {
    Tentative,   // Tentative: just initialized, awaiting confirmation
    Confirmed,   // Confirmed: promoted to a real object
    Coasted,     // Coasted: consecutive misses after confirmation
    Deleted,     // Deleted: awaiting removal by prune()
};
```

The meaning of each state and how it is handled internally:

| State | Meaning | `predict` | `associate_and_update` | `confirmed_tracks()` |
|------|------|-----------|------------------------|----------------------|
| Tentative | Tentative track, not yet confirmed | Runs | Participates | Not included |
| Confirmed | Confirmed | Runs | Participates | **Included** |
| Coasted | A confirmed track that missed an update | Runs | Participates | **Included** |
| Deleted | Marked for deletion | Skipped | Skipped (treated as `+∞`) | Not included |

> **Note**: Tentative tracks also participate in association.
> However, because they are not yet confirmed, they do not appear in
> `confirmed_tracks()`.

### 2.2 Track struct fields

```cpp
struct Track {
    std::uint64_t id;                  // Persistent track ID (monotonically increasing from 1)
    TrackState    state;               // Current lifecycle state
    double        last_update_time_s;  // Time of the last Kalman update() call [s]

    StateVec x;   // State vector [x, y, vx, vy] (4-dimensional)
    StateCov P;   // Error covariance matrix (4×4)

    int hits;          // Cumulative association count (initialized to 1 in init_track)
    int misses;        // Consecutive miss count (reset to 0 each time update() is called)
    int frames_alive;  // Total number of frames since spawn
};
```

#### Update rules for `hits` and `misses`

| Event | `hits` | `misses` |
|----------|--------|----------|
| `init_track` | Initialized to 1 | Initialized to 0 |
| `KalmanCV::update` succeeds | `++hits` | `misses = 0` |
| No association (miss) | Unchanged | `++misses` |

Because `hits` is cumulative and never decreases, even when a once-confirmed
track is re-associated after being Coasted, `hits` keeps increasing. M-of-N
confirmation uses only `hits >= M`, and `hits` is **never reset**.

#### Update rule for `frames_alive`

`++frames_alive` is executed every time `predict()` is called
(`tracker.cpp:55`). On the first frame, `spawn_new_tracks` sets
`frames_alive = 1`.

It is used to decide whether the M-of-N window has been exceeded:
the transition to Deleted occurs when
`frames_alive >= n_window_for_confirm && hits < min_hits_to_confirm`.

---

## 3. KalmanCV — constant-velocity Kalman filter

Header: `include/radarcore/tracking/kalman.hpp`
Implementation: `src/tracking/kalman.cpp`

### 3.1 Model definition

**State vector**:

$$
\mathbf{x} = \begin{bmatrix} x  \cr  y  \cr  v_x  \cr  v_y \end{bmatrix}
$$

**Measurement vector**:

$$
\mathbf{z} = \begin{bmatrix} x_\text{obs}  \cr  y_\text{obs} \end{bmatrix}
$$

**State equation**:

$$
\mathbf{x}_{k+1} = F(\Delta t)\thinspace \mathbf{x}_k + \mathbf{w}_k, \quad \mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, Q(\Delta t))
$$

**Measurement equation**:

$$
\mathbf{z}_k = H\thinspace \mathbf{x}_k + \mathbf{v}_k, \quad \mathbf{v}_k \sim \mathcal{N}(\mathbf{0}, R)
$$

### 3.2 `transition(dt)` — state transition matrix $`F`$

$$
F(\Delta t) = \begin{bmatrix} 1 & 0 & \Delta t & 0  \cr 0 & 1 & 0 & \Delta t  \cr 0 & 0 & 1 & 0  \cr 0 & 0 & 0 & 1 \end{bmatrix}
$$

This is the matrix form of integrating the constant-velocity model. The
relations $`x \leftarrow x + v_x \Delta t`$ and $`v_x \leftarrow v_x`$ appear in the
$`(1,3)`$ and $`(3,3)`$ elements.

Implementation (`kalman.cpp:40`):

```cpp
Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
F(0, 2) = dt;
F(1, 3) = dt;
```

### 3.3 `process_noise(dt)` — process noise matrix $`Q`$

Represents "the acceleration, deceleration, and turning that the
constant-velocity model cannot explain." Assuming independent white
acceleration noise $`\sigma_a`$ [m/s²] per axis,

$$
Q(\Delta t) = \sigma_a^2 \begin{bmatrix} \tfrac{\Delta t^4}{4} & 0 & \tfrac{\Delta t^3}{2} & 0  \cr [4pt] 0 & \tfrac{\Delta t^4}{4} & 0 & \tfrac{\Delta t^3}{2}  \cr [4pt] \tfrac{\Delta t^3}{2} & 0 & \Delta t^2 & 0  \cr [4pt] 0 & \tfrac{\Delta t^3}{2} & 0 & \Delta t^2 \end{bmatrix}
$$

**Derivation**: when continuous-time acceleration
$`a(\tau) \sim \mathcal{N}(0, \sigma_a^2)`$ acts over $`[0, \Delta t]`$, the changes
in position and velocity are

$$
\delta x = \int_0^{\Delta t} (\Delta t - \tau)\thinspace a(\tau)\thinspace d\tau, \quad \delta v = \int_0^{\Delta t} a(\tau)\thinspace d\tau
$$

Computing their variances and covariance:

$$
\mathrm{Var}[\delta x] = \sigma_a^2 \frac{\Delta t^4}{4}, \quad \mathrm{Var}[\delta v] = \sigma_a^2 \Delta t^2, \quad \mathrm{Cov}[\delta x, \delta v] = \sigma_a^2 \frac{\Delta t^3}{2}
$$

Because the $`x`$ and $`y`$ axes are independent, the structure is block-diagonal.

Implementation (`kalman.cpp:47`):

```cpp
const double sa2 = proc_std_ * proc_std_;
Q(0,0) = Q(1,1) = sa2 * dt4 / 4.0;
Q(2,2) = Q(3,3) = sa2 * dt2;
Q(0,2) = Q(2,0) = Q(1,3) = Q(3,1) = sa2 * dt3 / 2.0;
```

### 3.4 Measurement matrix $`H`$ and measurement noise $`R`$

$$
H = \begin{bmatrix} 1 & 0 & 0 & 0  \cr  0 & 1 & 0 & 0 \end{bmatrix}, \quad R = \sigma_r^2 I_2
$$

$`H`$ is the projection matrix that extracts only $`(x, y)`$ from the state. It is
not defined as a standalone function; it is cached as `H_matrix()` in an
anonymous namespace within `kalman.cpp`.

### 3.5 `init_track(t, z, t0)` — track initialization

Creates a Track from the first measurement $`\mathbf{z} = (x_0, y_0)^\top`$.

$$
\hat{\mathbf{x}}_0 = \begin{bmatrix} x_0  \cr  y_0  \cr  0  \cr  0 \end{bmatrix}
$$

$$
P_0 = \begin{bmatrix} \sigma_r^2 & 0 & 0 & 0  \cr 0 & \sigma_r^2 & 0 & 0  \cr 0 & 0 & 100 & 0  \cr 0 & 0 & 0 & 100 \end{bmatrix}
$$

Why the initial velocity uncertainty is set to $`100\ [\text{m/s}]^2`$ (standard
deviation 10 m/s): because a single frame's measurement gives no information
about velocity, a deliberately large value is set. As updates accumulate, the
Kalman gain quickly corrects the velocity components, converging to the correct
velocity within a few frames.

Implementation (`kalman.cpp:70`):

```cpp
t.P(2, 2) = 100.0;   // (10 m/s)^2
t.P(3, 3) = 100.0;
t.hits = 1;
t.misses = 0;
```

### 3.6 `predict(t, dt)` — prediction step

$$
\hat{\mathbf{x}}_{k|k-1} = F(\Delta t)\thinspace \hat{\mathbf{x}}_{k-1|k-1}
$$

$$
P_{k|k-1} = F(\Delta t)\thinspace P_{k-1|k-1}\thinspace F(\Delta t)^\top + Q(\Delta t)
$$

When `dt <= 0`, it does nothing (protection for the case where `last_time` is
unset on the first frame).

Implementation (`kalman.cpp:89`):

```cpp
const Eigen::Matrix4d F = transition(dt);
const Eigen::Matrix4d Q = process_noise(dt);
t.x = F * t.x;
t.P = F * t.P * F.transpose() + Q;
```

### 3.7 `innovation_covariance(t)` — innovation covariance $`S`$

$$
S = H\thinspace P_{k|k-1}\thinspace H^\top + R
$$

$`S`$ is a $`2 \times 2`$ matrix: the "projection of the prediction-error ellipse
into measurement space" plus the measurement noise. It is used by both
`mahalanobis_sq` and `update`. It is exposed as a separate method so that callers
can reuse it.

### 3.8 `mahalanobis_sq(t, z)` — squared Mahalanobis distance

$$
d^2 = \mathbf{y}^\top S^{-1} \mathbf{y}, \quad \mathbf{y} = \mathbf{z} - H\thinspace \hat{\mathbf{x}}_{k|k-1}
$$

**Implementation note**: rather than computing $`S^{-1}`$ directly, it uses
`S.ldlt().solve(y)` to obtain $`S^{-1}\mathbf{y}`$ in a numerically stable way
(`kalman.cpp:107`). Because $`S`$ is positive semi-definite, an LDLT decomposition
is appropriate.

### 3.9 `update(t, z, now)` — update step

$$
\mathbf{y} = \mathbf{z} - H\thinspace \hat{\mathbf{x}}_{k|k-1} \quad (\text{innovation})
$$

$$
S = H\thinspace P_{k|k-1}\thinspace H^\top + R \quad (\text{innovation covariance})
$$

$$
K = P_{k|k-1}\thinspace H^\top\thinspace S^{-1} \quad (\text{Kalman gain, } 4 \times 2)
$$

$$
\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + K\thinspace \mathbf{y}
$$

$$
P_{k|k} = (I_4 - K H)\thinspace P_{k|k-1}
$$

As side effects it executes `t.last_update_time_s = now`, `++t.hits`, and
`t.misses = 0`.

**Intuitive interpretation of the Kalman gain**:
- $`P_{k|k-1}`$ large (large prediction uncertainty) → $`K`$ large → **trust the measurement strongly**
- $`R`$ small (small measurement noise) → $`S`$ small → $`K`$ large → **trust the measurement strongly**
- $`\Delta t`$ large (long-horizon prediction) → $`P_{k|k-1}`$ grows via $`Q`$ → $`K`$ large

---

## 4. hungarian_assign — optimal assignment solver

Header: `include/radarcore/tracking/hungarian.hpp`
Implementation: `src/tracking/hungarian.cpp`

### 4.1 Input/output specification

```cpp
std::vector<int> hungarian_assign(
    std::span<const double> cost,  // row-major (n_rows × n_cols)
    int n_rows,                    // number of tracks
    int n_cols                     // number of detections
);
// Return: a vector of size n_rows. result[i] = the assigned column index.
//         -1 means row i is unassigned (only occurs when n_rows > n_cols).
```

### 4.2 The rectangular assignment problem

For $`m`$ tracks (rows) and $`n`$ detections (columns), it finds the one-to-one
correspondence that minimizes the total cost:

$$
\pi^{\ast} = \arg\min_{\pi} \sum_{i=1}^{m} C_{i,\pi(i)} \quad \text{s.t. } \pi \text{ is injective}
$$

- When $`m < n`$: all tracks are assigned ($`n - m`$ detections are left over)
- When $`m > n`$: at most $`n`$ tracks are assigned, and $`m - n`$ tracks get `-1`
- When $`m = n`$: all rows are assigned

### 4.3 The Jonker-Volgenant method (augmenting-path)

The implementation is a Jonker-Volgenant-style **augmenting-path** algorithm. It
maintains dual variables $`u_i`$ (for row $`i`$) and $`v_j`$ (for column $`j`$) and
searches for shortest augmenting paths using the slack matrix
$`a_{ij} - u_i - v_j`$. The time complexity is $`O(n^3)`$.

#### Squaring a rectangular matrix

When the numbers of rows and columns differ, the matrix is **padded to a square
matrix** of size $`n = \max(m, n')`$:

- $`m < n'`$ (tracks < detections): dummy rows are added at zero cost →
  the surplus detections are received "at no cost" and are actually returned as
  unassigned
- $`m > n'`$ (tracks > detections): dummy columns are added at cost `kBig` →
  the surplus tracks are forced to be assigned to dummy columns and are
  converted to `-1` in the result

(`hungarian.cpp:78`)

### 4.4 Forbidden edges and the big-M value

An element of `+inf` represents a **forbidden edge** (a pair outside the gate).
However, mixing $`\infty`$ directly into the dual-variable arithmetic is
numerically unstable, so `+inf` is converted to a finite big-M value:

```cpp
const double kBig = (max_finite + 1.0) * 1e6 + 1e6;
// max_finite: the largest finite value in the cost matrix
```

(`hungarian.cpp:57`)

In post-processing the assignment result, any assignment whose cost is at least
`kBig` is converted to `-1` (`hungarian.cpp:139`). This ensures that no
assignment is actually made on a forbidden edge.

---

## 5. TrackerConfig — tuning parameters

Header: `include/radarcore/tracking/tracker.hpp`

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

Measurement noise standard deviation [m]. Passed to `KalmanCV` to construct
$`R = \sigma_r^2 I_2`$.

- Larger: distrust the measurement and follow the prediction → smooth but slow to respond
- Smaller: trust the measurement strongly → responds quickly but picks up noise easily

The basic rule of thumb is to match it to the range accuracy of CFAR detection
(about half the range resolution).

### 5.2 `process_noise_std` ($`\sigma_a`$)

Process noise standard deviation [m/s²]. Passed to `KalmanCV` to construct
$`Q(\Delta t)`$.

- Larger: distrust the state transition and allow large acceleration variation → fast response
- Smaller: trust the constant-velocity model strongly → optimal for straight-driving vehicles but weak at turns

For pedestrian targets a larger value (5 m/s² or more) is recommended; for
highway vehicles a smaller value is recommended.

### 5.3 `gate_chi2`

The gate threshold on the squared Mahalanobis distance. Correspondence with the
cumulative probability of the chi-square distribution with 2 degrees of freedom:

| `gate_chi2` | Cumulative probability |
|-------------|---------|
| 4.61 | 90% |
| 5.99 | 95% |
| 9.21 | 99% (default) |
| 13.82 | 99.9% |

It has the meaning of "the probability that the true association passes the
gate." The default of 9.21 is a setting that "lets the physically correct pair
through with 99% probability."

- Larger: the gate widens, potentially increasing false associations
- Smaller: the gate narrows, potentially rejecting genuine detections too

### 5.4 `spawn_min_distance_m` ($`r_\text{spawn}`$)

Spawn-suppression radius [m]. If an unassigned detection is within this distance
of an existing non-deleted track, no new track is created.

**Purpose**: even when CFAR sidelobes generate multiple false detections around a
strong reflector, this prevents an unbounded number of duplicate tracks pointing
to the same object.

Setting it to `0.0` disables spawn suppression.

### 5.5 `min_hits_to_confirm` ($`M`$) and `n_window_for_confirm` ($`N`$)

Parameters of the M-of-N confirmation rule.

$$
\text{Tentative} \to \text{Confirmed} \thickspace \Leftrightarrow\thickspace  \text{hits} \ge M
$$

$$
\text{Tentative} \to \text{Deleted} \thickspace \Leftrightarrow\thickspace \text{frames\_alive} \ge N \thickspace \land\thickspace  \text{hits} < M
$$

| $`M`$ | $`N`$ | Meaning |
|-----|-----|------|
| 3 | 5 (default) | Confirmed on 3 hits within 5 frames |
| 1 | 1 | Immediate confirmation (for testing; increases false tracks) |
| 5 | 8 | Strict (fewer false confirmations but slower response) |

In high-clutter environments it is good to increase $`M`$ and increase $`N`$.

### 5.6 `max_misses_before_delete`

The upper limit on how many consecutive misses cause a confirmed track to be
deleted. It controls how many frames Coasting continues.

- Larger: more robust to occlusion and detection dropouts, but tracks of
  vanished objects linger
- Smaller: quickly deletes vanished objects, but tracks disappear easily on a
  temporary detection dropout

---

## 6. Tracker — the orchestrating tracker

Header: `include/radarcore/tracking/tracker.hpp`
Implementation: `src/tracking/tracker.cpp`

### 6.1 Complete definition of state transitions

```
New detection (unassigned, no spawn suppression)
        │
        ▼
   [Tentative]
   hits++  ← on each successful association
   frames_alive++ ← on each predict()
        │
        │ hits >= M
        ├──────────────────────────► [Confirmed]
        │                                  │
        │ frames_alive >= N && hits < M    │ misses > 0 (no association)
        └──────────────► [Deleted]         ▼
                                      [Coasted]
                                           │
                                           │ misses = 0 (re-association)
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

**On the first call** (`has_last_time_ == false`): since `dt` cannot be defined,
it only sets `last_time_s` and does not run the prediction.

### 6.3 `associate_and_update(measurements, now)`

**Step 1 — build the cost matrix**:

```
C[i][j] = mahalanobis_sq(track[i], z[j])  if d² <= gate_chi2
         = +inf                             otherwise
         (rows of tracks with state == Deleted are all +inf)
```

Number of rows = number of tracks ($`m`$), number of columns = number of
detections ($`n`$).

**Step 2 — Jonker-Volgenant (JV) assignment**:

```cpp
auto assignment = hungarian_assign(cost, n_tracks, n_meas);
```

**Step 3 — update or handle miss**:

```
for each track i:
    j = assignment[i]
    if j == -1 or cost[i][j] == +inf:
        ++track.misses                          // miss
    else:
        KalmanCV::update(track, z[j], now)      // update
        mark z[j] as used
```

For combinations where the cost matrix is `+inf`, the JV solver may return an
assignment after replacing them with big-M. For this reason the assignment
result is **re-checked against the cost**, and those that are `+inf` are treated
as misses (`tracker.cpp:109`).

**Return value**: the list of detection indices whose `meas_used` flag is not
set (candidates for new tracks).

### 6.4 `spawn_new_tracks(measurements, unassigned_idx, now)`

For each unassigned detection:

1. **Spawn-suppression check**: if the Euclidean distance to any non-deleted
   track is less than $`r_\text{spawn}`$, **skip**
2. Create a new `Track`, `id = next_id_++`, `state = Tentative`
3. Initialize with `KalmanCV::init_track`
4. Set `frames_alive = 1`
5. Push onto the `tracks_` vector

Spawn suppression targets **all non-deleted tracks**, including Tentative ones.
This means that even when multiple CFAR sidelobe detections arrive in the same
frame, the Tentative track spawned from the first one suppresses the rest
(`tracker.cpp:169`).

### 6.5 `prune()`

Evaluates each track's state, transitions it, and removes Deleted tracks.

```
for each track:
    if Tentative:
        hits >= M          → Confirmed
        frames_alive >= N  → Deleted  (M not reached)

    if Confirmed and misses > 0:
        → Coasted

    if Coasted:
        misses == 0        → Confirmed  (re-association)
        misses >= max_miss → Deleted

// erase Deleted tracks from the vector
tracks_.erase(remove_if(...Deleted...), tracks_.end())
```

**Confirmation decision for Tentative**: it may look as though the
`frames_alive >= N` check comes first, but the implementation evaluates
`hits >= M` first. That is, even when `frames_alive >= N`, if `hits >= M` the
track is promoted to Confirmed (`tracker.cpp:197`).

### 6.6 `step(measurements, now)`

A one-shot interface that calls the four steps in order:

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
// Copies and returns tracks whose state is Confirmed or Coasted
```

Why Coasted (currently extrapolating) is included: a track that is extrapolating
due to a temporary detection dropout is still being tracked as a "real object,"
so it must be passed downstream. In visualization, Coasted is distinguished with
a dashed rectangle (`tools-visualization.md`).

---

## 7. Relationship to ShapeTracker

`shape::ShapeTracker` directly reuses the parts of the `tracking` module.

| Function | `tracking::Tracker` | `shape::ShapeTracker` |
|------|---------------------|------------------------|
| Tracked target | Cartesian detection point $`(x,y)`$ | `OrientedBox` (rectangle) |
| Association cost | Mahalanobis distance $`d^2`$ | Centroid Euclidean distance $`d^2`$ |
| Gating | $`d^2 \le \chi^2_\text{gate}`$ | $`d \le 6.0\ \text{m}`$ (fixed) |
| Position/velocity | Estimated with `KalmanCV` | Uses `KalmanCV` directly |
| Size/angle | Not handled | Smoothed with EMA |
| State type | `TrackState` | `ObjectState` (mirror) |
| Lifecycle | `Tracker::prune` | Implemented directly inside `ShapeTracker::step` |

`ShapeTracker` holds a `Tracker` instance as its `motion_` member, but within
`step` it does not call `Tracker::step`; instead it calls
`KalmanCV::predict/update` and `hungarian_assign` **directly**. This is because
the EMA update of size and heading angle is done in the same loop as
association.

---

## 8. Numerical notes

### 8.1 $`S^{-1}\mathbf{y}`$ via LDLT decomposition

`mahalanobis_sq` uses `S.ldlt().solve(y)`. Although $`S`$ is theoretically
symmetric positive semi-definite, LDLT works stably even when it is not strictly
positive definite due to floating-point error. A direct call to `S.inverse()` is
not used.

On the other hand, the `update` implementation does use `S.inverse()`
(`kalman.cpp:115`). Because this is a small $`2 \times 2`$ matrix, computing the
inverse directly is numerically safe.

### 8.2 Computing the big-M value

```cpp
const double kBig = (max_finite + 1.0) * 1e6 + 1e6;
```

`max_finite` is the largest finite value in the input cost matrix. Doing it this
way makes big-M scale appropriately with the input, rather than being "some
multiple of the actual cost." Even when all elements are `+inf` (zero tracks or
zero detections), `max_finite = 0` yields `kBig = 1e6 + 1e6`, so it works
correctly.

### 8.3 The `dt <= 0` guard in `predict`

`KalmanCV::predict` returns immediately when `dt <= 0`. This prevents $`Q`$ from
becoming zero or $`P`$ from being corrupted even when duplicate identical
timestamps arrive from multiple sensors or ROS bag playback.

---

## 9. Test coverage

### `test_kalman.cpp`

| Test name | What it verifies |
|----------|---------|
| `InitTrackPlacesPositionAtMeasurement` | `init_track` places the state at the measurement position |
| `PredictAdvancesPositionByVelocity` | Prediction from a known velocity is accurate |
| `UpdatePullsStateTowardMeasurement` | The update pulls the state toward the measurement |
| `MahalanobisIsSmallForExpectedMeasurement` | The Mahalanobis distance of a nearby point is smaller than that of a far point |
| `ConvergesUnderNoiselessTrack` | Converges to the true velocity after 60 frames with noiseless measurements |

### `test_hungarian.cpp`

| Test name | What it verifies |
|----------|---------|
| `SquareIdentityCost` | Diagonal assignment for identity cost |
| `MinimisesTotalCost` | Minimum total cost (matches hand calculation) |
| `RectangularMoreColsThanRows` | Rectangular matrix with more columns (more detections) |
| `RectangularMoreRowsThanCols` | More rows (more tracks); surplus rows get `-1` |
| `ForbiddenEdgesRejected` | `+inf` edges are not used in the assignment |
| `EmptyInputs` | Boundary case of 0 rows / 0 columns |

### `test_tracker.cpp`

| Test name | What it verifies |
|----------|---------|
| `SingleTargetBecomesConfirmed` | A single object is confirmed and velocity estimation is accurate |
| `NoMeasurementsLeaveTracksEmpty` | With no detections there are zero confirmed tracks |
| `TwoTargetsAssociateCorrectly` | Two objects are tracked without being confused |
| `CoastsThenDeletesAfterMissBudget` | Deleted after N misses following confirmation |
| `NoisyMeasurementsStillTrackTrueVelocity` | Velocity still converges even with noisy measurements |
| `SpawnSuppressionKeepsSidelobesOut` | Only one track is confirmed despite duplicate sidelobe detections |

---

## 10. Parameter tuning guide

### Case: high clutter (false tracks occur frequently)

| Parameter | Direction | Reason |
|------------|------|------|
| `gate_chi2` | Smaller (e.g. 5.99) | Tighten the gate to reduce false associations |
| `min_hits_to_confirm` | Larger (e.g. 4–5) | Clutter rarely appears consecutively |
| `n_window_for_confirm` | Larger (e.g. 7–8) | Widen the confirmation window to extend the observation period |
| `spawn_min_distance_m` | Larger (e.g. 2.0) | Suppress duplicate spawns from sidelobes |

### Case: objects are frequently occluded

| Parameter | Direction | Reason |
|------------|------|------|
| `max_misses_before_delete` | Larger (e.g. 10) | Keep tracks alive via extrapolation during occlusion |
| `process_noise_std` | Larger | Lower trust in the motion model during occlusion |

### Case: velocity estimate is jittery

| Parameter | Direction | Reason |
|------------|------|------|
| `measurement_noise_std` | Larger | Lower the weight of the measurement to smooth the velocity estimate |
| `process_noise_std` | Smaller | Increase trust in the constant-velocity model |

### Case: initial velocity estimate converges slowly

The initial $`P_{22} = P_{33} = 100\ [\text{m/s}]^2`$ cannot be changed, but by
making `measurement_noise_std` smaller you can speed up the response to
measurements and thereby accelerate the convergence of the velocity estimate.

---

[← intro/08-tracking.md](../intro/08-tracking.md) · [↑ Table of contents](../README.md) · [architecture.md](architecture.md)
