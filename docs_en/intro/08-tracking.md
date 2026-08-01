# 8. Multi-Target Tracking — Kalman Filtering and Data Association

> Tracking is what stitches the "sparse point cloud" produced by CFAR detection into
> per-object trajectories that persist across time. This chapter explains the theory of
> the constant-velocity Kalman filter, Mahalanobis-distance gating, GNN data association
> via the Jonker-Volgenant method, and track lifecycle management, mapping each idea onto
> the code that implements it.

---

## 8.1 Why Tracking Is Needed

Because CFAR detection runs independently on each frame, the output of a single frame is
a mixture of

- detections that correspond to genuine object reflections,
- noise misfires (clutter), and
- duplicate detections caused by CFAR sidelobes.

Across neighboring frames, moreover, the detection of the same object may appear at a
slightly shifted position, or may disappear for a single frame.

The tracking module manages this "continuity of detections" and is responsible for

- assigning each object a **persistent ID**,
- estimating not just position but also **velocity**,
- **extrapolating the state** to continue a track even when detection drops out
  temporarily, and
- rejecting clutter and duplicates as **unassociated**.

The figure below shows how information is progressively consolidated, from the raw scene
(Vehicle trajectory) through **Detection → Tracking → Object**. The attributes handled at
each stage are annotated as well.

![Overall flow of the tracker algorithm](assets/tracker-algorithm-flow.png)

> Figure 8-1: The big picture of the tracker algorithm.
> **Detection** (per-detection attributes: Range, Doppler velocity, Angle, and reflection
> strength RCS) is associated over time into **Tracking** (trajectory and velocity vector),
> and finally consolidated into a list of **Object**s (X,Y coordinates, X,Y velocity,
> Heading angle, and object size). The example assumes rear/side blind-spot detection.

In this repository, Detection is handled by `processing` (CFAR and Angle FFT), Tracking by
`tracking::Tracker`, and consolidation into Objects (boxes with orientation and size) by
`shape::ShapeTracker`. This chapter focuses on the core `tracking::Tracker` (point
tracking).

---

## 8.2 Constant-Velocity Kalman Filter

### 8.2.1 State Vector and Motion Model

The state of a single track is expressed as a 4-dimensional vector

$$
\mathbf{x} = \begin{bmatrix} x  \cr  y  \cr  v_x  \cr  v_y \end{bmatrix}
$$

Here $`x, y`$ are 2D Cartesian coordinates [m] and $`v_x, v_y`$ are velocities [m/s].

In the Constant Velocity (CV) model, the object is assumed to move over a time interval
$`\Delta t`$ as

$$
x_{k+1} = x_k + v_x \cdot \Delta t, \quad y_{k+1} = y_k + v_y \cdot \Delta t, \quad v_{x,k+1} = v_{x,k}, \quad v_{y,k+1} = v_{y,k}
$$

In matrix form,

$$
\mathbf{x}_{k+1} = F(\Delta t)\thinspace \mathbf{x}_k + \mathbf{w}_k
$$

where the **state transition matrix** $`F`$ is

$$
F(\Delta t) = \begin{bmatrix} 1 & 0 & \Delta t & 0  \cr 0 & 1 & 0 & \Delta t  \cr 0 & 0 & 1 & 0  \cr 0 & 0 & 0 & 1 \end{bmatrix}
$$

The process noise $`\mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, Q)`$ models the discrepancy
between the actual motion and the constant-velocity assumption (acceleration,
deceleration, turning).

> **Correspondence to real hardware**: For straight-line scenes, this repository
> simplifies to **CV (constant velocity, 4-dimensional)**. A "Constant Acceleration (CA)"
> model would need to carry acceleration in the state, making it a **6-dimensional** state
> $`[x, y, v_x, v_y, a_x, a_y]`$ (note that a 4-dimensional state is CV, not CA). Production
> automotive trackers (for example, TI GTrack's 2D tracker) are typically CA / 6-state.

### 8.2.2 Process Noise Matrix Q

We adopt a model of "independent white acceleration noise on each axis." Let the
continuous-time standard deviation of the acceleration be $`\sigma_a`$ [m/s²]. Then the
discrete-time process noise matrix is

$$
Q(\Delta t) = \sigma_a^2 {\def\arraystretch{1.5}\begin{bmatrix} \dfrac{\Delta t^4}{4} & 0 & \dfrac{\Delta t^3}{2} & 0  \cr 0 & \dfrac{\Delta t^4}{4} & 0 & \dfrac{\Delta t^3}{2}  \cr \dfrac{\Delta t^3}{2} & 0 & \Delta t^2 & 0  \cr 0 & \dfrac{\Delta t^3}{2} & 0 & \Delta t^2 \end{bmatrix}}
$$

> **Outline of the derivation**: When an acceleration $`a(t) \sim \mathcal{N}(0, \sigma_a^2)`$
> acts over $`[0, \Delta t]`$, the position error is
> $`\int_0^{\Delta t}(\Delta t - \tau)\thinspace a(\tau)\thinspace d\tau`$ and the velocity error is
> $`\int_0^{\Delta t} a(\tau)\thinspace d\tau`$. Computing the variances and covariance of these two
> yields the structure above.

The larger $`\sigma_a`$, the larger $`Q`$, and the more the filter **trusts the measurement**
(reacting quickly). The smaller it is, the more the filter **trusts the prediction**
(becoming smoother).

Implementation (`kalman.cpp:47`):

```cpp
Q(0,0) = dt4/4;  Q(1,1) = dt4/4;
Q(2,2) = dt2;    Q(3,3) = dt2;
Q(0,2) = Q(2,0) = dt3/2;
Q(1,3) = Q(3,1) = dt3/2;
return sa2 * Q;
```

### 8.2.3 Measurement Model

This repository's tracker receives, as its measurements, the **Cartesian point cloud
$`(x, y)`$** output by the detection and clustering stages upstream:

$$
\mathbf{z}_k = H\thinspace \mathbf{x}_k + \mathbf{v}_k, \quad \mathbf{v}_k \sim \mathcal{N}(\mathbf{0}, R)
$$

The **measurement matrix** $`H`$ is the $`2\times4`$ matrix that extracts only position from
the state:

$$
H = \begin{bmatrix} 1 & 0 & 0 & 0  \cr 0 & 1 & 0 & 0 \end{bmatrix}
$$

The **measurement noise covariance** $`R`$, parameterized by the positional measurement
accuracy $`\sigma_r`$ [m], is

$$
R = \sigma_r^2 \thinspace  I_2
$$

Because the relationship between the measurement $`\mathbf{z} = (x, y)`$ and the state
$`\mathbf{x}`$ is **linear** (with $`H`$ a constant matrix), this repository can perform the
update with a **linear Kalman filter** (`KalmanCV`).

> **Correspondence to real hardware**: What a radar physically observes is **polar
> coordinates** $`(R, \theta, \dot r)`$ = range, azimuth, and radial velocity, and the
> measurement function $`h(\cdot)`$ that ties these to the Cartesian state is **nonlinear**.
> Real hardware therefore uses an **Extended Kalman Filter (EKF)**, which linearizes $`h`$
> about an operating point (the Jacobian $`H`$) before updating. This repository simplifies
> things by treating the detections as **already converted to a Cartesian point cloud**
> upstream, which linearizes the measurement map and lets a linear KF suffice instead of an
> EKF (if the measurements are Cartesian from the start, no EKF is needed).

### 8.2.4 Correspondence to Real Hardware (reference) — The DPU Pipeline and the EKF Group Tracker

On real hardware (automotive BSD/LCA/RCTA and the like), the tracker is positioned as one
stage of the **DPU pipeline** shown below.

![The DPU pipeline: Radar front-end → Detection DPU → Tracker DPU → Warning algorithm](assets/tracker-pipeline-position.png)

> Figure 8-2: The processing pipeline of real hardware. The point cloud output by the
> **Detection DPU** (Range/Doppler/Angle FFT → CFAR → clustering) is associated over time
> by the **Tracker DPU**, and the **Warning algorithm** (BSD/LCA/RCTA) decides on alerts.

Compared with this repository's linear CV Kalman filter, a production **group tracker (for
example, TI GTrack)** differs in the following ways (see also the notes in §8.2.1 and
§8.2.3):

- **Input is polar** $`\mathbf{z} = [R,\ \theta,\ \dot r]`$ (range, azimuth, radial velocity)
  plus SNR/RCS, and **output is Cartesian** (X,Y coordinates, velocity vector, heading,
  object size, persistent ID)
- **The motion model is CA (constant acceleration, 6-state)**
  $`\mathbf{x}=[x,y,v_x,v_y,a_x,a_y]`$
- Because the measurement is nonlinear, it uses an **EKF**: it cycles through prediction
  (extrapolating with CA) and update (innovation = measurement residual, with the
  measurement function $`h(\cdot)`$ linearized by the Jacobian at the operating point)
- **Group tracker**: it treats the multiple reflection points from a single object as one
  group (cluster) and tracks the 2D motion over time. It also estimates the spread
  (dispersion) of the group
- For prediction accuracy, it uses the **ego-vehicle speed and yaw rate** as vehicle input
  signals

> This repository is an educational implementation that simplifies all of this to a
> **linear KF + CV (4-state) + Cartesian measurement**. EKF, CA, polar measurements, and
> group dispersion are not implemented (a linear KF suffices because the detections are
> treated as already converted to a Cartesian point cloud upstream).

---

## 8.3 The Kalman Filter Cycle

Each frame repeats a two-stage cycle.

```
  frame k-1                   frame k
  ┌──────────────┐            ┌──────────────┐
  │  x̂_{k-1|k-1} │  predict   │  x̂_{k|k-1}   │
  │  P_{k-1|k-1} │ ──────────►│  P_{k|k-1}   │
  └──────────────┘            └──────┬───────┘
                                     │  meas. z_k
                                     ▼
                              ┌──────────────┐
                              │  x̂_{k|k}     │
                              │  P_{k|k}     │
                              └──────────────┘
```

### 8.3.1 Predict Step

$$
\hat{\mathbf{x}}_{k|k-1} = F(\Delta t)\thinspace \hat{\mathbf{x}}_{k-1|k-1}
$$

$$
P_{k|k-1} = F(\Delta t)\thinspace P_{k-1|k-1}\thinspace F(\Delta t)^\top + Q(\Delta t)
$$

Implementation (`kalman.cpp:89`):

```cpp
t.x = F * t.x;
t.P = F * t.P * F.transpose() + Q;
```

### 8.3.2 Update Step

When a new measurement $`\mathbf{z}_k`$ becomes available, the update proceeds in the
following order.

**Innovation (residual)**:

$$
\mathbf{y} = \mathbf{z}_k - H\thinspace \hat{\mathbf{x}}_{k|k-1}
$$

**Innovation covariance**:

$$
S = H\thinspace P_{k|k-1}\thinspace H^\top + R
$$

**Kalman gain**:

$$
K = P_{k|k-1}\thinspace H^\top\thinspace S^{-1}
$$

**State update**:

$$
\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + K\thinspace \mathbf{y}
$$

**Covariance update**:

$$
P_{k|k} = (I - K H)\thinspace P_{k|k-1}
$$

The Kalman gain $`K`$ acts as a weighting that says "trust the measurement more the larger
the prediction uncertainty $`P_{k|k-1}`$ is, and the smaller the measurement noise $`R`$ is."

Implementation (`kalman.cpp:110`):

```cpp
const Eigen::Vector2d y = z - H * t.x;
const Eigen::Matrix2d S = H * t.P * H.transpose() + R;
const Eigen::Matrix<double, 4, 2> K = t.P * H.transpose() * S.inverse();
t.x = t.x + K * y;
t.P = (I - K * H) * t.P;
```

### 8.3.3 Initialization

When creating a track from the first measurement $`\mathbf{z}_0 = (x_0, y_0)`$:

$$
\hat{\mathbf{x}}_0 = \begin{bmatrix} x_0  \cr  y_0  \cr  0  \cr  0 \end{bmatrix}, \quad P_0 = \begin{bmatrix} \sigma_r^2 & 0 & 0 & 0  \cr 0 & \sigma_r^2 & 0 & 0  \cr 0 & 0 & \sigma_{v,\text{init}}^2 & 0  \cr 0 & 0 & 0 & \sigma_{v,\text{init}}^2 \end{bmatrix}
$$

The initial positional uncertainty is set to the measurement accuracy $`\sigma_r`$ itself,
and the initial velocity uncertainty to a large value
($`\sigma_{v,\text{init}} = 10`$ m/s). This is because a single measurement cannot tell us
the velocity.

---

## 8.4 Data Association

When a frame contains multiple detections and multiple tracks, the problem of deciding
"which detection corresponds to which track" is **data association**.

### 8.4.1 Mahalanobis Distance and Gating

By using the **Mahalanobis distance** rather than the Euclidean distance, the association
can account for the track's positional uncertainty ellipse.

The squared Mahalanobis distance between a predicted track and a candidate detection
$`\mathbf{z}`$ is

$$
d^2(\mathbf{z}) = \mathbf{y}^\top S^{-1} \mathbf{y}, \quad \mathbf{y} = \mathbf{z} - H\thinspace \hat{\mathbf{x}}_{k|k-1}
$$

where $`S = H P_{k|k-1} H^\top + R`$ is the innovation covariance.

**Gating**: a detection with $`d^2 > \chi^2_\text{gate}`$ cannot be associated with that
track. The default value in this implementation is

$$
\chi^2_\text{gate} = 9.21
$$

which is the 99th percentile of the chi-squared distribution with 2 degrees of freedom.
In other words, it means "the probability that the true association passes the gate is
99%."

```
        predicted position
              ○     <- track's predicted position
           ┌──┴───┐
         ┌─┤ ellipse ├─┐
         │ │  gate    │ │
         │ └──────────┘ │
     ×   │      ●      │     ×
 (reject)│  (associate)│  (reject)
         └─────────────┘
```

### 8.4.2 Global Nearest Neighbour (GNN) Assignment via the Jonker-Volgenant Method

The combinations of gate-passing detections and tracks are expressed as a **cost matrix**.
Taking rows as tracks and columns as detections, the entries are the squared Mahalanobis
distance $`d^2`$, with out-of-gate combinations set to $`+\infty`$:

$$
C_{ij} = \begin{cases} d^2(\mathbf{z}_j;\thinspace \text{track}_i) & \text{if } d^2 \le \chi^2_\text{gate}  \cr +\infty & \text{otherwise} \end{cases}
$$

For this cost matrix, the **Jonker-Volgenant (JV) method** finds, in polynomial time, the
**one-to-one assignment that minimizes the total cost**. This is GNN (Global Nearest
Neighbour) data association.

> **A note on naming**: the methods that solve the linear assignment problem (LAP)
> **optimally** include the **Hungarian method (Kuhn-Munkres)** and the **Jonker-Volgenant
> method (JV, a shortest-path / auction-style method)**, and **these are different
> algorithms** (JV is generally faster). This repository's assignment solver
> (`hungarian_assign` / `hungarian.cpp`) is implemented as a **JV-style augmenting-path
> method** (see §4.3 of [reference/tracking.md](../reference/tracking.md)). The function is
> named `hungarian` for historical reasons, but under the hood it is JV.

$$
\text{find } \pi^{\ast} = \arg\min_{\pi} \sum_i C_{i,\pi(i)} \quad \text{s.t. } \pi \text{ is one-to-one}
$$

Unlike local nearest neighbour (where each track independently takes its closest
detection), GNN guarantees that "a nearby detection is not used by more than one track."

Implementation (`tracker.cpp:97`):

```cpp
auto assignment = hungarian_assign(cost, n_tracks, n_meas);
```

$`+\infty`$ is treated as a "forbidden edge" of the cost matrix, and inside the assignment
solver's implementation it is replaced with a large finite value (big-M) for numerical
stability (see the comments in `hungarian.hpp`).

---

## 8.5 Track Lifecycle

A track transitions through the following four states.

```
            new detection
                │
                ▼
          ┌─────────────┐
          │  Tentative  │  tentative track awaiting the M-of-N rule
          └──────┬──────┘
   M hits reached│             not reached within N frames
                 ├──────────────────────────────► Deleted
                 ▼
          ┌─────────────┐
          │  Confirmed  │  confirmed; actively associated
          └──────┬──────┘
    a miss occurs│             returns to Confirmed when miss == 0
                 ▼           ◄───────────────────────┐
          ┌─────────────┐                            │
          │   Coasted   │  survives on extrapolation ┘
          └──────┬──────┘
  miss ≥ max_misses│
                   ▼
              Deleted
```

### 8.5.1 The M-of-N Confirmation Rule

A tentative track (Tentative) is promoted to confirmed (Confirmed) **the moment its hit
count reaches $`M`$**. If it uses up the observation window of $`N`$ frames without reaching
$`M`$, it is deleted. This is the **M-of-N rule**. Because the implementation checks
"$`\text{hits} \ge M`$" first, a track is confirmed as soon as $`\text{hits} \ge M`$ even if
$`\text{frames\textunderscore alive} \ge N`$ (see the Tentative check in `tracker.cpp`).

$$
\text{Tentative} \to \text{Confirmed} \quad \text{if} \quad \text{hits} \ge M
$$

$$
\text{Tentative} \to \text{Deleted} \quad \text{if} \quad \text{frames\textunderscore alive} \ge N \land \text{hits} < M
$$

Defaults: $`M = 3`$, $`N = 5`$. Since it is rare for a noise misfire to be associated 3 or
more times out of 5 frames, most tentative tracks arising from clutter are deleted.

### 8.5.2 Coasting

When a confirmed track fails to be associated for one or more frames, it transitions to the
**Coasted** state. Prediction continues every frame even in the Coasted state, so the track
keeps extrapolating its position based on the motion model even if the object is
temporarily occluded or the detection drops out.

$$
\text{Coasted} \to \text{Deleted} \quad \text{if} \quad \text{misses} \ge \text{max\textunderscore misses}
$$

Default: $`\text{max\textunderscore misses} = 5`$. That is, the track is deleted after 5 consecutive frames
of missing detection.

If association succeeds again, the track returns to Confirmed.

### 8.5.3 Spawn Suppression

After JV assignment, new tentative tracks are created from the unassigned detections.
However, **any detection within a radius $`r_\text{spawn}`$ of an existing non-deleted track
is skipped**.

$$
\Vert \mathbf{z} - \hat{\mathbf{x}}_{k|k-1}^{(i)}[0:2]\Vert _2 < r_\text{spawn} \Rightarrow \text{skip creating a new track}
$$

Default: $`r_\text{spawn} = 1.5`$ m. This prevents duplicate tracks from being spawned one
after another even when a CFAR sidelobe produces several false detections around a strong
reflector.

---

## 8.6 The Per-Frame Processing Flow

When `Tracker::step()` is called, the following four steps run in order.

```
Input: detection point cloud z_1 … z_M
         │
         ▼
 (1) predict(now)
    ────────────────────────────────────────────────────────────────
    Apply x̂ = F x̂, P = F P Fᵀ + Q to every track
    Δt = now − last_time
         │
         ▼
 (2) associate_and_update(measurements, now)
    ────────────────────────────────────────────────────────────────
    Build the cost matrix C (Mahalanobis^2; +∞ outside the gate)
    Compute the optimal assignment π* with hungarian_assign
    Assigned    → Kalman update, hits++, misses=0
    Unassigned  → misses++
    Returns: list of unassigned detection indices
         │
         ▼
 (3) spawn_new_tracks(unassigned, now)
    ────────────────────────────────────────────────────────────────
    For each unassigned detection:
      If it is at least r_spawn away from every existing track, create a new Tentative
         │
         ▼
 (4) prune()
    ────────────────────────────────────────────────────────────────
    Tentative: M reached → Confirmed / exceeded N without reaching → Deleted
    Confirmed: misses > 0 → Coasted
    Coasted:   misses=0 → Confirmed / misses≥max → Deleted
    Remove Deleted tracks from the vector

         │
         ▼
Output: confirmed_tracks() — the set of Confirmed / Coasted tracks
       [id, x, y, vx, vy, P, state]
```

---

## 8.7 Parameter List

| Parameter | Symbol | Default | Meaning |
|------------|----------|--------|------|
| `measurement_noise_std` | $`\sigma_r`$ | 0.5 m | Measurement noise standard deviation |
| `process_noise_std` | $`\sigma_a`$ | 1.0 m/s² | Process noise (acceleration σ) |
| `gate_chi2` | $`\chi^2_\text{gate}`$ | 9.21 | Mahalanobis^2 gate threshold |
| `spawn_min_distance_m` | $`r_\text{spawn}`$ | 1.5 m | Spawn-suppression radius |
| `min_hits_to_confirm` | $`M`$ | 3 | The M of the M-of-N rule |
| `n_window_for_confirm` | $`N`$ | 5 | The N of the M-of-N rule (window width) |
| `max_misses_before_delete` | — | 5 | Number of consecutive misses before deletion |

---

## 8.8 Code Map

| Concept | C++ symbol | Source file |
|------|-------------|---------------|
| State vector / covariance | `Track::x`, `Track::P` | `include/radarcore/tracking/track.hpp` |
| State transition matrix $`F`$ | `KalmanCV::transition` | `src/tracking/kalman.cpp:40` |
| Process noise $`Q`$ | `KalmanCV::process_noise` | `src/tracking/kalman.cpp:47` |
| Predict step | `KalmanCV::predict` | `src/tracking/kalman.cpp:89` |
| Update step | `KalmanCV::update` | `src/tracking/kalman.cpp:110` |
| Mahalanobis distance | `KalmanCV::mahalanobis_sq` | `src/tracking/kalman.cpp:103` |
| Optimal assignment (Jonker-Volgenant) | `hungarian_assign` | `src/tracking/hungarian.cpp` |
| Track lifecycle | `Tracker::prune` | `src/tracking/tracker.cpp:191` |
| Per-frame processing | `Tracker::step` | `src/tracking/tracker.cpp:35` |

---

## 8.9 A Closer Look at a Production Group Tracker (TI GTrack / BSD Reference Design)

In §8.2.4 we noted that "a real-hardware tracker is an EKF, constant-acceleration (CA),
polar-measurement group tracker." Here, based on the materials for **TI TIDEP-01034**, a
reference design for rear/side blind-spot detection (BSD) using automotive millimeter-wave
radar, we walk through the big picture of a production tracker in six figures. In each
subsection we also note **how far this repository's simplified implementation (linear KF +
CV + Cartesian measurement) corresponds, and what it omits**.

> Source: all figures are conceptual diagrams based on "Reference design for entry-level
> blind-spot detection using millimeter-wave radar (TI TIDEP-01034)," and are not the
> actual production algorithms themselves. This repository's simulator is the simplified
> configuration of §8.1-8.8.

### 8.9.1 The Tracker's Role and Its Position in the Pipeline

![The tracker's role and its position in the processing pipeline (input = point cloud, output = object list)](assets/tracker-role-pipeline.png)

> Figure 8-3: The tracker's role and its position in the pipeline. **Radar front-end** (raw
> IQ) → **Detection DPU** (Range/Doppler/Angle FFT → CFAR → clustering) → **Tracker DPU**
> (inter-frame association and tracking) → **Warning algorithm** (BSD/LCA/RCTA).

Detection outputs only "points" every cycle and **carries no continuity or identity per
object**. The tracker links those detection points across frames and gives each object a
**persistent ID** and state quantities of **position and velocity**.

- **Input to the tracker (detection output / point cloud)**: range $`R`$, Doppler velocity
  (radial velocity), azimuth $`\theta`$, and SNR / RCS (reflection strength)
- **Output of the tracker (tracks / object list)**: $`X, Y`$ Cartesian coordinates, $`X, Y`$
  velocity vector, heading, object size, and **persistent track ID**
- In the BSD demo, a **dynamic clutter removal DPU** sits between the AoA2D DPU and the
  Group Tracker DPU and passes to the tracker only the "major points" with stationary
  objects (such as road-surface reflections) removed (→ §8.9.6). The Group Tracker treats
  the multiple reflection points from a single object as **one group (cluster)** and tracks
  the 2D motion over time with a **constant-acceleration (CA) model**.

> **Correspondence to this repository**: turning the input into a point cloud (CFAR + Angle
> FFT) is handled by `processing`, point tracking by `tracking::Tracker`, and consolidation
> into oriented, sized boxes by `shape::ShapeTracker`. Figure 8-3 is a more detailed
> version of Figure 8-2 in §8.2.4 (the DPU pipeline), now including the input/output
> attributes.

### 8.9.2 Prediction and Update with an Extended Kalman Filter (EKF)

![The EKF cycle of prediction (a priori estimate) and update (innovation → correction)](assets/tracker-ekf-predict-update.png)

> Figure 8-4: The EKF at the core of the Group Tracker's state estimation. Each frame it
> cycles through "**(1) prediction**" → "**(2) update**."

- **(1) Prediction**: a priori state estimate (extrapolating next frame's position and
  velocity with the **CA model**) plus a priori covariance estimate (updating the
  estimate's uncertainty = error covariance while accounting for process noise). **Run per
  track.**
- **(2) Update (Updating)**: compute the innovation (measurement residual) and Kalman gain →
  weight the difference between prediction and actual measurement by confidence to correct
  the state and covariance (converging to the **a posteriori estimate** that has
  incorporated the measurement). As a **multi-point provision**, it also estimates the
  group's spread (dispersion).
- The state vector is $`\mathbf{x} = [x, y, v_x, v_y, a_x, a_y]`$ (2D position, velocity,
  acceleration = CA), and the measurement is $`\mathbf{z} = [R,\ \theta,\ \dot r]`$ (range,
  azimuth, radial velocity = **polar**). Because the measurement model is **nonlinear**, the
  EKF updates by taking a **first-order approximation (Jacobian linearization)** about the
  operating point.
- For prediction accuracy, the **ego-vehicle speed and yaw rate** are important inputs (in
  body-domain ECUs the resolution of the vehicle information is coarse, so the KF
  compensates for that lack of precision).

> **Correspondence to this repository**: this is exactly the predict/update cycle of §8.3.
> However, because this repository uses **CV (4-state) + Cartesian measurement**, a **linear
> Kalman filter** (`KalmanCV`) suffices instead of an EKF. CA (6-state), polar measurements,
> and group dispersion are not implemented (see the notes in §8.2.1 and §8.2.3).

### 8.9.3 Data Association and Allocation of New Tracks

![Gating → Scoring → Assignment (GNN/Jonker-Volgenant) and allocation](assets/tracker-data-association.png)

> Figure 8-5: The three stages of data association (**Gating → Scoring → Assignment**) and
> the allocation of new tracks from the leftover points. The heart of multi-target
> tracking.

Each frame's detection points are sorted into "**update an existing track**," "**create a
new track**," and "**reject as clutter**."

- **Gating**: set a search region "gate" around the predicted track position. Only
  detections whose **Mahalanobis distance (chi-squared)** is at or below a threshold become
  association candidates; anything outside the gate is not used to update that track.
  → §8.4.1
- **Scoring**: assign each in-gate "detection × track" pair a likelihood-based cost (= the
  deviation from the prediction). The smaller the deviation, the lower the cost = the more
  plausible the correspondence. These are gathered into a **cost matrix** and passed to the
  next stage. → §8.4.2
- **Assignment**: perform a one-to-one optimal assignment on the cost matrix with **GNN
  (Global Nearest Neighbour)**. The **Jonker-Volgenant method** (a linear assignment solver)
  minimizes the total cost. Forbidden edges are represented by a large finite value (big-M)
  for numerical stability. → §8.4.2
- **Allocation (of new tracks)**: cluster the leftover points that were not associated with
  any track, and judge with "allocation tests" whether they can be recognized as a
  person/vehicle. If recognized, create a tentative track.
- **Spawn suppression**: when a strong object's CFAR sidelobes appear in multiple cells,
  duplicate tracks proliferate. Suppress new creation from detection points sufficiently
  close to an existing track, keeping **"one object = one track."** → §8.5.3

> **Correspondence to this repository**: the Mahalanobis gate `KalmanCV::mahalanobis_sq`,
> the GNN assignment `hungarian_assign` (JV-style under the hood, see §8.4.2), and spawn
> suppression `spawn_min_distance_m` correspond. However, it **has no person/vehicle
> judgment** for Allocation; unassigned points become new Tentatives based on the distance
> condition alone.

### 8.9.4 Track Lifecycle (State Transitions and Maintenance)

![State transitions FREE → DETECT/Tentative → ACTIVE/Confirmed with M-of-N, Coast, and deletion](assets/tracker-lifecycle-states.png)

> Figure 8-6: The track state transitions. It cycles through the three states **FREE →
> DETECT/Tentative → ACTIVE/Confirmed**, preventing proliferation from false detections
> while maintaining tracking across temporary non-detections.

- **FREE**: an unused slot (no detection point). **DETECT / Tentative**: a tentative track
  under validation (awaiting M-of-N confirmation). **ACTIVE / Confirmed**: a confirmed track
  (used for alert decisions).
- Transitions: detection assigned → created, **M or more hits → confirmed**, misses exceed a
  set number → deleted (back to FREE).
- **M-of-N confirmation**: only a tentative track that hit $`M`$ or more times in the most
  recent $`N`$ frames is confirmed. This prevents a one-off false detection from being
  promoted to a confirmed track. → §8.5.1
- **Miss budget / Coast**: when a confirmed track misses its update, it moves to the
  **Coast (extrapolation)** state and continues tracking by prediction alone up to a maximum
  number of times (so the object is not lost). → §8.5.2
- **Deletion (pruning)**: a track whose Coast exceeds the allowed count is deleted.
  Tentative tracks that never reach confirmation are also discarded on timeout.
- **CLI parameter: `appStateParams`** (the number of hits $`M`$ needed to confirm, the
  observation window $`N`$, the allowed number of misses before deletion, etc.). If the gate
  is too narrow the history breaks, so tune it together with the process noise and the gate
  chi-squared.

> **Correspondence to this repository**: matches the Tentative / Confirmed / Coasted /
> Deleted of §8.5 (implemented in `Tracker::prune`). Real hardware's **FREE** uses a
> fixed-slot pool scheme, whereas this repository creates and destroys tracks dynamically.
> Defaults $`M=3,\ N=5,\ \text{max\textunderscore misses}=5`$ (§8.7).

### 8.9.5 GTrack's Parameter Sets

![GTrack's five parameter sets (Scenery/Gating/Alloc/State/gtrack)](assets/tracker-gtrack-params.png)

> Figure 8-7: The **five parameter sets** that govern the behavior of the Group Tracker
> (GTrack). They are adjusted to the test scenarios and scene requirements.

1. **`appSceneryParams`** (scenery): defines the dimensions of the physical space in which
   the tracker operates and the orientation/position of the radar. Measurement points
   outside the bounding box are not used.
2. **`appGatingParams`** (gating): defines the maximum volume and maximum speed of tracked
   objects = the range over which existing tracks are associated with measurement points.
3. **`appAllocParams`** (allocation): clusters the leftover unassociated points and judges
   whether to recognize them as a new person/vehicle (new-track detection).
4. **`appStateParams`** (state): controls the state transitions (FREE / DETECT / ACTIVE) of
   the tracking instances.
5. **`gtrack`** (maximum acceleration, etc.): specifies the maximum lateral/longitudinal/
   vertical acceleration and the upper limits on the number of points and tracks handled.

> **Tuning guidance**: widening the gate improves tracking continuity but increases false
> associations; narrowing it makes the history break more easily. The CLI defaults of the
> BSD demo (the gate chi-squared, the process noise standard deviation, the allowed misses
> before deletion, etc.) are tuned empirically against this simulator's test scenarios.

> **Correspondence to this repository**: the parameter table in §8.7 is the equivalent. This
> repository is a minimal configuration that consolidates them into
> `appGatingParams`→`gate_chi2`, `appStateParams`→$`M`$/$`N`$/`max_misses`,
> `gtrack`→`process_noise_std`, and spawn→`spawn_min_distance_m`. It has no functionality
> corresponding to `appSceneryParams` (spatial bounds) or `appAllocParams` (person/vehicle
> judgment).

### 8.9.6 Dynamic Clutter Removal (a Stationary-Object Filter Before the Tracker)

![Stationary objects line up on the velocity profile Vr(θ)=Vs·cos(θ+α) / AoA2D → clutter removal → Group Tracker](assets/tracker-dynamic-clutter-removal.png)

> Figure 8-8: Dynamic clutter removal. Reflections from the road surface and stationary
> objects (dynamic clutter) are removed **ahead of** the tracker, and only the moving
> objects of interest (major points) are passed to the tracker.

- **Principle (stationary objects line up on the velocity profile)**: when the ego-vehicle
  travels at speed $`V_s`$, the radial velocity of a stationary object is distributed
  sinusoidally with respect to the azimuth $`\theta`$:

$$
V_r(\theta) = V_s \cdot \cos(\theta + \alpha) \qquad (V_s:\ \text{sensor speed},\ \ \alpha:\ \text{sensor mounting angle})
$$

  In the radial-velocity × azimuth plane, **all stationary points line up on this single
  sinusoid (the velocity profile)**. If $`V_s, \alpha`$ are known, points on this curve can be
  easily removed as stationary objects.
- **Processing flow (BSD data path)**: **AoA2D DPU** (converts detection points into a
  Cartesian point cloud) → **dynamic clutter removal DPU** (estimates $`V_s, \alpha`$ and
  removes the stationary points on the velocity profile) → **Group Tracker DPU** (tracks
  using only the remaining major points).
- **Effect of the removal**: by excluding stationary reflections from the road surface,
  guardrails, and the like, and passing only moving objects to the tracker, it **directly
  reduces false positives**. The removed points may optionally be kept in the GUI.
- **Assumptions and improving reliability**: the BSD demo estimates the velocity profile
  from the near-range road-surface reflections behind the ego-vehicle (assuming that
  "near-range road-surface reflections are almost always present"). To improve reliability
  further, obtain more reliable $`V_s, \alpha`$ from the vehicle's odometry or from other
  sensors near the ground.

> **Correspondence to this repository**: this idea of $`V_r(\theta)=V_s\cos(\theta+\alpha)`$
> and the velocity profile is identical to [§5.4.3 "Dynamic Clutter Removal"](05-fft-in-radar.md)
> in Chapter 5. This repository **has no** dedicated dynamic clutter removal DPU; its design
> absorbs stationary clutter in the downstream clustering/tracker (see the comparison table
> in [reference/architecture.md](../reference/architecture.md)).

---

## 8.10 Summary

- The **Kalman filter (CV model)** sequentially estimates each track's position and
  velocity. The predict step adds noise via $`Q(\Delta t)`$, and the update step optimally
  blends measurement and prediction via the Kalman gain $`K`$
- **Mahalanobis gating** accounts for the uncertainty ellipse to exclude clearly irrelevant
  detections in advance
- **GNN via the Jonker-Volgenant (JV) method** finds the one-to-one assignment of minimum
  total cost over all gate-passing combinations (JV and the Hungarian method are different
  algorithms)
- The **M-of-N rule** suppresses clutter-derived tentative tracks, and **coasting** absorbs
  temporary detection dropouts
- **Spawn suppression** prevents duplicate tracks caused by CFAR sidelobes

---

[← Previous: 07. Pipeline Overview](07-pipeline-overview.md) | [↑ Contents](../README.md)
