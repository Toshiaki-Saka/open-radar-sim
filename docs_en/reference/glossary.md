# Glossary

A collection of the radar signal-processing, detection, and tracking terms used
in the documentation and code of `open-radar-sim`. Real-hardware usage is based
on TI TIDEP-01034 (JAJU937).

---

## Signal / FMCW

| Term | English | Description |
|------|------|------|
| FMCW | Frequency-Modulated Continuous Wave | Frequency-modulated continuous wave. A radar scheme that continuously transmits a signal whose frequency is varied over time. |
| Chirp | Chirp | A single transmit signal (ramp) whose frequency changes linearly. |
| Dechirp | Dechirp / Mixing | The process of mixing the received echo with the transmit chirp to obtain a beat signal proportional to range and velocity. |
| Beat signal | Beat signal | The low-frequency signal obtained after dechirping, corresponding to range and Doppler. |
| Slope | Slope | The rate of frequency change of a chirp = bandwidth / chirp duration. |
| Bandwidth | Bandwidth (B) | The frequency span swept by a chirp. Determines range resolution. |
| IF | Intermediate Frequency | Intermediate frequency. The baseband signal band after dechirping. |
| ADC | Analog-to-Digital Converter | Analog-to-digital converter. |
| IQ signal | In-phase / Quadrature | A complex signal representing the amplitude, frequency, and phase changes of the reflected wave. The essential reason for using both I and Q is that it **uniquely determines the sign (direction) of the beat/Doppler frequency**. A real signal (I only) has a Hermitian-symmetric spectrum and cannot separate positive from negative frequencies, so approaching and receding cannot be distinguished. Making it complex yields signed Doppler and also doubles the unambiguous band. The roughly 3 dB coherent gain is a side effect. |
| MMIC | Monolithic Microwave IC | Millimeter-wave integrated circuit. The transmit/receive RF front end. |

## Antenna / MIMO

| Term | English | Description |
|------|------|------|
| ULA | Uniform Linear Array | Uniform linear array. An array of receive antennas placed at equal spacing. |
| MIMO | Multiple-Input Multiple-Output | Multiple transmit × multiple receive. Creates a large virtual array from few physical antennas. |
| BPM | Binary Phase Modulation | Binary phase modulation. One method of multiplexing transmit antennas in MIMO. |
| Virtual array | Virtual array | The effective antenna array formed by combinations of transmit and receive antennas. |
| FOV | Field of View | The angular range the radar can detect. TIDEP-01034 is ±60 degrees horizontally. |
| Boresight | Boresight | The front direction of the antenna. Azimuth 0 degrees. |
| RCS | Radar Cross Section | Radar cross section. A measure of how strongly an object reflects radio waves. |
| EIRP | Equivalent Isotropically Radiated Power | Equivalent isotropically radiated power. |

## Processing / FFT

| Term | English | Description |
|------|------|------|
| FFT | Fast Fourier Transform | Fast Fourier transform. |
| Range FFT | Range FFT | FFT over the sample sequence within a chirp. Beat frequency → range. |
| Doppler FFT | Doppler FFT | FFT over the sequence of the same range bin across chirps. Phase advance → velocity. |
| Angle FFT | Angle FFT | FFT across receive channels. Inter-antenna phase → azimuth. |
| Range-Doppler map | Range-Doppler Map | A 2D intensity map of range × velocity. |
| Radar cube | Radar Cube | 3D data of [range] × [Doppler] × [antenna]. |
| Range resolution | Range resolution | The smallest difference at which two targets can be separated in range = c/(2B). |
| Velocity resolution | Velocity resolution | The smallest difference at which two targets can be separated in velocity. Determined by frame length. |
| Window function | Window function | A function multiplied before the FFT to suppress sidelobes (Hann, etc.). |
| Side lobe | Side lobe | The skirt of a strong reflection. A cause of masking weak targets. |
| Nyquist | Nyquist | The limiting frequency of the sampling theorem. Beyond it, aliasing occurs. |
| Vmax | Maximum unambiguous velocity | The maximum velocity that can be measured without ambiguity. |

## Detection

| Term | English | Description |
|------|------|------|
| Detection | Detection | Per-frame detection processing (FFT through the detection list). It has no object continuity. |
| CFAR | Constant False Alarm Rate | Constant false alarm rate detection. Detects with an adaptive threshold based on surrounding noise. |
| CA-CFAR | Cell-Averaging CFAR | Cell-averaging CFAR. Estimates noise from the average of training cells. |
| CUT | Cell Under Test | The cell of interest evaluated by CFAR. |
| Guard cell | Guard cell | Immediately adjacent to the CUT. Excluded to prevent target energy from leaking into the noise estimate. |
| Training cell | Training cell | The cells around the CUT used to estimate noise. |
| Peak grouping | Peak grouping | The process of merging adjacent CFAR cells into a single detection. |
| Clustering | Clustering | The process of bundling nearby detection points into a single group. |
| Interpolation | Interpolation | The process of estimating the true peak position between FFT bins to improve accuracy. |
| Point cloud | Point cloud | The detection list. A set of points with range, velocity, azimuth, and SNR. |
| SNR | Signal-to-Noise Ratio | Signal-to-noise ratio. |
| SCR | Signal-to-Clutter Ratio | Signal-to-clutter ratio. |
| Clutter | Clutter | Unwanted reflections from things other than targets (road surface, guardrails, etc.). |
| Dynamic clutter | Dynamic clutter | Reflections from stationary objects that appear to have velocity due to ego-vehicle motion. |
| Velocity profile | Velocity profile | The sinusoidal curve traced by the radial velocity of stationary objects against azimuth. |
| False positive (FP) | False Positive (FP) | Detecting/alerting when no target is present. |
| False negative (FN) | False Negative (FN) | Failing to detect/alert when a target is present. |

## Tracking

| Term | English | Description |
|------|------|------|
| Tracker | Tracker / Tracking | The process of linking detection points over time and assigning objects a persistent ID and state. |
| Track | Track | A single tracked object. It has position/velocity state and an ID. |
| GTrack | Group Tracker | A tracker that tracks multiple reflection points as a single object (group). |
| EKF | Extended Kalman Filter | Extended Kalman filter. Handles a nonlinear measurement model by linearizing it. |
| Kalman gain | Kalman gain | The coefficient that determines the weights with which prediction and measurement are blended. |
| Innovation | Innovation | The difference between measurement and prediction (the measurement residual). |
| Process noise | Process noise | The uncertainty of the motion model. Represented by the covariance matrix Q. |
| State vector | State vector | The state of the tracked target. [x, y, vx, vy] in this implementation. |
| Gating | Gating | The process of setting a search region around the predicted position to narrow down association candidates. |
| Mahalanobis distance | Mahalanobis distance | A statistical distance that accounts for covariance. Used for gate decisions. |
| Data association | Data association | The correspondence between detection points and existing tracks. |
| GNN | Global Nearest Neighbor | Global nearest neighbor. The one-to-one assignment that minimizes total cost. |
| Linear assignment problem (LAP) | Linear Assignment Problem | The problem of finding the one-to-one assignment that minimizes total cost. Optimal solvers include the **Hungarian method (Kuhn-Munkres)** and the **Jonker-Volgenant method (JV)**, which are distinct algorithms (this repository's `hungarian_assign` is actually JV). |
| M-of-N confirmation | M-of-N confirmation | The rule that confirms a track that has hit M times out of the last N. |
| Coast | Coasting | The state of continuing a track that missed an update using prediction only. |
| Spawn suppression | Spawn suppression | The process of suppressing new track creation from detections near existing tracks. |

## System / Automotive

| Term | English | Description |
|------|------|------|
| ADAS | Advanced Driver Assistance System | Advanced driver assistance system. |
| BSD | Blind Spot Detection | Blind spot detection. Warns the driver of vehicles behind in adjacent lanes. |
| LCA | Lane Change Assist | Lane change assist. |
| RCTA | Rear Cross Traffic Alert | Rear cross traffic alert. |
| ACC | Adaptive Cruise Control | Cruise control with following-distance control. |
| AEB | Autonomous Emergency Braking | Autonomous emergency braking. |
| ECU | Electronic Control Unit | Electronic control unit. |
| CAN / CAN-FD | Controller Area Network (Flexible Data-rate) | In-vehicle network standard. |
| DPU | Data Processing Unit | The unit of a processing stage in TIDEP-01034 (e.g. Range DPU). |
| HWA | Hardware Accelerator | A hardware accelerator for radar processing. |
| NCAP | New Car Assessment Programme | New Car Assessment Programme (safety evaluation). |
| DGPS | Differential GPS | Differential GPS for high-precision positioning. |

---

Related documents:
introductory [`../intro/`](../intro/) (Fourier, FFT, FMCW),
[`architecture.md`](architecture.md),
[`signal-synthesis.md`](signal-synthesis.md),
[`detection-pipeline.md`](detection-pipeline.md),
[`object-shape.md`](object-shape.md).
