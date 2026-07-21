# Functional Safety — open-radar-sim

> **Status**: Draft (Rev. A)
>
> This document collects the functional-safety analysis, requirements, and
> design decisions for a **millimeter-wave radar sensor**, using open-radar-sim
> as the reference implementation. The primary target standard is
> **ISO 26262** (automotive functional safety), with **IEC 61508** (general
> industrial functional safety) as a secondary reference. Events arising from
> performance limitations are complemented by **ISO/PAS 21448 (SOTIF)**, and
> malicious attacks by **ISO/SAE 21434**.
>
> The hazards, S/E/C values, ASIL, FTTI, and various metric targets in this
> document are **illustrative educational values** based on the HARA of a
> generic, representative automotive radar. They do not depend on any specific
> vehicle, specific production program, or specific supplier implementation; the
> actual values are fixed through the Item definition and validation.

---

## Table of Contents

1. [Scope and Applicability](#1-scope-and-applicability)
2. [Reference Standards](#2-reference-standards)
3. [Hazard Analysis and Risk Assessment (HARA)](#3-hazard-analysis-and-risk-assessment-hara)
4. [Safety Goals](#4-safety-goals)
5. [ASIL Classification](#5-asil-classification)
6. [Functional Safety Requirements (FSR)](#6-functional-safety-requirements-fsr)
7. [Technical Safety Requirements (TSR)](#7-technical-safety-requirements-tsr)
8. [Safety Architecture](#8-safety-architecture)
9. [Safety Mechanisms](#9-safety-mechanisms)
10. [Fault Detection and Safe States](#10-fault-detection-and-safe-states)
11. [Verification and Validation (V&V)](#11-verification-and-validation-vv)
12. [Project-Specific Activities](#12-project-specific-activities)

---

## 1. Scope and Applicability

The Item addressed by this document is a **millimeter-wave radar sensor**
mounted on a vehicle (for corner-monitoring and forward-monitoring use), and
`open-radar-sim` is positioned as a reference simulator that reproduces its
signal-processing-through-object-tracking pipeline.

| Item | Definition |
|------|------|
| Item | Millimeter-wave radar sensor (24/77 GHz, FMCW method) |
| Primary function | Detection of range, relative velocity, and azimuth → object-list generation → output to the higher-level ECU |
| Output destination | Warning systems (blind-spot warning, rear cross-traffic warning, etc.) and ADAS functions (automatic emergency braking, etc.) |
| Assumed deployment form | Primarily simulator / SIL / HIL, with design decisions written with embedded target implementation in mind |
| Operating environment | Public roads (urban through highway), automotive temperature and EMC environments (details per the Item definition) |

### 1.1 System Configuration and External Interfaces (Vehicle Context)

The representative vehicle-mounting form of this Item is as **corner radars**
placed at the four corners of the vehicle (rear side monitoring, etc.). Each
radar sends its detection results to the higher-level **ADAS ECU**, and the ADAS
ECU controls the warning indications (display, side-mirror indicators, etc.).
The radar itself does not perform the warning indication; it is responsible for
providing detection and object information.

![Vehicle context and external interfaces of the radar sensor](assets/radar-system-context.png)

> Figure 1-1: Vehicle-level system configuration (4 corner radars → ADAS ECU →
> display systems). Red lines = electrical signals, blue lines = radio waves.
> The radar receives vehicle-dynamics signals as input and outputs detected-vehicle
> notifications.

The radar cannot establish detection self-sufficiently; it depends on **input
signals from the vehicle side**. Because these inputs directly affect the
integrity of the detection and object information, a loss of integrity is
treated as a safety-related failure path (§3.2 H-07, §9 SM-11).

| External input signal | Use within the radar | Main effect if integrity is lost |
|-------------|------------------|----------------------|
| Vehicle speed | Ego-motion compensation, relative-velocity → absolute-velocity conversion, stationary/moving object discrimination | Velocity errors from erroneous Doppler compensation, misjudgment of stationary objects |
| Yaw rate | Ego-motion compensation during turns, geometric correction of object trajectories | Errors in object XY coordinates and trajectory estimation during curves |
| Gear position | Determination of activation conditions such as rear cross-traffic warning | Non-activation / false activation of the warning function |
| Mounting position | Reference for coordinate-system transformation and axis alignment | Errors in the XY coordinate system, offset of the misalignment-detection reference |

| External output signal | Content | Destination |
|-------------|------|--------|
| Detected vehicle Notification | Object list / warning targets | ADAS ECU (→ display systems) |
| Fault / availability status | Fault notification, availability limitation, invalid values | ADAS ECU (§10 Safe State) |

### 1.2 System Boundary and Responsibility Demarcation

The radar sensor alone cannot achieve a vehicle-level safety goal (e.g., the
integrity of automatic emergency braking). The radar is responsible for the
**integrity of detection and object information**, while the judgment and
control of vehicle behavior based on that information is the responsibility of
the higher-level ADAS / vehicle-control side. This document primarily addresses
the former (the radar system level).

- Radar's scope of responsibility: ensuring the integrity of detection data (Detection) and the object list (Object List)
- Higher-level system's scope of responsibility: vehicle-behavior decisions such as braking and steering that use the radar output
- Out of scope: the vehicle power system, upper layers of the communication bus, and failures specific to other sensors (cameras, etc.)

### 1.3 Distinction Between Platform and Project Design

The radar core functions (signal processing, detection, tracking, and their
safety design) are treated as a **platform design** that does not depend on any
specific vehicle (developed as an SEooC: Safety Element out of Context), and the
parts specific to a particular vehicle manufacturer (OEM) requirement are
separated out as **project design**. This document primarily describes the
platform design and treats project-specific values and connection destinations
in a generalized manner.

---

## 2. Reference Standards

| Standard | Title | Applicable part / use |
|------|---------|------------------|
| ISO 26262:2018 | Road vehicles — Functional safety | Parts 1–9 (primary standard of this document) |
| ISO 26262-3 | Concept phase | HARA, S/E/C classification, ASIL determination |
| ISO 26262-4/5 | System / Hardware level | Safety metrics, FMEDA, FTA |
| ISO 26262-8 §13 | Qualification of components | Qualification of low-complexity parts (oscillators, power supplies, etc.) |
| ISO/PAS 21448:2022 | SOTIF (Safety of the Intended Functionality) | Performance limitations, misrecognition (ghost images, missed detections) |
| ISO/SAE 21434:2021 | Road vehicles — Cybersecurity engineering | Attacks on OTA / communication |
| IEC 61508:2010 | Functional Safety of E/E/PE Systems | General industrial functional safety (secondary) |
| IEC TR 62380 §5.8.3 | Reliability data / Mission profiles | Mission-profile assumptions |
| AUTOSAR | Safety Architecture Guidelines | Safety-design guidelines for the base software |

---

## 3. Hazard Analysis and Risk Assessment (HARA)

Following ISO 26262 Part 3, hazards are evaluated **per driving situation**
rather than per "function," and the ASIL is determined from the combination of
S (severity), E (exposure), and C (controllability). Because S/E/C can change
with the driving situation even for the same failure mode, the **highest ASIL**
among the several situations is assigned to the safety goal.

> S: Severity (S0–S3) / E: Exposure (E0–E4) / C: Controllability (C0–C3)
> The ASIL determination matrix follows ISO 26262-3, and the FTTI definition
> follows ISO 26262-1.

### 3.1 Target Functions

| Function ID | Function description | Related modules |
|---------|-----------|---------------|
| F-01 | Object detection (output of range, relative velocity, azimuth) | `signal`, `dsp`, `processing` |
| F-02 | Multi-target tracking (output of object ID, position, velocity) | `tracking`, `shape` |
| F-03 | Scene description (input) parsing and geometric computation | `scene` |
| F-04 | Sensor axis alignment (estimation and correction of mounting-angle offset) | `processing`, `tracking` |
| F-05 | Obstruction / interference (blockage / interference) detection | `processing` |
| F-06 | Acquisition and reflection of vehicle-dynamics signals (vehicle speed, yaw rate, gear, mounting position) | CAN input, `processing` |

### 3.1.1 Functional Decomposition

The figure below shows functions F-01 through F-06 decomposed as the internal
processing chain of the radar sensor. Each sub-function of transmission (TX),
reception (RX), and signal processing (detection → object → decision →
notification) becomes a unit for assigning S/E/C, hazards, and safety
mechanisms.

![Functional decomposition of the radar sensor (detailed)](assets/radar-function-decomposition.png)

> Figure 3-1: Detailed functional decomposition of the radar sensor. It is
> decomposed into the transmit-wave output function (TX/RX frequency control →
> transmit-frequency control → transmit-antenna control), the reception function
> (mixing → receive-signal integration ← receive-timing control), and the
> signal-processing function (detected-object attribute computation → object-attribute
> computation → warning-target candidate extraction → detected-vehicle decision →
> notification).

Each sub-function is traced to a module of `open-radar-sim` and to the
corresponding higher-level function (F-xx), safety mechanism (SM-xx), and hazard
(H-xx).

| Sub-function (Figure 3-1) | Content | open-radar-sim correspondence | Higher F / SM / H |
|---------------------|------|--------------------|------------------|
| TX/RX frequency control | Generation and control of the FMCW chirp frequency | `signal::FmcwSynthesizer` | F-01 |
| Transmit-frequency control / transmit-antenna control | Transmit waveform and transmit-antenna drive | `signal` (TX) | F-01 / H-01 |
| Receive-timing control | Sampling window and receive timing | `signal`, `dsp` | F-01 |
| Mixing | IF-signal generation (dechirp) | `dsp` | F-01 / H-01 |
| Receive-signal integration | Integration of multiple channels / chirps | `dsp`, `processing` (multichannel) | F-01 |
| Detected-object attribute computation (range / velocity / angle) | Range/Doppler/Angle FFT + CFAR | `dsp`, `processing::ca_cfar_2d` | F-01 / SM-04 / H-02 |
| Object-attribute computation (XY coordinates / size) | Clustering and object formation | `processing`, `shape` | F-02 / SM-02,03 / H-06 |
| Correction-coefficient computation | Axis-offset correction and ego-motion-compensation coefficients | `processing` (alignment) | F-04, F-06 / SM-06,11 / H-03, H-07 |
| Obstruction-factor extraction | Extraction of blockage / interference indicators | `processing` | F-05 / SM-07 / H-04, H-05 |
| Warning-target candidate extraction | Target down-selection | `tracking`, `shape` | F-02 |
| Detected-vehicle decision | Object confirmation, tracking, integrity decision | `tracking::Tracker` | F-02 / SM-02 / H-06 |
| Detected-vehicle notification | Object-list / fault output via CAN | CAN communication | FSR-02 / SM-08 / H-01 |
| Vehicle-signal acquisition (speed / yaw / gear / mounting) | Ego-motion compensation, activation conditions, coordinate reference | CAN input, `processing` | F-06 / SM-11 / H-07 |

### 3.2 Hazard List (Radar-Specific)

The table below lists hazards representative of millimeter-wave radar. **E/E
failure paths** are assigned an ASIL under ISO 26262, while **performance
limitations and misrecognition** are not failures and are therefore evaluated
under SOTIF (ISO 21448) (FTTI applies only to failure paths).

| Hazard ID | Failure mode / hazard | Representative scenario | S | E | C | Category | ASIL | FTTI (assumed) |
|------------|---------------------|------------|---|---|---|------|------|--------------|
| H-01 | Signal loss / output stuck (loss of detection / freeze due to HW failure) | Forward monitoring during high-speed driving | S3 | E3 | C3 | Failure | **D** | ≈ 200 ms |
| H-02 | Estimation error of range / relative velocity (loss of integrity) | During ACC / following driving | S2 | E4 | C2 | Failure | **C** | ≈ 200 ms |
| H-03 | Undetected alignment offset (axis offset) | Aging / after a minor collision | S3 | E3 | C3 | Failure | **C** | ≈ 500 ms |
| H-04 | Ghost target (false detection of a phantom image) | Under overpasses, in tunnels, near metal structures | S2 | E3 | C3 | SOTIF | — | — (performance limit) |
| H-05 | Missed detection of a stationary object | High-speed, stopped vehicle ahead | S3 | E3 | C3 | SOTIF | — | — (performance limit) |
| H-06 | Confusion of tracking IDs / loss of object integrity | Multiple crossing or closely spaced trajectories | S3 | E3 | C3 | Failure | **B** | ≈ 600 ms |
| H-07 | Corruption / loss of vehicle input signals (vehicle speed, yaw rate, mounting position) causing errors in ego-motion compensation / coordinate transformation | Following / warning during turning or acceleration-deceleration | S2 | E4 | C2 | Failure | **C** | ≈ 200 ms |

> Note: In general, "false activation tends toward a higher ASIL than
> non-activation" (because it can trigger an unnecessary hard braking event).
> For the radar alone, much of H-04/H-05 lies in the performance-limit = SOTIF
> domain and is handled by the detection-performance validation under ISO 21448.

### 3.3 The FTTI / FHTI Concept

The time constraints from failure occurrence to reaching a safe state are
handled as follows (values are assumed).

- **FTTI** (Fault Tolerant Time Interval): the allowable time from failure occurrence to hazard manifestation
- **FDTI** (Fault Detection Time Interval): the time to detect the failure
- **FRTI** (Fault Reaction Time Interval): the time to transition to a safe state after detection
- **FHTI** (Fault Handling Time Interval): FDTI + FRTI

Satisfaction condition: **$`FHTI = FDTI + FRTI \le FTTI`$**

At the radar system level, the goal is to satisfy the **FTTI ≈ 600 ms** derived
from the safety requirements of the higher-level system (automatic emergency
braking, etc.) (an assumed value; the actual value is fixed by the Item
definition and vehicle dynamics).

### 3.4 Premises and Rationale for the FTTI Definitions

This document defines each FTTI under the following premises (driving situation,
representative speed, lane geometry, and vehicle-dynamics model). Under each
premise, "what that FTTI physically protects" is shown as the margin secured by
the longitudinal, lateral, and event-fixed models, grounding the value. The
speeds and accelerations used here are illustrative assumptions; in practice
they must be fixed by the Item definition and a vehicle-dynamics analysis. The
radar-specific FTTIs in §3.2 (e.g. the ≈ 200 ms perception coast) rest on the
same "perception-coast rate limit" premise developed below.

**Premises used for the definition**

Representative speeds:

| Driving situation | Speed |
|---|---|
| Highway | 100 km/h = 27.8 m/s |
| Curve | 80 km/h = 22.2 m/s |
| Urban | 40 km/h = 11.1 m/s |
| Launch / low speed | 20 km/h = 5.6 m/s |
| Congestion following | 30 km/h = 8.3 m/s |

Lane geometry: lane width 3.5 m, vehicle width 1.8 m → lateral margin on one
side ≈ 0.85 m (until lane departure).

Three rationale models (the margin secured under the premises):

- **Longitudinal**: $`\Delta v = a \cdot FTTI`$ (velocity change accrued before intervention). For loss-of-function cases, $`\Delta x = V \cdot FTTI`$ (unbraked distance until transition to backup).
- **Lateral**: $`\Delta y = \tfrac{1}{2}\thinspace  a_y \cdot FTTI^2`$ (lateral deviation at the moment of intervention), $`v_{lat} = a_y \cdot FTTI`$ (lateral-velocity build-up). Representative $`a_y = 3\ \mathrm{m/s^2}`$ (0.3g), grip ceiling ≈ 8 m/s².
- **Event-fixed**: pyrotechnic deployment window, heat-propagation time, etc. Independent of vehicle speed.

#### Steering

| Function | Assumed speed | Model | FTTI | Secured margin / rationale | Assessment |
|---|---|---|---|---|---|
| EPS unintended steering torque | 100 km/h | Lateral | 100 ms | Δy ≈ 1.5 cm, v_lat ≈ 0.3 m/s (≈ 2% of the 0.85 m lateral margin) | Valid, conservative. The value is set by yaw-rate controllability, not lateral deviation |
| EPS loss of steering assist | 40 km/h | Effort | 500 ms | At low-speed turning, steering continues mechanically; only effort increases | Valid (consistent with ASIL A) |
| EPS steering lock / seizure | 100 km/h | Lateral (on demand) | 100 ms | Not an immediate hazard when going straight; manifests when corrective steering is demanded | To confirm. Demand-triggered; 100 ms is tight and scenario-dependent |
| SBW command / actuation mismatch | 80 km/h | Lateral | 150 ms | Δy ≈ 3.4 cm, v_lat ≈ 0.45 m/s | Valid |

#### Braking

| Function | Assumed speed | Model | FTTI | Secured margin / rationale | Assessment |
|---|---|---|---|---|---|
| Unintended hard braking | 100 km/h | Longitudinal (following traffic) | 150 ms | At a = 6 m/s², Δv ≈ 0.9 m/s (≈ 3 km/h). Limits jerk / rear-gap closure | Valid |
| Loss of braking force | 100 km/h | Longitudinal (loss) | 300 ms | Unbraked travel Δx ≈ 8.3 m (≈ 17% of the ~50 m total stopping distance) = transition-to-backup window | Valid (longer than malfunction = correct asymmetry) |
| Left-right braking imbalance (pull) | 100 km/h wet | Lateral | 200 ms | Braking yaw. On low μ the effective a_y is small; 200 ms limits v_lat | Valid |
| EPB inadvertent actuation | 100 km/h | Lateral / longitudinal | 150 ms | Rear-axle lock → spin risk. Immediately dangerous at high speed → short FTTI appropriate | Valid |
| ESC failure to act | Low-μ avoidance | Lateral (stability) | 200 ms | On low μ, spin onset is a few hundred ms; 200 ms intervenes | Valid (B) |

#### Powertrain / Driveline

| Function | Assumed speed | Model | FTTI | Secured margin / rationale | Assessment |
|---|---|---|---|---|---|
| Unintended acceleration (excess torque) | 20 km/h | Longitudinal | 150 ms | At a = 6 m/s², Δv ≈ 0.9 m/s, Δx < 10 cm. Suppresses a lunge near people/objects | Valid |
| Loss of drive torque | 100 km/h merging | Longitudinal (loss) | 500 ms | Only loss of acceleration → slow to become hazardous | Valid (B, longer is justified) |
| SBW wrong range selection | Launch | Longitudinal (direction) | 250 ms | Forward/reverse error. Δx < 10 cm suppresses launch in the wrong direction | Valid |
| Regen braking unintended deceleration | 100 km/h following | Longitudinal | 200 ms | Regen ceiling ≈ 0.25g, Δv ≈ 0.5 m/s | Valid (gentler than erroneous hydraulic braking → C) |

#### EV-Specific Systems

| Function | Assumed speed | Model | FTTI | Secured margin / rationale | Assessment |
|---|---|---|---|---|---|
| BMS overcharge / thermal runaway undetected | Charging / driving | Thermal event | 1 s | Heat propagation is on the order of seconds → 1 s to detect and cut off | Valid (longest; severity D) |
| BMS unnecessary shutdown while driving | 100 km/h | Longitudinal (sudden loss) | 200 ms | Sudden loss of drive while driving → 200 ms | Valid |
| Inverter unintended torque | While driving | Longitudinal / lateral | 100 ms | Abnormal torque directly coupled to the driveline → as fast as steering | Valid (D) |
| Charging insulation drop / shock undetected | Charging connection | Electrical event | 500 ms | Stationary, human present; cut off before a shock path forms | Valid (B) |

#### ADAS

| Function | Assumed speed | Model | FTTI | Secured margin / rationale | Assessment |
|---|---|---|---|---|---|
| AEB false activation | 100 km/h following | Longitudinal (following traffic) | 150 ms | Erroneous hard braking = same type as unintended hard braking | Valid |
| AEB failure to act when needed | Stationary object ahead | Longitudinal (non-actuation) | 300 ms | Allowable window for braking-onset delay. Also noted under SOTIF | Valid (B) |
| ACC unintended acceleration | Congestion 30 km/h | Longitudinal (proximity) | 200 ms | Small headway; at a = 2 m/s², Δv ≈ 0.4 m/s | Valid |
| LKAS unintended steering intervention | 100 km/h | Lateral (low authority) | 150 ms | Torque-limited, driver override possible → longer than EPS is justified | Valid |
| BSM / RCTA false / missed warning | Lane change / reversing | Informational | 300 ms | Erroneous information display, not direct control → longer | Valid (B) |

#### Automated Driving (AD / L3+)

| Function | Assumed speed | Model | FTTI | Secured margin / rationale | Assessment |
|---|---|---|---|---|---|
| Unintended accel/decel / steering | 100 km/h | Lateral / longitudinal | 100 ms | Direct vehicle motion → shortest class | Valid (D) |
| MRM failure | During degraded transition | Composite | 200 ms | Execution window for the degraded maneuver | Valid (D) |
| TOR failure | ODD boundary | Handover | 1 s | Includes the driver-recovery margin → on the order of seconds | Valid (longer due to human factors) |

#### Camera / Radar (Sensors)

| Function | Assumed speed | Model | FTTI | Secured margin / rationale | Assessment |
|---|---|---|---|---|---|
| Signal loss / freeze (HW fault) | 100 km/h | Perception coast | 200 ms | Driving on stale data Δx ≈ 5.6 m → degrade before erroneous action | Valid (D) |
| Camera lens occlusion undetected | — | Perception | 300 ms | Occlusion detection → function inhibit, slightly longer | Valid |
| Radar range/velocity estimation error | ACC following | Perception → longitudinal | 200 ms | Erroneous ranging → detect before erroneous accel/decel | Valid |
| Radar misalignment undetected | After aging / impact | Slow degradation | 500 ms | Gradual drift → long detection window | Valid |

#### Passive Safety

| Function | Assumed speed | Model | FTTI | Secured margin / rationale | Assessment |
|---|---|---|---|---|---|
| Airbag unnecessary deployment | Normal driving | Pyrotechnic window | 10 ms | Suppress within the fire-decision-to-ignition window. Speed-independent | Valid (shortest, definition-driven) |
| Airbag non-deployment in a crash | Frontal collision | Pyrotechnic window | 20 ms | Must deploy before occupant forward motion (≈ 30–50 ms) | Valid |
| Pretensioner false activation | Normal driving | Pyrotechnic window | 20 ms | As above; rate-limited by the pyrotechnic window | Valid |

#### Body / Chassis

| Function | Assumed speed | Model | FTTI | Secured margin / rationale | Assessment |
|---|---|---|---|---|---|
| Headlights turning off while driving | Night 100 km/h | Visibility | 1 s | Loss of sight distance → collision with unseen objects is on the sight-distance timescale → seconds | Valid (C, longer) |
| Door unlock while driving | While driving | Fall-out | 500 ms | Re-lock before the door opens and the occupant leans out | Valid (B) |
| Active suspension abnormal ride height / damping | High-speed curve | Attitude (gradual) | 200 ms | Attitude / tire-load changes are slower than direct steering → 200 ms | Valid |
| Torque vectoring misdistribution | High-speed curve | Lateral (yaw) | 150 ms | Excess yaw → before destabilization. On a curve some lateral margin is already consumed | Valid |

#### Summary

FTTI falls into three rate limits:

- **Vehicle-motion limited** (lateral / longitudinal, order of 10² ms): most of steering, braking, driveline, and sensor coast
- **Perception coast** (≈ 200–300 ms): set by how far the vehicle can drive on stale data
- **Event-fixed**: pyrotechnics (10–20 ms) and thermal/electrical events (500 ms – 1 s). Independent of vehicle speed

Internal-consistency checkpoints:

- The **malfunction < non-actuation asymmetry** is consistent across braking and AEB (150 ms vs 300 ms). Physically the correct direction.
- **FTTI and ASIL are independent**. As BMS thermal runaway (D, 1 s) and the inverter (D, 100 ms) show, even at high severity the FTTI is set by how fast the event evolves. This separation appears correctly.
- The **FTTI for lateral hazards** is set not by "lateral deviation at the moment of intervention" but by "controllability that suppresses yaw-rate / lateral-velocity build-up." All deviations stay within a few percent of the lane margin, i.e. conservative by an order of magnitude.

The one item to confirm: **EPS steering lock / seizure, 100 ms**. Because it is
demand-triggered — not an immediate hazard when going straight, but manifesting
"the moment corrective steering is next required" — 100 ms depends on operational
assumptions more than on physics. Fixing the assumed time to the next steering
demand (e.g. the correction period for curve / lane keeping) and grounding it
there would place this row on the same footing as the others.

> From educational values to grounded values. Adding a one-line note to each row
> stating the "Δv / Δy / event progression allowed before intervention" would make
> the definition rationale above self-contained within the document, upgrading
> the values from "assumptions" to figures traceable from the premises.

---

## 4. Safety Goals

The radar-system-level safety goals are derived from the vehicle-level safety
goals (originating from the higher-level system). The radar-system-level SGs
become the **top events of the HW FTA/FMEDA**.

### 4.1 Vehicle-Level Safety Goals (Derived from Higher-Level System, Reference)

| SG ID | Safety goal | Remarks |
|-------|---------|------|
| V-SG-1 | Do not cause unintended automatic emergency braking (full braking) | False-activation prevention |
| V-SG-2 | Do not permit use of the system in an axis-offset (misalignment) state | Integrity |
| V-SG-3 | During driver-assist operation, do not cause the vehicle to deviate from the intended trajectory | Higher-level control |
| V-SG-4 | On reset after an OTA update, do not use a bank that could lead to a hazardous event | OTA integrity |

### 4.2 Radar-System-Level Safety Goals (Primary Subject of This Document)

| SG ID | Safety goal | ASIL | Safe state |
|-------|---------|------|---------|
| **R-SG-1** | **Avoid loss of integrity of detection data / object information** caused by E/E failure | **B** | Safe State 1/2/3 (§10) |
| **R-SG-2** | On reset, do not use a software bank that could lead to a hazardous event (OTA) | **B** | Safe State (reset system) |

> R-SG-1 translates vehicle-level V-SG-1 through V-SG-3 to the radar level, and
> R-SG-2 translates V-SG-4. The radar is responsible for "outputting correct
> detection and object information with integrity," while the downstream braking
> and steering decisions are the responsibility of the higher-level system.

---

## 5. ASIL Classification

The radar-system-level safety goals require **ASIL B**. Each component is
developed with the following consistency while considering ASIL decomposition
(ISO 26262 Part 9).

| Component / logical block | Required ASIL | Remarks |
|------------------------------|----------|------|
| Generate Radar Detections | ASIL B | `signal`, `dsp`, `processing` |
| Object Detection Tracker | ASIL B | `tracking::Tracker` (object integrity) |
| Target Down Selection | ASIL B | `tracking`, `shape` |
| Sensor Alignment | ASIL B | Axis-offset detection and correction |
| Blockage / Interference detection | ASIL B | Trigger for availability limitation |
| Vehicle CAN communication / fault management / mode management | ASIL B | Fault notification, safe-state transition |
| Mode manager (operability display only) | QM | Does not directly contribute to an SG |
| `signal::FmcwSynthesizer` (waveform synthesis, for this simulator) | QM | Distinct from the MMIC drive in a real device |

> As an educational simulator, open-radar-sim itself does not control a real
> vehicle and is therefore equivalent to **QM**, but the ASIL of the
> corresponding production function is noted alongside to preserve the design
> intent.

---

## 6. Functional Safety Requirements (FSR)

Function-level requirements derived from the safety goals.

| FSR ID | Requirement | Corresponding SG | ASIL |
|--------|------|---------|------|
| FSR-01 | Detect vehicles / objects ahead and to the side, and compute range and relative velocity with integrity | R-SG-1 | B |
| FSR-02 | Detect safety-related failures that impair the integrity of detection / object information and send a fault signal to the higher-level ADAS | R-SG-1 | B |
| FSR-03 | When a sensor axis offset is detected, suppress the function (degrade) and do not permit its use | R-SG-1 / V-SG-2 | B/C |
| FSR-04 | Detect detection-performance limits (ghost images, missed detections, obstruction) and limit availability | R-SG-1 (+SOTIF) | B |
| FSR-05 | On reset after an OTA update, use only a healthy bank | R-SG-2 | B |

---

## 7. Technical Safety Requirements (TSR)

Requirements that translate the FSRs to the system / HW / SW design level (with
allocation and implementation approach noted).

| TSR ID | Requirement | Corresponding FSR | Allocation | Implementation approach |
|--------|------|---------|--------|---------|
| TSR-01 | Attach a radial range / relative-velocity estimate and a quality indicator (qualifier) to each detection | FSR-01 | MCU/SW | Range/Doppler FFT + CFAR, detection-quality flag |
| TSR-02 | The tracker maintains object integrity and detects divergence / ID confusion | FSR-01 | MCU/SW | Covariance-trace monitoring, gating, track-count limit |
| TSR-03 | When a valid detection cannot be provided due to a safety-integrity failure, assert the fault true for that radar cycle and notify the higher level | FSR-02 | MCU/SW | Self-diagnosis such as RF-BIST, per-cycle fault latch |
| TSR-04 | Detect when the axis-offset amount exceeds the allowance, and suppress the function if it cannot be compensated by auto-alignment | FSR-03 | MCU/SW | Misalignment detection algorithm |
| TSR-05 | When obstruction / interference is detected, reflect invalid values / degraded quality in the outputs of the affected region | FSR-04 | MCU/SW | Blockage / interference detection |
| TSR-06 | Transition to a safe state within **600 ms** of detecting a safety-related failure | FSR-02 | System | Safe State Manager (§10) |
| TSR-07 | On reset, check the reset counter and bank health, and do not use a hazardous bank | FSR-05 | MCU/SW | Bank management, reset-counter threshold |
| TSR-08 | Check the integrity and freshness of vehicle input signals (vehicle speed, yaw, gear, mounting), and invalidate the affected output when they are invalid | FSR-02 | MCU/SW | E2E protection, range/rate, freshness (age) monitoring |

---

## 8. Safety Architecture

### 8.1 Physical (Electrical) Architecture

Parts are described in generalized terms (specific part numbers and supplier
names are withheld).

| Sub-domain | Role | Safety positioning |
|-------------|------|----------------|
| MCU (radar SoC) | Signal processing, detection, tracking, diagnostics | Safety-related (primary) |
| MMIC (TX/RX transceiver) | Waveform transmission/reception, mixing | Safety-related (primary) |
| Power supply (Buck / PMIC / LDO) | Supply of each voltage, power sequencing | Safety-related (supporting) |
| CAN transceiver | Communication with the higher-level ECU | Safety-related (primary) |
| Oscillator (crystal) | Frequency / timing reference | Safety-related (supporting, requires part qualification) |
| Flash / antenna / battery protection | Non-volatile storage, transmission/reception, protection | Safety-related (supporting) |

```
[Antenna]──[MMIC (TX/RX)]──IF──[MCU: FFT→CFAR→detection→tracking→diagnostics]──CAN──[Higher ECU/ADAS]
                  │                         │
             [Oscillator]           [Power/PMIC/monitoring]
```

### 8.2 Logical Architecture

The logical blocks aggregate the functional decomposition of §3.1.1 (Figure 3-1)
into units of safety design. The TX/RX sub-functions correspond to "Generate
Radar Detections," object-attribute computation and decision to "Object
Detection Tracker," correction-coefficient computation to "Sensor Alignment,"
obstruction-factor extraction to "Blockage & Interference Detection," and
vehicle-signal acquisition to "Vehicle CAN Communication."

| Logical block | Function | ASIL |
|-------------|------|------|
| Generate Radar Detections | Detection-list generation (range / velocity / azimuth) | B |
| Object Detection Tracker | Object-list generation and tracking | B |
| Target Down Selection | Narrowing to the target of interest | B |
| Sensor Alignment | Axis-offset estimation and correction | B |
| Blockage & Interference Detection | Obstruction / interference detection | B |
| Vehicle CAN Communication | Vehicle-information input/output | B |
| Fault / Mode Management | Fault management, mode management, safe-state transition | B |
| Mode Manager (operability display only) | Notification of operability | QM |

### 8.3 Ensuring Independence

The safety channel (detection integrity, fault management) and the non-safety
channel (operability display, logging, etc.) are separated in accordance with
the **Freedom From Interference** requirement of ISO 26262 Part 9. For shared
resources (memory, timing, communication), mutual interference is prevented by
memory protection, execution-time monitoring, and communication-protocol
protection (CRC / sequence counter / alive monitoring).

### 8.4 Diagnostic Coverage

The diagnostic coverage (DC) of each safety mechanism is estimated by FMEDA
(consistent with §5/§9). Based on ISO 26262-5 §8.4.4, the target is residual-fault
DC ≥ 90% and latent-fault DC ≥ 60%.

### 8.5 Mission Profile and Safety-Metric Targets (ASIL B)

The mission profile applies the automotive profile of IEC TR 62380 §5.8.3. The
failure-metric targets for achieving ASIL B (ISO 26262-4/5):

| Metric | Definition | Target (ASIL B) |
|------|------|----------------|
| SPFM | Single-Point Fault Metric (ISO 26262-5 Table 4) | ≥ 90 % |
| LFM | Latent-Fault Metric (ISO 26262-5 Table 5) | ≥ 60 % |
| Residual-fault DC | Diagnostic coverage for residual faults | ≥ 90 % |
| Latent-fault DC | Diagnostic coverage for latent faults | ≥ 60 % |
| PMHF | Probabilistic metric for random HW failures | < 10⁻⁷ /h (< 100 FIT) |

> In the FTA/FMEDA (e.g., quantitative verification with a dedicated tool), the
> radar-system-level safety goals R-SG-1/R-SG-2 are taken as top events to
> confirm achievement of the above targets.

---

## 9. Safety Mechanisms

| SM ID | Mechanism | Corresponding fault / hazard | Implementation approach |
|-------|-----------|----------------------|---------|
| SM-01 | Output-rate / execution-time monitoring (watchdog) | Processing-block stall, output stuck (H-01) | Fault declared on deviation from the cycle period (e.g., 50 ms) |
| SM-02 | Covariance-divergence detection | Kalman-filter divergence, loss of object integrity (H-06) | Covariance-trace threshold monitoring |
| SM-03 | Track-count limit check | Buffer overflow | Upper-limit guard on the number of generated tracks |
| SM-04 | Input-value range check | Sensor outlier values, communication anomaly (H-02) | Range validity check of range / velocity / angle |
| SM-05 | RF / receive-path BIST (self-diagnosis) | MMIC / RF-path failure (H-01) | Latch RF-BIST faults per cycle |
| SM-06 | Misalignment detection | Undetected axis offset (H-03) | Auto-alignment + residual monitoring |
| SM-07 | Obstruction / interference detection | Performance degradation, availability (H-04/H-05) | Blockage / interference indicators |
| SM-08 | Communication-integrity protection (E2E) | CAN data corruption / loss | CRC / sequence counter / timeout |
| SM-09 | Power sequencing / voltage monitoring | Power anomaly, improper initialization | MCU reset on out-of-sequence or ±5% deviation |
| SM-10 | Bank health / reset counter | Improper bank on OTA reset (R-SG-2) | Safe-state transition when the counter exceeds the threshold |
| SM-11 | Integrity monitoring of vehicle input signals | Corruption / loss / staleness of speed/yaw/gear/mounting signals (H-07) | E2E protection (CRC/counter), range/rate validity, freshness (age) monitoring |

---

## 10. Fault Detection and Safe States

A transition to a safe state occurs within the **FTTI (≈ 600 ms)** of detecting
a safety-related failure. Internally, the platform reacts in stages within
shorter time constraints (e.g., 200 ms / 10 ms / one radar cycle [50 ms] from
detection).

### 10.1 Safe-State Definitions

| Safe state | Content | Assumed transition time (assumed value) |
|---------|------|---------------------|
| **Safe State 1** | Stop CAN communication. Perform a reset (as long as the reset counter is not over the limit) | ≤ 200 ms |
| **Safe State 2** | Stop CAN communication. Do not perform a reset (judged unrecoverable) | ≤ 200 ms |
| **Safe State 3** | Continue to send all CAN with **invalid values (Invalid)** (judged invalid by the higher level) | One radar cycle (≈ 50 ms) |

### 10.2 Fault → Safe-State Mapping

| Fault | Detection means (SM) | Safe state | Recovery condition |
|---------|---------------|---------|---------|
| Processing-time overrun / output stuck | SM-01 watchdog | Safe State 1 → 2 | Reset succeeds and counter below limit |
| Kalman divergence / loss of object integrity | SM-02 | Safe State 3 | Covariance recovers within the threshold |
| RF / receive-path failure | SM-05 RF-BIST | Safe State 3 | BIST normal for that cycle |
| Axis offset (uncompensable) | SM-06 | Function suppression (availability limitation) | Re-calibration performed |
| Input dropout / CAN loss | SM-08 timeout | Safe State 3 | Communication recovers, alive normal |
| Corruption / expiry of vehicle input signals | SM-11 integrity/freshness monitoring | Safe State 3 | Signals return to valid / within freshness |
| Power anomaly | SM-09 | Hold in reset | All voltages return to the specified range |
| OTA reset anomaly | SM-10 | Safe State (reset system) | Healthy bank confirmed |

---

## 11. Verification and Validation (V&V)

### 11.1 Unit Testing

For safety-related modules (`processing::ca_cfar_2d`, `tracking::Tracker`,
detection-quality decision), coverage targets equivalent to ASIL B (branch
coverage, boundary values tied to safety requirements) are set. Existing tests
(`tests/test_cfar.cpp`, `test_range_doppler.cpp`, `test_angle_fft.cpp`,
`test_multichannel.cpp`) are traced to safety requirements.

### 11.2 Integration Testing

Using `radar_pipeline_cli` (Demo E), the full-stage scenario of
IQ→FFT→CFAR→clustering→tracking confirms detection integrity, object integrity,
and FTTI-equivalent latency.

### 11.3 Fault-Injection Testing

Injection testing confirms that each safety mechanism (SM-01 through SM-11) works
correctly and transitions to the correct safe state within the specified time.

| Injected fault | Expected detecting SM | Expected safe state | Expected time |
|-------------|------------|------------|---------|
| Processing-loop stall | SM-01 | Safe State 1/2 | ≤ 200 ms |
| Covariance-divergence injection | SM-02 | Safe State 3 | ≤ FTTI |
| RF-BIST fault injection | SM-05 | Safe State 3 | That cycle |
| CAN frame loss | SM-08 | Safe State 3 | Within timeout |
| Power-sequence disruption | SM-09 | Hold in reset | Immediate |

### 11.4 SOTIF (Performance-Limit) Validation

Events arising from performance limits, such as H-04 (ghost images) and H-05
(missed stationary objects), are handled by scenario-based detection-performance
evaluation in accordance with ISO 21448 (no failure ASIL is assigned).

### 11.5 Assumptions of Use

To achieve safety, the preconditions that the radar alone cannot implement but
that must be satisfied are made explicit.

- After maintenance / repair (bumper, painting, sensor replacement, etc.),
  perform a UDS-initiated **re-calibration** (axis alignment). Work for which
  re-calibration cannot be guaranteed is prohibited.
- The radar mounting position must be rigidly fixed, with a design that does not
  tolerate looseness or misinstallation.
- Bumper attenuation within the field of view must not exceed the specified
  upper limit (e.g., ≤ 5.3 dB loss at 6σ). Adding repaint, aftermarket covers,
  stickers, wiring, etc. within the field of view is prohibited.
- The fascia / bumper within the field of view must be free of damage (cracks,
  chips, scratches). Damaged parts must be replaced.
- Note that static loading conditions (occupants, cargo, fuel, towing, etc.) can
  affect axis alignment.

---

## 12. Project-Specific Activities

This document presents the safety concept as a platform design (SEooC); the
following activities **should be advanced and finalized according to a specific
production program (Item definition, OEM requirements, supplier
implementation)**. Each item is intended to replace the assumed values and
provisional design of this document with real data and verification, and is
managed by incorporating it into the project plan (safety plan).

| # | Activity | Content advanced in the project (input for finalization) |
|---|---------|--------------------------------------|
| 1 | Finalize the Item definition and S/E/C | Finalize the Item based on the target vehicle, mounting form, and operating conditions, and replace the assumed HARA S/E/C values through validation |
| 2 | Measure and finalize the FTTI | Derive the SG's FTTI from the higher-level system's safety requirements and vehicle dynamics, and finalize it by measurement |
| 3 | Quantitative safety analysis | Quantitatively verify the achievement of SPFM/LFM/PMHF by FTA/FMEDA using actual parts and actual DC |
| 4 | Implement safety mechanisms and their DC | Translate each safety mechanism (SM-01 through SM-11) into the project implementation, and estimate and verify the diagnostic coverage |
| 5 | SOTIF / cybersecurity evaluation | Establish evaluation plans for ISO 21448 (performance limits) and ISO/SAE 21434 (attacks), and carry them out for the target ODD |
| 6 | Complete traceability | Complete and maintain the FSR→TSR→HSR/SSR traceability, including down to the implementation and test artifacts |

> The above table is not carried out for open-radar-sim as an educational
> reference implementation (because it has no target vehicle). When applied to a
> real project, the intent is to plan and advance each activity starting from
> this document.

---

[↑ docs_en/README.md](../README.md)
