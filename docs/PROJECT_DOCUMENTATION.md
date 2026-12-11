# NeuroNav: Complete Project Documentation

**Document Style:** Plain Black-and-White Technical Reference  
**Project Scope:** Event-Driven Spiking Neural Network (SNN) Simulation, Hybrid Autonomous Navigation, Fixed-Point Quantization, Verilog RTL Verification, and 2D/3D Visualization  

---

## Table of Contents

1. [Project Overview (Plain-Language Summary)](#1-project-overview-plain-language-summary)
2. [System Architecture Diagram](#2-system-architecture-diagram)
3. [How the Simulation Works Step by Step](#3-how-the-simulation-works-step-by-step)
4. [Inside the Spiking Neural Network (SNN) Pipeline](#4-inside-the-spiking-neural-network-snn-pipeline)
5. [Navigation Controllers Compared](#5-navigation-controllers-compared)
6. [Training, INT8 Quantization, and Fixed-Point Hardware (RTL)](#6-training-int8-quantization-and-fixed-point-hardware-rtl)
7. [2D and 3D Visualization Engines](#7-2d-and-3d-visualization-engines)
8. [Benchmark Results and What They Mean](#8-benchmark-results-and-what-they-mean)
9. [Complete Project File and Module Directory](#9-complete-project-file-and-module-directory)
10. [Legacy Research Archive (`legacy_research/`)](#10-legacy-research-archive-legacy_research)
11. [Glossary of All Technical Terms](#11-glossary-of-all-technical-terms)
12. [How to Install and Run Everything](#12-how-to-install-and-run-everything)
13. [Known Limitations and Scientific Boundaries](#13-known-limitations-and-scientific-boundaries)

---

## 1. Project Overview (Plain-Language Summary)

**NeuroNav** is a software and hardware-prototyping testbed that studies how a small simulated robot (a **rover** or **drone**) can navigate from a starting point to a goal across obstacle-filled environments using a **brain-inspired neural network** called a **Spiking Neural Network (SNN)**.

In everyday terms, the project answers four practical engineering questions:

1. **Sensing to Spikes:** How can distance readings from a robot's front sensors be converted into electrical-style pulses ("spikes") instead of ordinary continuous numbers?
2. **Decision Making:** Can a tiny 4-neuron spiking network plus a linear classifier steer a robot safely around rocks, walls, trees, gates, and moving vehicles across 14 test environments?
3. **Recovery & Planning:** What happens when a simple reactive neural policy gets trapped in a dead end or maze? NeuroNav tests six increasingly capable controllers—ranging from pure rule-based safety to hybrid memory-fallback and map-building A\* planners.
4. **Hardware Readiness (INT8 & Verilog RTL):** Can the trained decision layer be compressed from 64-bit/32-bit decimal numbers down to lightweight **8-bit integers (INT8)** and **Q8.8 fixed-point arithmetic** so it can run on digital hardware (such as an **FPGA**), verified bit-for-bit in **Verilog**?

> **Important Scope Note:** NeuroNav is an experimental simulation and hardware-verification prototype. The robot physics, sensors, and neural network run in Python on a PC. The Verilog files verify fixed-point math in simulation (`iverilog`), not yet on a physical FPGA chip.

---

## 2. System Architecture Diagram

The diagrams below show how all parts of NeuroNav fit together—from offline dataset generation and model training, to live closed-loop navigation and 2D/3D display, down to Verilog hardware verification.

### 2.1 High-Level System Architecture (Monochrome Flowchart)

```mermaid
%%{init: {'theme': 'base', 'themeVariables': { 'primaryColor': '#ffffff', 'primaryTextColor': '#000000', 'primaryBorderColor': '#000000', 'lineColor': '#000000', 'secondaryColor': '#ffffff', 'tertiaryColor': '#ffffff', 'background': '#ffffff', 'mainBkg': '#ffffff', 'nodeBorder': '#000000', 'clusterBkg': '#ffffff', 'clusterBorder': '#000000', 'edgeLabelBackground': '#ffffff' }}}%%
flowchart TB
    subgraph OFFLINE["Offline Training, Quantization and Hardware Export Pipeline"]
        NB1["Notebook 01: Generate Dataset (6,300 samples, 7 inputs)"]
        NB2["Notebook 02: Train Logistic Regression (11 Spike+Rate Features)"]
        NB3["Notebook 03: INT8 Quantization and .mem / .npz Export"]
        VFP["verify_fixedpoint.py: Generate Q8.8 Test Vectors"]
        RTL["Verilog RTL (rtl/): readout.v + lif_neuron.v via Icarus Verilog"]

        NB1 -->|navigation_dataset.npz| NB2
        NB2 -->|navigation_readout.npz FP64| NB3
        NB3 -->|navigation_readout_int8.npz| VFP
        VFP -->|weights.hex, bias.hex, vectors.hex, expected.hex| RTL
    end

    subgraph SIM["Online Closed-Loop Navigation Core (neuronav/)"]
        ENV["Scenario Engine (core.py): 14 Scenarios, 120x72 World"]
        SENSE["Ray-Cast Sensor (5 Rays, MAX_RANGE=30) + Goal Bearing"]
        SNN["SNN Feature Extractor: SpikeEncoder (16 steps) + LIFLayer (4x7)"]
        CTRL["Controller Dispatch (controllers.py): 6 Navigation Modes"]
        MOTION["Motion and Collision Shield: advance() + 90-deg Slide Recovery"]

        ENV --> SENSE
        SENSE --> SNN
        SENSE --> CTRL
        SNN -->|11 features and spike counts| CTRL
        CTRL -->|Action: LEFT, FORWARD, RIGHT, REVERSE| MOTION
        MOTION -->|Updated Robot Pose| ENV
    end

    subgraph UI["Visualization and Evaluation Frontends"]
        GUI2D["2D Desktop Lab (run_gui.py): Tkinter + PIL Render + Live HUD"]
        VIS3D["3D Visualizer (run_3d.py): Panda3D Direct Scene"]
        BENCH["Benchmarks: benchmark.py, validate_phase32.py, run_phase4.py"]
    end

    NB3 -->|Loaded by LearnedNavigator| CTRL
    SIM --> GUI2D
    SIM --> VIS3D
    SIM --> BENCH
```

### 2.2 Print-Safe Plain-Text Architecture Diagram (ASCII)

```text
+------------------------------------------------------------------------------+
|                        OFFLINE TRAINING & RTL PIPELINE                       |
|                                                                              |
|  [NB 01: Data Gen] ---> [NB 02: LogReg] ---> [NB 03: INT8 Quantization]      |
|  (6,300 x 7 .npz)       (4x11 FP64 .npz)     (scale=0.0746, q in INT8)       |
|                                                       |                      |
|                                                       v                      |
|  [rtl/readout.v + tb_readout.v] <--- .hex --- [verify_fixedpoint.py]        |
|  (100/100 Q8.8 vectors PASS)                  (Q8.8 fixed-point vectors)     |
+-------------------------------------------------------|----------------------+
                                                        | loads weights
                                                        v
+------------------------------------------------------------------------------+
|                       ONLINE SIMULATION LOOP (tick_controller)               |
|                                                                              |
|  +--------------------+     5 ray distances     +-------------------------+  |
|  |  Scenario World    | ----------------------> |  SpikeEncoder (16x7)    |  |
|  |  (120 x 72 units,  |                         |  + LIFLayer (4x7, 0.82) |  |
|  |   14 scenarios)    |     goal_angle, dist    +-------------------------+  |
|  +--------------------+ -----------------+                  |                |
|            ^                             |                  | 4 spike counts |
|            |                             v                  v + 7 rates      |
|  +--------------------+        +------------------------------------------+  |
|  | advance() Physics  | <----- |         Active Controller (1 of 6)       |  |
|  | + 90-deg Slide     | action | baseline | trained | hybrid | memory |   |  |
|  |   Collision Shield |        | planner_hybrid | sensor_planner          |  |
|  +--------------------+        +------------------------------------------+  |
+---------------------------------------|--------------------------------------+
                                        | state & telemetry
          +-----------------------------+-----------------------------+
          v                             v                             v
+--------------------+      +----------------------+      +--------------------+
| 2D Lab (run_gui.py)|      | 3D View (run_3d.py)  |      | CSV Benchmarks     |
| Tkinter + PIL      |      | Panda3D Direct       |      | phase32 / phase4   |
+--------------------+      +----------------------+      +--------------------+
```

### Architecture Layers Summary

| Layer | Directory / Files | Responsibility |
| :--- | :--- | :--- |
| **Simulation Physics & SNN Core** | `neuronav/core.py` | Defines the 120×72 arena, 14 procedural scenarios, ray-cast range sensor, `SpikeEncoder`, `LIFLayer`, `SNNNavigator`, rule-based `Navigator`, and collision handling. |
| **Controller Factory** | `neuronav/controllers.py` | Uniform interface (`create_controller`, `tick_controller`) shared by 2D GUI, 3D viewer, and benchmarks. |
| **Learned & Hybrid Supervisors** | `neuronav/learned.py` | Implements `LearnedNavigator` (trained readout + safety shield), `HybridNavigator` (stall recovery), and `MemoryHybridNavigator` (visited-cell loop escape). |
| **Path Planners** | `neuronav/planner.py`, `neuronav/sensor_map.py`, `neuronav/sensor_planner.py` | Implements grid-based A\* routing: `PlannerHybridNavigator` (uses known map) and `SensorPlannerNavigator` (builds map only from 5 range sensors). |
| **Visualization Frontends** | `neuronav/gui.py`, `neuronav/render.py`, `run_gui.py`, `run_3d.py` | Interactive 2D Tkinter/PIL dashboard and 3D Panda3D visualizer. |
| **Offline Training & Experiments** | `notebooks/01`–`07`, `models/*.npz` | Dataset generation, Logistic Regression training, INT8 export, and diagnostic plots. |
| **Hardware Description (RTL)** | `rtl/*.v`, `rtl/*.hex`, `verify_fixedpoint.py` | Combinational Q8.8 readout (`readout.v`), sequential LIF neuron (`lif_neuron.v`), and deterministic Verilog testbenches. |

---

## 3. How the Simulation Works Step by Step

Every simulation step advances time by `dt = 0.16` seconds (in `run_3d.py`, scaled by `DT_SCALE = 0.35` for comfortable visual speed).

### 3.1 Closed-Loop Execution Sequence

```mermaid
%%{init: {'theme': 'base', 'themeVariables': { 'actorBkg': '#ffffff', 'actorBorder': '#000000', 'actorTextColor': '#000000', 'signalColor': '#000000', 'signalTextColor': '#000000', 'noteBkgColor': '#ffffff', 'noteBorderColor': '#000000', 'noteTextColor': '#000000', 'activationBkgColor': '#ffffff', 'activationBorderColor': '#000000' }}}%%
sequenceDiagram
    participant Loop as tick_controller()
    participant Env as Scenario Obstacles
    participant Nav as Active Controller
    participant Sens as Sensor & Goal Math
    participant Phys as advance() Motion Engine

    Loop->>Env: 1. obstacle.step(dt) (move vehicles/drones)
    opt Privileged Map Planner only
        Loop->>Nav: 2a. observe_environment(robot, sc)
    end
    opt Sensor Map Planner only
        Loop->>Nav: 2b. observe_pose(robot, goal)
    end
    Loop->>Sens: 3. sense(robot, obstacles) -> 5 ray distances
    Loop->>Sens: 4. goal_bearing(robot, goal) -> (goal_angle, goal_distance)
    Loop->>Nav: 5. decide(distances, goal_angle, goal_distance)
    Nav-->>Loop: action in {LEFT, FORWARD, RIGHT, REVERSE} + telemetry info
    Loop->>Phys: 6. advance(robot, action, dt, obstacles)
    Phys-->>Loop: (old_pose, blocked_flag)
    opt Feedback-aware Controllers
        Loop->>Nav: 7. observe(robot, blocked_flag, goal)
    end
    Loop->>Loop: 8. Check reached = dist(robot, goal) <= goal.radius (3.0)
```

### 3.2 World Geometry and Sensors

- **Arena Size:** `W = 120.0`, `H = 72.0` units. The robot starts at `(7.0, 36.0)` facing `0.0` radians (rightward along `+X`), and the goal is at `(113.0, 36.0)` with goal radius `5.0` (though `Goal` dataclass defaults to `3.0`, `scenario()` sets `Goal(W-7, gy, 5.0)`).
- **Robot Kinematics:**
  - Radius = `2.2`, default speed = `3.2`, turn rate = `1.55 rad/s`.
  - `FORWARD`: moves straight at `1.0 * speed`.
  - `LEFT` / `RIGHT`: turns `+turn_rate * dt` or `-turn_rate * dt` and moves forward at `0.86 * speed`.
  - `REVERSE`: moves backward at `-0.65 * speed`.
  - **Collision Shield (`advance`):** Before committing `(nx, ny)`, `collision()` checks every active obstacle. If a collision would occur, `blocked = True`, the robot does **not** move into the obstacle; instead it probes 90 degrees left and 90 degrees right (`1.2` units out) and turns toward free space.
- **5-Ray Range Sensor (`SENSOR_ANGLES`):**
  - Five rays cast at relative angles: `+55 deg (LF)`, `+28 deg (L)`, `0 deg (C)`, `-28 deg (R)`, `-55 deg (RF)`.
  - Each ray checks intersections against arena boundary walls (`ray_wall`), rectangular walls/gates (`ray_aabb`), and circular rocks/trees/vehicles (`ray_circle`), clamped to `[0.0, 30.0]`.

### 3.3 The 14 Built-In Scenarios

| # | Scenario Name | Environment Features |
|---|---|---|
| 1 | **Open Field** | Empty arena; direct path to goal. |
| 2 | **Obstacle Ahead** | Two large rocks blocking the center lane. |
| 3 | **Left Blockage** | Large rock on upper/left path, smaller rock lower/right. |
| 4 | **Right Blockage** | Mirror of Left Blockage. |
| 5 | **Slalom Rocks** | 8 alternating rocks forcing an S-curve weave. |
| 6 | **Narrow Corridor** | Top and bottom walls forming a central tunnel. |
| 7 | **Dead End** | Central wall block flanked by rocks requiring early detour. |
| 8 | **Moving Vehicles** | 3 horizontally oscillating dynamic vehicles (`vx = ±2.5`). |
| 9 | **Cross Traffic** | 2 vertically moving vehicles (`vy = +2.8, -2.2`) plus rocks. |
| 10 | **Forest Trail** | Winding corridor of 18 circular trees. |
| 11 | **Warehouse Aisles** | Long vertical shelves and horizontal cross-bars. |
| 12 | **Cluttered Yard** | 14 procedurally placed rocks and crates (seed 7). |
| 13 | **Dynamic Maze** | 4 vertical wall/gate baffles with alternating gaps + 2 moving vehicles. |
| 14 | **Twin Gates** | Offset wall barriers forming two staggered passageways. |

---

## 4. Inside the Spiking Neural Network (SNN) Pipeline

Unlike standard neural networks that pass floating-point numbers through smooth activation functions (like ReLU or Sigmoid), NeuroNav's front end encodes distances into **binary spike trains** over a 16-step discrete time window and integrates them in **Leaky Integrate-and-Fire (LIF)** neurons.

```mermaid
%%{init: {'theme': 'base', 'themeVariables': { 'primaryColor': '#ffffff', 'primaryTextColor': '#000000', 'primaryBorderColor': '#000000', 'lineColor': '#000000', 'secondaryColor': '#ffffff', 'tertiaryColor': '#ffffff', 'background': '#ffffff', 'mainBkg': '#ffffff', 'nodeBorder': '#000000', 'clusterBkg': '#ffffff', 'clusterBorder': '#000000' }}}%%
flowchart LR
    IN["Raw Inputs (7): d0..d4, goal_angle, goal_dist"]
    ENC["SpikeEncoder (16 steps): urgency + goal_left/right"]
    SPK["Binary Spike Matrix (16 x 7 of 0/1)"]
    LIF["LIFLayer (4 neurons, 4x7 weights, leak=0.82, thresh=1.8)"]
    FEAT["11 Features: 4 Spike Counts/16 + 7 Rates"]
    LIN["Linear Readout: W (4x11) * feat + b (4)"]
    OUT["Action Proposal: LEFT, FORWARD, RIGHT, REVERSE"]

    IN --> ENC --> SPK --> LIF --> FEAT --> LIN --> OUT
    ENC -->|7 rates| FEAT
```

### Mathematical Details of Each Stage

1. **Spike Encoding (`SpikeEncoder.encode`):**
   - Obstacle proximity urgency for each of the 5 rays:
     $$u_i = \text{clip}\left(1 - \frac{d_i}{30.0}, 0, 1\right)^{1.35}$$
     Closer obstacles produce higher urgency (nonlinearly boosted by exponent `1.35`).
   - Goal direction cues:
     $$g_L = \text{clip}\left(\frac{\text{goal\_angle}}{\pi/2}, 0, 1\right), \quad g_R = \text{clip}\left(\frac{-\text{goal\_angle}}{\pi/2}, 0, 1\right)$$
   - These 7 continuous rates $r \in [0, 0.92]$ are converted into a deterministic `(16, 7)` spike train where channel $j$ emits $n = \text{round}(r_j \times 16)$ ones at the start of the window.

2. **LIF Neuron Dynamics (`LIFLayer.run`):**
   - Four output neurons correspond to `[LEFT, FORWARD, RIGHT, REVERSE]`.
   - Hand-designed `(4, 7)` synaptic weight matrix `SNNNavigator.base` excites turning away from blocked sensors and toward the goal, while strongly inhibiting `FORWARD` when the center sensor detects an obstacle (`-1.60`).
   - At each of the 16 timesteps $t$:
     $$v[t] = 0.82 \cdot v[t-1] + W_{\text{base}} \cdot s[t]$$
     $$\text{spike}[t] = \begin{cases} 1 & \text{if } v[t] \ge 1.8 \\ 0 & \text{otherwise} \end{cases}$$
     If a neuron fires, its membrane potential resets immediately to `0.0`.
   - Quantization option (`SNNNavigator.quantize`): when `precision='INT8'`, `W_base` is quantized symmetrically to `[-127, 127]` and rescaled before running the LIF layer.

3. **Trained Linear Readout (`LearnedNavigator`):**
   - Rather than relying purely on the fixed hand-tuned weights, `LearnedNavigator` concatenates:
     - 4 normalized spike counts (`counts / 16.0`), and
     - 7 encoder firing rates (`rates`),
     forming an **11-element feature vector**.
   - It computes `logits = W @ features + b` using weights `(4, 11)` and bias `(4,)` trained via Logistic Regression, and picks `argmax(logits)` as the `trained_proposal`.

---

## 5. Navigation Controllers Compared

NeuroNav provides six selectable controllers (`neuronav/controllers.py`). Understanding their differences is central to interpreting the project's results.

```mermaid
%%{init: {'theme': 'base', 'themeVariables': { 'primaryColor': '#ffffff', 'primaryTextColor': '#000000', 'primaryBorderColor': '#000000', 'lineColor': '#000000', 'secondaryColor': '#ffffff', 'tertiaryColor': '#ffffff', 'background': '#ffffff', 'mainBkg': '#ffffff', 'nodeBorder': '#000000', 'clusterBkg': '#ffffff', 'clusterBorder': '#000000' }}}%%
flowchart TD
    BASE["1. baseline (Navigator): Rule scoring + SNN evidence + avoid_dir gate"]
    TRAIN["2. trained (LearnedNavigator): 4x11 Readout + Hard Safety Supervisor"]
    HYB["3. hybrid (HybridNavigator): Trained + reversible baseline stall recovery"]
    MEM["4. memory_hybrid (MemoryHybridNavigator): 5x5 cell revisit memory + permanent fallback"]
    PLAN["5. planner_hybrid (PlannerHybridNavigator): Privileged full-map A* + SNN diagnostics"]
    SENS["6. sensor_planner (SensorPlannerNavigator): 5-ray SensorMap A* + SNN diagnostics"]

    BASE -. fallback target .-> HYB
    BASE -. fallback target .-> MEM
    TRAIN --> HYB
    TRAIN --> MEM
    TRAIN --> PLAN
    TRAIN --> SENS
```

### 5.1 Sensor-Map A\* Exploration Loop (`sensor_planner`)

```mermaid
%%{init: {'theme': 'base', 'themeVariables': { 'primaryColor': '#ffffff', 'primaryTextColor': '#000000', 'primaryBorderColor': '#000000', 'lineColor': '#000000', 'secondaryColor': '#ffffff', 'tertiaryColor': '#ffffff', 'background': '#ffffff', 'mainBkg': '#ffffff', 'nodeBorder': '#000000' }}}%%
flowchart LR
    POSE["Robot Pose (x, y, angle) + 5 Ray Distances"] --> RAY["Ray Trace onto 2.0-unit Grid: -1 Free, 0 Unknown, 1 Occupied"]
    RAY --> INF["Inflate Occupied Cells by clearance=3.2"]
    INF --> ASTAR["Weighted 8-Neighbor A* (2.5x penalty on Unknown cells)"]
    ASTAR --> STEER["Steer Toward Lookahead Waypoint (LEFT / FORWARD / RIGHT)"]
    STEER --> SHIELD["Front Safety Check (if center < 3.0, turn toward clearer side)"]
```

### Controller Comparison Table

| Controller Key | Uses SNN for Steering? | Uses Privileged Obstacle Map? | Path Planning? | Behavior When Stuck |
| :--- | :--- | :--- | :--- | :--- |
| **`baseline`** | Partial (adds SNN spike counts to hand-written clearance/goal scores) | No | No (reactive) | Reverses for 10 steps and commits to clearer side (`avoid_dir`). |
| **`trained`** | **Yes** (primary proposal from 4×11 readout, shielded by safety rules) | No | No (reactive) | Hard safety supervisor overrides when center `< 14` or blocked `< 5.5`. |
| **`hybrid`** | **Yes** (until stalled) | No | No (reactive) | Switches to `baseline` for ≥120 steps if blocked 6× or <2.5 progress in 45 steps; can return to `trained`. |
| **`memory_hybrid`** | **Yes** (until loop detected) | No | Quantized visit table (5×5 cells) | Detects ≥4 revisits in last 35 steps or stall, then **permanently** hands off to `baseline` for the episode. |
| **`planner_hybrid`** | No (SNN runs for diagnostic logging only) | **Yes** (reads `sc.obstacles`) | **Yes** (8-connected A\* on 2.0-unit static grid) | Replans on blocked motion; avoids moving vehicles via runtime shield. |
| **`sensor_planner`** | No (SNN runs for diagnostic logging only) | No (only 5 range rays + simulator pose + goal XY) | **Yes** (incremental `SensorMap` + A\* every 12 ticks or on block) | Marks ray-traced free (`-1`) and hit (`1`) cells, inflates obstacles by `3.2`, penalizes unknown (`0`) cells by `2.5x`. |

---

## 6. Training, INT8 Quantization, and Fixed-Point Hardware (RTL)

### 6.1 Offline Training & Quantization Flow

1. **Dataset Creation (`notebooks/01_generate_navigation_data.ipynb`):**
   - Samples `450` random robot poses per scenario across all 14 scenarios (`14 × 450 = 6,300` samples, RNG seed `21`).
   - Records 7 features `[d0, d1, d2, d3, d4, goal_angle, goal_distance]` and assigns rule-teacher labels (`0=LEFT, 1=FORWARD, 2=RIGHT, 3=REVERSE`).
   - Saves `models/navigation_dataset.npz`.
2. **Linear Readout Training (`notebooks/02_train_spiking_readout.ipynb`):**
   - Passes all 6,300 samples through `SNNNavigator(precision='FP32', seed=7)` to extract the 11-dimensional vector `[4 normalized spike counts, 7 encoder rates]`.
   - Splits 75%/25% stratified and fits scikit-learn `LogisticRegression(max_iter=1200, class_weight='balanced')`.
   - Saves FP64 weights `W (4, 11)` and `b (4,)` to `models/navigation_readout.npz`.
3. **Symmetric INT8 Quantization (`notebooks/03_int8_and_fpga_export.ipynb`):**
   - Computes single global scale factor:
     $$\text{scale} = \frac{\max(|W|)}{127.0} \approx 0.0746088$$
   - Quantizes weights to signed 8-bit integers:
     $$q = \text{clip}(\text{round}(W / \text{scale}), -127, 127) \in \text{INT8}$$
   - Saves `q`, `scale`, reconstructed `W = q * scale`, and `b` to `models/navigation_readout_int8.npz`, and exports two's-complement hex weights to `rtl/readout_weights.mem`.

### 6.2 Fixed-Point Hardware Verification (Verilog RTL)

NeuroNav includes two Verilog modules under `rtl/` to verify hardware-compatible arithmetic:

1. **`rtl/readout.v` (Combinational Q8.8 Readout Classifier):**
   - **Inputs:** `features[175:0]` packing 11 unsigned **Q8.8** fixed-point values (`round(feature * 256)`, 16 bits each).
   - **Parameters/ROM:** Loads 44 signed 8-bit weights (`rtl/weights.hex`) and 4 signed 32-bit biases (`rtl/bias.hex`, scaled as `round(b * 256 / scale)`).
   - **Operation:** Computes 4 signed 32-bit dot products (`scores[i] = bias[i] + sum_j(weight * feature_j)`) and selects `action[1:0]` with the highest score (`argmax`).
   - **Verification (`verify_fixedpoint.py` + `rtl/tb_readout.v`):** Generates 100 deterministic random Q8.8 test vectors (`rtl/vectors.hex`) and expected labels (`rtl/expected.hex`) using identical integer arithmetic. The testbench asserts **100/100 exact match**.

2. **`rtl/lif_neuron.v` (Clocked Single-Neuron LIF Demonstrator):**
   - **Parameters:** `WIDTH=16`, `LEAK_SHIFT=3` (implements decay factor $1 - 2^{-3} = 1 - 0.125 = 0.875$ using a bit-shift instead of a hardware multiplier), `THRESHOLD=128`.
   - **Update Rule:**
     $$\text{next\_v} = \text{membrane} - (\text{membrane} \ggg 3) + \text{synaptic\_current}$$
     On rising clock edge (`posedge clk`), if `valid` and `next_v >= 128`, emits `spike <= 1` and resets `membrane <= 0`; otherwise stores `membrane <= next_v`.
   - **Verification (`rtl/tb_lif_neuron.v`):** Drives `synaptic_current = 60` for 20 clock cycles and checks that spikes are emitted.

```mermaid
%%{init: {'theme': 'base', 'themeVariables': { 'primaryColor': '#ffffff', 'primaryTextColor': '#000000', 'primaryBorderColor': '#000000', 'lineColor': '#000000', 'secondaryColor': '#ffffff', 'tertiaryColor': '#ffffff', 'background': '#ffffff', 'mainBkg': '#ffffff', 'nodeBorder': '#000000' }}}%%
flowchart LR
    M["navigation_readout_int8.npz: q (INT8 4x11), b (FP64), scale"] --> V["verify_fixedpoint.py: Scale bias + Sample 100 Q8.8 inputs"]
    V --> H1["weights.hex and bias.hex"]
    V --> H2["vectors.hex and expected.hex"]
    H1 --> DUT["rtl/readout.v: Combinational MAC + Argmax"]
    H2 --> TB["rtl/tb_readout.v: Icarus Verilog Simulation"]
    DUT --> TB
    TB --> PASS["PASS: 100/100 vectors match"]
```

---

## 7. 2D and 3D Visualization Engines

NeuroNav has two interactive visual frontends that share the exact same simulation physics via `neuronav/controllers.py`:

### 7.1 2D Lab (`run_gui.py` / `neuronav/gui.py`)
- **Tech Stack:** Python `tkinter` + `Pillow` (PIL) + `NumPy`.
- **Features:**
  - Three-panel layout: Simulation Controls (left), Textured Procedural Terrain Arena (center), Live Neuromorphic Telemetry (right).
  - Supports switching both **Rover** and **Drone**, **FP32** and **INT8**, all **6 controllers**, speed slider (`1.0`–`6.0`), Run / Pause / Reset / Single-Step, and interactive mouse-click obstacle placement (adds rocks directly onto the canvas).
  - Displays live action decision, override reason, all 5 sensor readings (`LF, L, C, R, RF` in cm), 4 LIF spike counts, and final membrane potentials (`N1..N4`).

### 7.2 3D Visualizer (`run_3d.py`)
- **Tech Stack:** Originally written with **Ursina** (`README_3D.md`), later migrated in `run_3d.py` to **Panda3D direct** (`direct.showbase.ShowBase`) with procedural `GeomVertexData` / `GeomTriangles` cubes, spheres, and ground rings so colors render reliably without Ursina's shader/texture issues.
- **Visual Features:**
  - Pink rover chassis with cabin, windscreen, bumper, antenna + cyan tip, 4 wheels + hubs, and a dynamic pink point light.
  - Pulsing/rotating green goal marker, fading breadcrumb trail, 5 cyan/red proximity sensor rays, and 3 camera modes (`C` key: angled follow, overhead top-down, chase cam).
  - Slowed simulation step (`DT_SCALE = 0.35`) for clear real-time viewing.
- **Note on Current `run_3d.py` Status:** Line 182 currently contains `self.render.setShadowCaster(self._sun_np, 1024, 1024)`, which raises an `AttributeError` at startup because `setShadowCaster` is a method on `DirectionalLight` (already called on line 233), not on `NodePath`. Removing line 182 restores startup.

---

## 8. Benchmark Results and What They Mean

The repository includes deterministic benchmark outputs (`seed = 7`, `steps = 750`, `dt = 0.16`, `precision = INT8`) in `phase32_results.csv` and `phase4_sensor_results.csv`:

| Controller | Scenarios Solved | Mean Steps | Total Blocked Events | Total Safety Overrides | Mean LIF Spikes | Notes |
|---|---:|---:|---:|---:|---:|---|
| **`baseline`** | **14 / 14** | 337.71 | 154 | 0 | 1.567 | Reliable rule-based baseline, though slower and bumps more often (154 blocked attempts). |
| **`trained`** | **13 / 14** | 254.93 | 39 | 165 | 1.072 | Much faster & smoother on 13 scenarios, but loops and fails in **Dynamic Maze** (final dist 65.48). |
| **`hybrid`** | **13 / 14** | 256.79 | 46 | 66 | 1.086 | Escapes Cluttered Yard stalls cleanly, still fails **Dynamic Maze** (final dist 63.19). |
| **`memory_hybrid`** | **13 / 14** | 353.79 | 154 | 2 | 1.609 | Improves Dynamic Maze final distance from 65.48 to 21.66, but hits 750-step limit before goal. |
| **`planner_hybrid`** | **14 / 14** | 212.00 | 24 | 544 | 0.945 | Fastest path (privileged full-map A\* reference); SNN only runs for diagnostics. |
| **`sensor_planner`** | **14 / 14** | 226.07 | 20 | 638 | 0.959 | Solves all 14 scenarios using only 5 rays + pose to build an incremental occupancy grid for A\*. |

> **What "Blocked Motion Events" Means:** In `neuronav/core.py`, the `collisions` / `blocked_motion_events` metric counts how many times `advance()` **prevented** the robot from stepping into an obstacle and triggered the 90-degree slide recovery—not physical wall penetration.

---

## 9. Complete Project File and Module Directory

### Core Python Package (`neuronav/`)
- `neuronav/__init__.py` — Package marker.
- `neuronav/core.py` — World constants (`W=120, H=72, MAX_RANGE=30`), `Obstacle`, `Goal`, `Robot`, `Scenario`, 14 scenarios, ray-casting (`ray_circle`, `ray_aabb`, `ray_wall`, `cast_ray`, `sense`), `collision`, `goal_bearing`, `SpikeEncoder`, `LIFLayer`, `SNNNavigator`, `Navigator`, `advance`, `simulate`.
- `neuronav/controllers.py` — `CONTROLLERS` tuple, `create_controller()`, `tick_controller()`.
- `neuronav/learned.py` — `LearnedNavigator`, `HybridNavigator`, `MemoryHybridNavigator`.
- `neuronav/planner.py` — `PlannerHybridNavigator` (privileged static-map A\*).
- `neuronav/sensor_map.py` — `SensorMap` (incremental 2.0-unit occupancy grid, obstacle inflation, weighted A\*).
- `neuronav/sensor_planner.py` — `SensorPlannerNavigator` (sensor-only map exploration).
- `neuronav/gui.py` — `NeuroNavApp` (2D Tkinter + PIL interactive simulator).
- `neuronav/render.py` — Standalone Pillow frame renderer (`terrain()`, `frame()`) for offline image export.

### Top-Level Runners, Benchmarks & Verification
- `run_gui.py` — Launches the 2D Tkinter lab (`neuronav.gui.main()`).
- `run_3d.py` — Launches the 3D Panda3D visualizer (`NeuroNav3D`).
- `benchmark.py` — Runs `baseline` across all 14 scenarios (`--steps`, `--precision`) -> `benchmark_results.csv`.
- `compare_controllers.py` — Compares `baseline` vs `trained` -> `controller_comparison.csv`.
- `validate_phase32.py` — Reproduces the 5-controller Phase 3.2 sweep -> `phase32_results.csv`.
- `run_phase4.py` — Evaluates `sensor_planner` across all 14 scenarios -> `phase4_sensor_results.csv`.
- `verify_fixedpoint.py` — Exports `weights.hex`, `bias.hex`, `vectors.hex`, `expected.hex` for Q8.8 RTL testing.

### Notebooks, Models, RTL & Tests
- `notebooks/01_generate_navigation_data.ipynb` — Generates `models/navigation_dataset.npz`.
- `notebooks/02_train_spiking_readout.ipynb` — Trains `models/navigation_readout.npz`.
- `notebooks/03_int8_and_fpga_export.ipynb` — Quantizes to `models/navigation_readout_int8.npz` & `rtl/readout_weights.mem`.
- `notebooks/04_navigation_benchmark.ipynb` — Baseline benchmark notebook.
- `notebooks/05_compare_trained_vs_baseline.ipynb` — Phase 3 comparison notebook.
- `notebooks/06_adaptive_recovery_diagnostics.ipynb` — Phase 3.1 recovery analysis.
- `notebooks/07_phase32_controller_evaluation.ipynb` — Phase 3.2 controller evaluation.
- `rtl/lif_neuron.v`, `rtl/tb_lif_neuron.v` — Signed 16-bit integer LIF neuron and testbench.
- `rtl/readout.v`, `rtl/tb_readout.v` — Combinational 4×11 Q8.8 readout and 100-vector testbench (`readout_test.vvp`).
- `rtl/run_iverilog_windows.bat` — Windows batch helper for `lif_neuron` simulation.
- `tests/test_core.py` — 5 pytest unit tests covering scenarios, sensors, spike encoding, LIF layer, and Open Field simulation.
- `requirements.txt`, `setup_windows.bat`, `run_windows.bat`, `jupyter_windows.bat` — Environment setup and launch helpers.

---

## 10. Legacy Research Archive (`legacy_research/`)

The `legacy_research/` directory preserves an earlier web-based prototype (**NeuroNav Research Lab**, built in React + Vite + Three.js and deployed to Vercel) along with unexecuted Google Colab templates:

- `01_snn_mnist_training_colab.ipynb` & `02_fpga_digital_twin_simulation_colab.ipynb` — Original Colab templates exploring MNIST classification and conceptual FPGA digital-twin modeling.
- `RESEARCH_TECHNICAL_GUIDE.md` & `VALIDATION_REPORT.md` — Detailed engineering notes documenting the single-neuron integer contract (`beta_q = 243`, `threshold = 128`, 16-bit saturation), analytical cycle/storage estimates, and Playwright browser tests from that web deliverable.

These files are kept for historical reference and are separate from the active Python/Verilog navigation system in `neuronav/` and `rtl/`.

---

## 11. Glossary of All Technical Terms

| Term | Plain-English Explanation | Exact Role in NeuroNav |
|---|---|---|
| **SNN (Spiking Neural Network)** | A neural network inspired by biological brains where neurons communicate via discrete pulses ("spikes") over time rather than continuous numbers. | `SpikeEncoder` + `LIFLayer` run a 16-step spiking simulation on every navigation tick. |
| **LIF (Leaky Integrate-and-Fire)** | A neuron model whose internal voltage ("membrane potential") rises when inputs arrive, leaks slightly every step, and resets to zero after firing a spike. | Implemented in floating point in `LIFLayer` (`leak=0.82, threshold=1.8`) and in integer Verilog in `rtl/lif_neuron.v`. |
| **Membrane Potential (`v`)** | The internal charge/voltage stored inside a neuron before it fires. | Tracked across 16 steps in `LIFLayer` and displayed live in the 2D GUI (`N1..N4`). |
| **Leak / Decay Factor** | How much of the previous step's charge survives to the next step (e.g., `0.82` means 18% leaks away each step). | `0.82` in Python `LIFLayer`; `1 - 1/8 = 0.875` via `>>> 3` bit-shift in `rtl/lif_neuron.v`. |
| **Firing Threshold** | The voltage level a neuron must reach to emit an output spike (`1`). | `1.8` in Python `LIFLayer`; `128` in `rtl/lif_neuron.v`. |
| **Spike Encoding / Rate Coding** | Turning ordinary sensor numbers (like distances) into sequences of `0`s and `1`s where larger/more urgent values emit more `1`s. | `SpikeEncoder` maps 5 ray distances and 2 goal cues into a `(16, 7)` binary spike matrix. |
| **Linear Readout / Logistic Regression** | A lightweight single-layer classifier (`W * features + b`) trained to map neuron activity to steering decisions. | 4×11 matrix trained in Notebook 02 on normalized spike counts and encoder rates. |
| **Logits & Argmax** | Raw unnormalized scores (`logits`) for each possible action; `argmax` simply picks the action with the highest score. | Outputs one of 4 actions: `LEFT (0)`, `FORWARD (1)`, `RIGHT (2)`, `REVERSE (3)`. |
| **FP32 / FP64** | Standard 32-bit or 64-bit floating-point decimal numbers used on CPUs/GPUs. | Used during training (`navigation_readout.npz`) and FP32 evaluation mode. |
| **INT8 Quantization** | Compressing decimal weights into small 8-bit signed integers (`-127` to `+127`) to save memory and simplify chip hardware. | Applied in Notebook 03 with symmetric scale `0.0746088` -> `navigation_readout_int8.npz`. |
| **Q8.8 Fixed-Point** | Representing fractional numbers as integers where 8 bits hold the integer part and 8 bits hold the fraction (i.e., multiplied by `2^8 = 256`). | Used by `verify_fixedpoint.py` and `rtl/readout.v` so fractional features work in integer hardware. |
| **Two's Complement** | Standard binary format for storing negative and positive integers in hardware registers and `.hex` memory files. | Used in `rtl/weights.hex`, `rtl/readout_weights.mem`, and `rtl/bias.hex`. |
| **RTL (Register-Transfer Level)** | Hardware design code (such as Verilog) describing how digital signals flow between registers and logic gates on every clock cycle. | `rtl/readout.v` and `rtl/lif_neuron.v`. |
| **Combinational vs. Clocked Logic** | Combinational logic (`always @*`) computes outputs immediately from inputs; clocked logic (`always @(posedge clk)`) updates state on clock ticks. | `readout.v` is combinational; `lif_neuron.v` updates `membrane` and `spike` on `posedge clk`. |
| **Testbench (`tb_*.v`) & Icarus Verilog** | A simulation harness that feeds test vectors to a hardware module (`dut`) and checks outputs using `iverilog` and `vvp`. | `tb_readout.v` verifies 100/100 Q8.8 vectors; `tb_lif_neuron.v` tests spiking behavior. |
| **Pose** | A robot's exact position and orientation: `(x, y, angle)`. | `Robot.pose()` in `neuronav/core.py`. |
| **Ray Casting & AABB** | Shooting virtual straight lines ("rays") from the robot to measure distance to circles (rocks/trees) or Axis-Aligned Bounding Boxes (walls/gates). | `cast_ray()`, `ray_circle()`, `ray_aabb()`, and `sense()` in `neuronav/core.py`. |
| **Goal Bearing** | The angle difference (`[-pi, +pi]`) between where the robot is currently facing and the straight-line direction to the goal. | Computed by `goal_bearing()` in `neuronav/core.py`. |
| **Safety Supervisor / Collision Shield** | Explicit rule-based checks that override a neural network's action when an obstacle is dangerously close or a collision is imminent. | Implemented inside `LearnedNavigator.decide()` and `advance()`. |
| **Occupancy Grid** | A 2D grid dividing the world into square cells marked as free (`-1`), unknown (`0`), or occupied (`1`). | `SensorMap` in `neuronav/sensor_map.py` (2.0-unit resolution). |
| **Obstacle Inflation** | Expanding mapped obstacle cells outward by the robot's safety radius so paths don't graze walls. | `SensorMap.inflated()` pads occupied cells by `clearance = 3.2`. |
| **A\* (A-Star) Pathfinding** | A classic shortest-path graph search algorithm that combines distance traveled so far (`g`) with estimated remaining distance to goal (`h`). | Used in `PlannerHybridNavigator` (known map) and `SensorMap.path()` (sensor-built map with `2.5x` unknown penalty). |
| **Privileged Map Data** | Information directly read from the simulator's internal obstacle list (`sc.obstacles`) rather than measured by sensors. | Used by `planner_hybrid` as an upper-bound reference; **not** used by `sensor_planner` or the SNN controllers. |
| **Hysteresis / Cooldown** | Waiting for sustained progress or a minimum step count before switching controllers back, preventing rapid back-and-forth oscillation. | `HybridNavigator` uses `min_recovery_steps=120`, `release_progress=10.0`, and `cooldown_steps=100`. |
| **Digital Twin** | A software simulation model designed to mirror the behavior of a physical or hardware system. | Referenced in the 2D GUI subtitle and `legacy_research` FPGA architecture models. |

---

## 12. How to Install and Run Everything

Open Windows PowerShell or CMD inside `C:\Users\Isha\Neuro Nav`:

### Setup Virtual Environment
```powershell
setup_windows.bat
# Or manually:
py -3 -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
```

### Run Interactive Visualizations
```powershell
# 2D Tkinter Neuromorphic Lab (all 6 controllers, rover/drone, FP32/INT8)
.venv\Scripts\python.exe run_gui.py

# 3D Panda3D Visualizer (after removing unused line 182 setShadowCaster call)
.venv\Scripts\python.exe run_3d.py
```

### Run Automated Tests & Benchmarks
```powershell
# Core unit tests
.venv\Scripts\pytest tests\test_core.py

# Baseline benchmark
.venv\Scripts\python.exe benchmark.py --steps 500 --precision FP32

# Phase 3.2 full 5-controller comparison
.venv\Scripts\python.exe validate_phase32.py

# Phase 4 sensor-only occupancy planner
.venv\Scripts\python.exe run_phase4.py
```

### Run Fixed-Point & Verilog RTL Verification
```powershell
# Generate Q8.8 hex vectors
.venv\Scripts\python.exe verify_fixedpoint.py

# Simulate combinational readout RTL (requires Icarus Verilog)
iverilog -g2012 -o readout_test.vvp rtl\readout.v rtl\tb_readout.v
vvp readout_test.vvp

# Simulate LIF neuron RTL
iverilog -g2012 -o lif_test.vvp rtl\lif_neuron.v rtl\tb_lif_neuron.v
vvp lif_test.vvp
```

---

## 13. Known Limitations and Scientific Boundaries

1. **Not End-to-End SNN Training:** The `LIFLayer` uses fixed hand-designed `(4, 7)` weights as a feature extractor. Only the final `(4, 11)` linear classifier (`LogisticRegression`) is trained on rule-teacher labels.
2. **A\* Drives the Top-Performing Planners:** Both `planner_hybrid` and `sensor_planner` achieve 14/14 success using A\* pathfinding; the SNN runs alongside them solely for diagnostic spike/telemetry logging.
3. **Ground-Truth Pose in `sensor_planner`:** `SensorMap` builds obstacle maps solely from the 5 simulated range rays, but still relies on exact simulator `(x, y, angle)` pose and known goal coordinates (no SLAM or wheel-odometry drift).
4. **RTL Scope:** `rtl/readout.v` verifies combinational Q8.8 dot-product classification (`100/100` vectors), and `rtl/lif_neuron.v` demonstrates a single clocked neuron. They are not yet integrated into a complete clocked sensor-to-action FPGA top-level design, nor synthesized for area/timing/power measurements.
5. **Single-Seed Deterministic Scenarios:** Most CSV benchmarks run with `seed=7` over deterministic scenarios; randomized multi-seed robustness trials are outside the current scripts.
