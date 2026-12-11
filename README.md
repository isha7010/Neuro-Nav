# NeuroNav — Neuromorphic Autonomous Navigation System

### Spiking Neural Networks | Autonomous Robotics | Hybrid Path Planning | FPGA-Oriented Computing

NeuroNav is an experimental autonomous navigation framework that combines neuromorphic information processing, Spiking Neural Networks (SNNs), machine learning-based decision-making, and conventional path-planning algorithms for obstacle avoidance and goal-directed navigation.

The framework supports interactive 2D and 3D simulation environments, multiple navigation controllers, performance benchmarking, incremental occupancy-grid mapping, and fixed-point hardware-oriented inference.

## 1. Key Features

- Neuromorphic sensory information encoding.
- Leaky Integrate-and-Fire (LIF) neuron architecture.
- Trainable logistic regression-based linear readout.
- Real-time obstacle avoidance and goal-directed navigation.
- Interactive 2D simulation using Tkinter.
- Interactive 3D simulation using Panda3D.
- Six navigation controller configurations.
- Sensor-based incremental occupancy-grid mapping.
- A* path planning and hybrid recovery mechanisms.
- INT8 model representation and Q8.8 fixed-point verification.
- Verilog-based readout implementation.
- Comparative navigation performance and latency analysis.

## 2. System Architecture

```text
       Simulation Environment
          (2D / 3D)
                |
       Sensory Information
                |
       Neuromorphic Encoding
          (7 Channels)
                |
       Spike Generation
        (16 Time Steps)
                |
        SNN Processing
        (4 LIF Neurons)
                |
       Feature Extraction
        (11 Features)
                |
       Trained Linear Readout
                |
       Navigation Controller
                |
       Rover Action Selection
                |
       Environment Feedback
```

In planner-based modes, conventional path planning can determine or override navigation actions independently of the SNN readout.

## 3. Neuromorphic Processing Architecture

The proposed architecture consists of seven encoding channels and four LIF neurons representing directional navigation responses.

| Component | Configuration |
|---|---|
| Encoding channels | 7 |
| LIF neurons | 4 |
| Internal simulation time steps | 16 |
| Readout input features | 11 |
| Output action classes | 4 |
| Readout model | Logistic Regression |
| Maximum encoding rate | 0.92 |
| Encoding sensitivity exponent | 1.35 |

The feature vector combines seven encoding rates with four normalized neuronal spike counts.

The linear readout learns the relationship between these features and navigation actions. The encoding and LIF dynamics remain fixed during readout training, avoiding the requirement for backpropagation through the spiking network.

## 4. Navigation Controllers

NeuroNav provides six controller configurations for comparative experimental evaluation.

| Controller | Description |
|---|---|
| `baseline` | Conventional rule-based obstacle avoidance. |
| `trained` | SNN feature extraction with a trained linear readout. |
| `hybrid` | Learned navigation combined with recovery mechanisms. |
| `memory_hybrid` | Hybrid navigation incorporating previous spike information. |
| `planner_hybrid` | A* assisted navigation using privileged environment information. |
| `sensor_planner` | Incremental occupancy-grid mapping and A* planning using range observations. |

These configurations enable comparative analysis of learned, rule-based, memory-assisted, and planning-based navigation strategies.

## 5. Two-Dimensional Simulation

The 2D simulation environment is implemented using Python and Tkinter.

### Working

1. The rover is initialized within a two-dimensional navigation environment containing obstacles and a target position.
2. Sensory observations and goal-relative information are collected.
3. The neuromorphic encoder converts the input information into encoding rates and spike representations.
4. The LIF neurons process the spike inputs across 16 internal time steps.
5. The selected navigation controller determines the rover's next action.
6. The simulator checks for potential collisions and updates the rover's position.
7. The process continues until the rover reaches its target or satisfies a termination condition.

### Capabilities

- Real-time rover movement visualization.
- Static and dynamically introduced obstacle configurations.
- Goal-directed autonomous navigation.
- Controller comparison.
- Collision detection.
- Navigation step and execution-time analysis.

## 6. Three-Dimensional Simulation

The 3D simulation environment is implemented using Panda3D to provide an interactive spatial representation of autonomous robotic navigation.

### Working

The rover operates within a three-dimensional rendered environment containing obstacles and a target location. The navigation controller processes environmental observations and generates movement decisions, which are reflected in the rover's simulated position and orientation.

The 3D environment provides a visualization layer for evaluating navigation behavior, obstacle avoidance, directional movement, and goal-reaching performance.

### Capabilities

- Three-dimensional rover visualization.
- Interactive environmental rendering.
- Obstacle avoidance visualization.
- Autonomous movement and directional control.
- Spatial navigation behavior analysis.
- Integration with the navigation controller framework.

The 3D simulation represents a ground-based rover operating within a rendered environment rather than an aerial drone navigation system.

## 7. Phase 4 — Sensor-Based Autonomous Navigation

Phase 4 introduces an experimental sensor-driven navigation controller that extends the previous Phase 3.2 implementation.

The `sensor_planner` controller uses:

- Five simulated range readings.
- Simulator-provided robot position and orientation.
- Known goal coordinates.
- Incrementally constructed occupancy-grid information.

```text
     Five Range Observations
                +
       Known Robot Pose
                |
       Occupancy Grid Update
                |
       Incremental Environment Map
                |
           A* Planning
                |
        Navigation Action
                |
          Rover Movement
                |
        Updated Observations
```

Unlike the privileged planner, the sensor-based planner does not directly access `sc.obstacles` or invoke `observe_environment`.

Unknown grid cells remain traversable with an associated planning penalty, enabling navigation through partially observed environments.

The SNN readout operates alongside the planner for diagnostic evaluation. Steering decisions in this mode are generated by conventional A* planning rather than the SNN.

## 8. FPGA-Oriented Fixed-Point Implementation

NeuroNav includes an initial hardware-oriented implementation of the trained navigation readout.

The objective is to investigate the feasibility of transferring lightweight neuromorphic navigation inference to resource-constrained embedded and FPGA platforms.

### Current Implementation

- Four-output, eleven-input linear readout.
- INT8 model representation.
- Q8.8 fixed-point arithmetic.
- Verilog RTL implementation.
- Deterministic test-vector generation.
- Python-to-Verilog integer arithmetic verification.
- Functional simulation using Icarus Verilog.

```text
      Trained Navigation Model
                |
       Fixed-Point Conversion
                |
        Quantized Parameters
                |
       Verilog Readout Module
                |
       RTL Functional Simulation
                |
       Expected Output Comparison
```

The current RTL implementation is combinational and represents a functional verification milestone rather than a completed FPGA accelerator.

## 9. Technology Stack

| Technology | Application |
|---|---|
| Python | Core navigation framework |
| NumPy | Numerical and vector operations |
| Scikit-learn | Linear readout training |
| Tkinter | 2D simulation |
| Panda3D | 3D simulation |
| Spiking Neural Networks | Neuromorphic processing |
| LIF Neurons | Spike-based neuronal dynamics |
| Logistic Regression | Navigation action classification |
| A* Algorithm | Path planning |
| Verilog | Hardware description |
| Icarus Verilog | RTL simulation |
| Fixed-Point Arithmetic | Hardware-oriented inference |

## 10. Installation and Execution

### Clone the repository

```cmd
git clone https://github.com/isha7010/Neuro-Nav.git
cd Neuro-Nav
```

### Activate the existing virtual environment

```cmd
.venv\Scripts\activate.bat
```

If a virtual environment is not available, create one and install the project dependencies before execution.

### Run Phase 4

```cmd
python run_phase4.py
```

### Verify fixed-point arithmetic

```cmd
python verify_fixedpoint.py
```

### Compile the Verilog implementation

Install Icarus Verilog and ensure it is available in the system PATH.

```cmd
iverilog -g2012 -o readout_test.vvp rtl\readout.v rtl\tb_readout.v
```

### Execute RTL simulation

```cmd
vvp readout_test.vvp
```

## 11. Performance Evaluation

The framework supports comparative benchmarking across multiple navigation scenarios using the following evaluation metrics:

- Goal-reaching success rate.
- Total navigation steps.
- Collision occurrence.
- Execution latency.
- Average computational time per navigation step.
- Controller recovery behavior.
- Fixed-point readout verification.

The evaluation enables analysis of the trade-offs between computational efficiency, navigation reliability, learned decision-making, and conventional path planning.

## 12. Scientific Boundaries and Limitations

NeuroNav Phase 4 is an experimental research prototype.

- Sensor-based navigation relies on simulator-provided ground-truth pose rather than real-world localization or SLAM.
- Incremental occupancy-grid planning operates with incomplete environmental information and may fail in certain scenarios.
- The sensor planner uses conventional A* for steering, while the SNN readout operates diagnostically.
- The current RTL implementation covers only the linear readout, not the complete neuromorphic pipeline.
- Spike encoding and LIF neuron dynamics have not yet been implemented in Verilog.
- Fixed-point verification compares deterministic integer arithmetic and expected output labels, not complete sensor-to-action equivalence.
- Physical FPGA deployment, synthesis, timing analysis, and hardware power measurements remain future work.

## 13. Future Scope

- Complete hardware implementation of spike encoding and LIF neurons.
- Clocked and pipelined FPGA inference architecture.
- FPGA synthesis and resource utilization analysis.
- Hardware-level latency and power consumption measurements.
- Integration with physical robotic platforms.
- Real-world LiDAR and ultrasonic sensor integration.
- Localization and SLAM integration.
- Adaptive neuromorphic navigation.
- Dynamic obstacle prediction.
- Edge-based autonomous robotic intelligence.

## 14. Project Status

**Phase 4 — Initial Functional Integration Milestone**

The current implementation establishes a simulation-based research framework combining neuromorphic navigation, machine learning-based action classification, conventional path planning, and hardware-oriented fixed-point verification.

The long-term objective is to develop a computationally efficient, low-latency autonomous navigation architecture suitable for embedded robotic and neuromorphic computing platforms.
