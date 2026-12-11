# NeuroNav Phase 3.2 — research and implementation

## Tested findings
The trained controller loops near x=40–50 in Dynamic Maze. A visited-cell memory with persistent baseline fallback improved final distance but did not solve it. A map-assisted A* reference completed all 14 original scenarios in a deterministic 750-step seed-7 test. **This is NOT a sensor-only SNN result.**

## Installation (Windows CMD)
1. BACK UP the existing `neuronav` directory and `notebooks` directory.
2. Extract this ZIP. Copy `neuronav/core.py`, `neuronav/learned.py`, and `neuronav/planner.py` into `C:\Users\Isha\Neuro Nav\neuronav\`.
3. Copy notebook 07 into `C:\Users\Isha\Neuro Nav\notebooks\`. Notebooks 01–05 are included as optional reviewed versions.
4. Keep your own existing trained `models/navigation_readout_int8.npz`; a test-compatible reference copy is also bundled.
5. Copy `validate_phase32.py` to the project root. Restart the Jupyter kernel after replacing Python modules.
6. CMD: `cd "C:\Users\Isha\Neuro Nav"` then `.venv\Scripts\activate.bat` then `python validate_phase32.py` or `python -m notebook`.

## Modes
`baseline`: existing safety-oriented controller.
`trained`: INT8 trained spike-feature readout with safety supervisor.
`hybrid`: existing Phase 3.1 persistent fallback.
`memory_hybrid`: visited-cell loop detection + persistent baseline fallback, uses no privileged obstacle map.
`planner_hybrid`: MAP-ASSISTED A* reference, uses full simulator scenario geometry. It still calls SNN inference for diagnostics, but motion actions are planner-generated, not learned readout actions.

## Critical limitations
- `planner_hybrid` is an algorithmic reference, not evidence of sensor-only navigation or FPGA execution.
- No FPGA hardware execution, latency, resource utilization, or power measurements are included.
- The SNN is a fixed LIF feature extractor with a trained linear readout, not an end-to-end trained SNN.
- Existing `collisions` metrics count *blocked motion attempts*, not physical penetrations.
- Same seed on deterministic maze is not an independent robustness trial.
- Static map planning excludes moving vehicles from its occupancy grid; runtime motion shielding handles movement conflicts.

## Suggested next phases
Sensor-derived occupancy mapping and unknown-map navigation; separate Python-vs-Verilog fixed-point parity test; synthesis/resource and energy evaluation; randomized scenario tests; GUI integration.
