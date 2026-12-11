# NeuroNav Phase 4 — first working integration milestone

**Experimental, not a completed FPGA implementation.** This package builds on Phase 3.2. The new `sensor_planner` mode uses only five range readings, the robot's simulator-provided pose and the known goal position to construct an incremental occupancy grid. It does **not** access `sc.obstacles` or call `observe_environment`. It uses ground-truth pose, not localization/SLAM. Its A* decisions are conventional planning; the SNN readout runs for diagnostics, not steering.

## Install (Windows CMD)

1. Back up your existing `C:\Users\Isha\Neuro Nav` folder.
2. Copy `neuronav/*.py` from this ZIP into the existing project's `neuronav` directory. Copy `run_phase4.py`, `verify_fixedpoint.py`, `rtl/` and `models/navigation_readout_int8.npz` into the project root. **Prefer your own existing trained model**; the included one is the Phase 3.2 reference.
3. From CMD:

```cmd
cd "C:\Users\Isha\Neuro Nav"
.venv\Scripts\activate.bat
python run_phase4.py
python verify_fixedpoint.py
```

4. To verify the Verilog fixed-point readout, install Icarus Verilog, then run from project root:

```cmd
iverilog -g2012 -o readout_test.vvp rtl\readout.v rtl\tb_readout.v
vvp readout_test.vvp
```

## Scientific boundaries

- `sensor_planner` plans on an incomplete map, and may fail; unknown cells are traversable with a penalty. Never claim 14/14 without checking output.
- It uses known robot pose and known goal location, not a real-world localization stack.
- The readout is 4x11 fixed-point dot-product RTL. It **does not yet include** spike encoding, LIF neuron dynamics, FPGA synthesis, real power measurement, or FPGA deployment.
- `verify_fixedpoint.py` generates deterministic Q8.8 test vectors and expected labels using exactly the integer arithmetic implemented in Verilog. It does not compare complete sensor-to-action SNN pipelines.
- `rtl/readout.v` is combinational and intended as a functional verification starting point, not an optimized clocked FPGA architecture.
