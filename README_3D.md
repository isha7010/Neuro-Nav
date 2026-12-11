# NeuroNav — Pink Rover 3D Edition

## Windows PowerShell

Extract this ZIP into `C:\Users\Isha\Neuro Nav` (back up your existing folder first).

```powershell
cd "C:\Users\Isha\Neuro Nav"
.\.venv\Scripts\python.exe -m pip install ursina pillow numpy
.\.venv\Scripts\python.exe run_3d.py
```

Existing 2D interface with all six controllers:

```powershell
.\.venv\Scripts\python.exe run_gui.py
```

## 3D keyboard shortcuts
- Space: Run/pause
- R: Reset scenario
- C: Switch camera (angled, overhead, follow)
- N: Next of 14 scenarios
- 1: baseline
- 2: trained
- 3: hybrid
- 4: memory_hybrid
- 5: planner_hybrid
- 6: sensor_planner
- I: Toggle INT8/FP32 (restarts scenario)

Pink vehicle, blue/red five sensor rays, 3D obstacles, goal marker, trajectory and telemetry.

## Scientific limitations
- This is a 3D **visualization** of the original 2D simulator; not a 3D physics engine or 3D LiDAR.
- `planner_hybrid` uses full scenario map information (privileged simulation data).
- `sensor_planner` builds a map from simulated range measurements but uses exact simulated pose and goal coordinates.
- The SNN readout is calculated in software; the 3D app is **not** executing FPGA logic.
- Moving-obstacle clearance and GUI controls require local verification.
