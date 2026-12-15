# amrov_nav

```mermaid
flowchart TB
    subgraph Drivers
      A[autopilot_link]
      B[dvl_node]
      C[ping360_node]
      D[camera_node]
    end
    subgraph Mapping
      E[scan_node]
      F[map3d_node]
      G[mosaic_node]
    end
    subgraph Deciding
      H[guidance_node]
      I[sonar_pilot_node]
    end
    Drivers --> Mapping --> Deciding
    Deciding --> A
    I --> C
```

The logic lives in plain Python files with no ROS in them, so it can be tested on its own. The `nodes/` folder only wires it to ROS.

| File | What it works out |
|---|---|
| `guidance.py` | Holding, travelling, surveys, scans, obstacle guard, height above the bottom |
| `planner.py` | 3D route with A*, keeping a clearance from obstacles and floor |
| `map3d.py` | Which cells are solid, from sonar echoes and the DVL |
| `mosaic.py` | Stitching camera pictures into a photo map |
| `sonar_pilot.py` | Which sector and range the sonar should scan |
| `sonar.py`, `dvl.py`, `frames.py` | Device messages and coordinate frames |
| `world.py`, `nodes/sim_devices.py` | The lighter built-in simulator |

Settings are in `config/`: `sim.yaml` for simulation, `real.yaml` for a vehicle, `*.parm` for ArduSub.

```bash
python3 -m pytest -q test        # 31 tests, no simulator needed
```
