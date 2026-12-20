# Franka Conveyor Pick-and-Place QA (NVIDIA Isaac Sim 6.3.0)

An automated robotics simulation and QA test suite built in NVIDIA Isaac Sim 6.3.0. A Franka Panda arm picks dynamically spawned cubes from an autonomous sensor-controlled conveyor (Conveyor A) and transfers them to a counter-moving conveyor (Conveyor B) feeding a collection bin, with headless `pytest` verification and deterministic fault injection.

<!-- Record a short 15-20s clip of the simulation, convert to demo.gif, and uncomment below -->
<!-- ![Simulation Demo](demo.gif) -->

## Features
* **Zero Extra Asset Packs Required:** Procedural USD industrial conveyors (aluminum rails, legs, rollers, and animated belt slats) plus a 5-sided collection bin with a deflector baffle.
* **Autonomous Conveyor PLC Logic:** Two-stage deceleration (upstream slowdown sensor → stop beam) on Conveyor A, decoupled from the robot state machine so the belt resumes as soon as a cube is lifted.
* **Dynamic Spawning:** Pre-stages cubes off-belt and feeds them at the Conveyor A entry point only when clear, supporting arbitrary cube counts (`--cubes 6`, `10`, etc.).
* **Fault Detection & Bounded Retries:** Monitors gripper finger width across lift and transit (`events 4–6`) to catch empty grasps and mid-air drops, retries up to `--max-retries` with radial reachability checks, and halts on stopper-zone overshoots.
* **Headless QA & Fault Injection:** CLI flags (`--inject-miss`, `--disable-slowdown`, `--report-json`) enable deterministic `pytest` runs covering nominal operation, recoverable retries, and hard faults.

## Failure Modes & Fixes
| Fail Case | Root Cause | Fix |
| :--- | :--- | :--- |
| First-cube bump & side-sweeps | Gripper spawned partially closed; default hover height was too low for raised belts. | Pre-opened gripper on `world.reset()`, raised `end_effector_initial_height` to `0.49 m`, and slowed vertical descent. |
| Stopper wedging & high-speed overshoot | Picking against a wall wedged cubes; fast belts slid cubes past the sensor. | Shifted stopper back as an emergency fail-safe, added an upstream slowdown zone, and added a stopper-zone `overshoot_fault` sensor. |
| Empty grasps & mid-air drops | Physics jitter or slips caused the arm to carry air or drop cubes mid-transit. | Monitored gripper opening across lift/transit (`events 4–6`) with bounded retries and radial reachability checks (`0.25–0.65 m`). |
| Static spawn overflow | Spawning all cubes upfront broke at 4+ cubes on a `1.52 m` belt. | Replaced with a dynamic entry-zone spawner gated by clearance. |
| Bin overshoot / bounce-out | Fast drops launched cubes past the bin or bounced them over the rim. | Deepened the bin, set zero restitution, and added an angled low-friction deflector baffle. |

## Project Structure
* `franka_conveyor_pick_place.py` — Main Isaac Sim simulation, PLC sensor logic, retry/fault handling, and JSON report exporter.
* `test_pick_place.py` — Headless `pytest` suite (nominal runs, 6-cube dynamic spawning, parametrized belt speeds, recoverable miss, unrecoverable miss, and overshoot fault).
* `check_install.py` — Quick environment check for required Isaac Sim extensions and modules.

## Setup
Requires NVIDIA Isaac Sim 6.3.0 (Linux). Install `pytest` into Isaac Sim's bundled Python environment:

```bash
~/isaacsim/python.sh -m pip install pytest
~/isaacsim/python.sh check_install.py
```

## Execution
```bash
# Default 3-cube run
~/isaacsim/python.sh franka_conveyor_pick_place.py

# Dynamic spawning with 6 cubes
~/isaacsim/python.sh franka_conveyor_pick_place.py --cubes 6

# Test recoverable missed pick + automatic retry
~/isaacsim/python.sh franka_conveyor_pick_place.py --cubes 1 --inject-miss 1 --max-retries 2

# Test high-speed overshoot fault
~/isaacsim/python.sh franka_conveyor_pick_place.py --cubes 1 --belt-speed 0.45 --disable-slowdown
```
## Testing
```bash
# Run all tests
~/isaacsim/python.sh -m pytest -v -s test_pick_place.py

# Run only fault-injection tests
~/isaacsim/python.sh -m pytest -v -s test_pick_place.py -k "miss or overshoot"
