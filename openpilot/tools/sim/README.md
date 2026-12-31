openpilot in simulator
=====================

openpilot implements a [bridge](run_bridge.py) that allows it to run in the [MetaDrive simulator](https://github.com/metadriverse/metadrive).

## One-command scenarios

From the repository root, run `python3 sim.py --ui --scenario cut-in`. Omit
`--ui` for headless operation. Omit `--scenario` for the original follow
scenario, or use `--no-lead-start` for the empty track.

| Scenario | Scripted traffic after the initial three-second hold |
| --- | --- |
| `follow` | Accelerate to 6 m/s, cruise, then brake to rest |
| `emergency-brake` | Brake from 6 m/s to rest in one second |
| `stop-go` | Repeat three start, cruise and stop cycles |
| `cut-in` | A second car merges between the ego car and the departing lead |
| `cut-out` | The lead changes lanes, revealing a stationary car |
| `s-curve` | Follow a car through two opposite bends and onto a straight |

Traffic time starts on first engagement. `--duration` counts wall seconds
including startup. Allow at least 60 seconds for stop-go on a typical desktop.
Each scripted sedan has a kinematic Bullet box fitted to the body mesh. The
ego car responds to physical contact. The sedan follows its scripted trajectory
even after impact, so this setup does not model damage or two-way crash dynamics.
The ego log reports perceived range. No ground-truth range is sent to openpilot.

Use `python3 sim.py --scenario emergency-brake --duration 32` for a braking run.
Each `Collision:` line marks the beginning of contact with one actor and reports
the first physics step's normal impulse in N·s. The `Physics:` line shows the
current contact count, cumulative contact starts (`impacts`), and largest
solver penetration in metres. A brief separation followed by contact can add
another entry. A stopped ego car or a normal exit does not imply avoidance.

## Launching openpilot
First, start openpilot.
``` bash
# Run locally
./openpilot/tools/sim/launch_openpilot.sh
```

## Bridge usage
```
$ ./run_bridge.py -h
usage: run_bridge.py [-h] [--joystick] [--high_quality] [--dual_camera]
Bridge between the simulator and openpilot.

options:
  -h, --help            show this help message and exit
  --joystick
  --high_quality
  --dual_camera
```

#### Bridge Controls:
- To engage openpilot press 2, then press 1 to increase the speed and 2 to decrease.
- To disengage, press "S" (simulates a user brake)

#### All inputs:

```
| key  |   functionality       |
|------|-----------------------|
|  1   | Cruise Resume / Accel |
|  2   | Cruise Set    / Decel |
|  3   | Cruise Cancel         |
|  r   | Reset Simulation      |
|  i   | Toggle Ignition       |
|  q   | Exit all              |
| wasd | Control manually      |
```

## MetaDrive

### Launching Metadrive
Start bridge processes located in openpilot/tools/sim:
``` bash
./run_bridge.py
```
