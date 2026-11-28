# Poinsot

<p align="center">
  <picture><source media="(prefers-color-scheme: dark)" srcset="docs/logo-dark.svg"><img src="docs/logo.svg" alt="Poinsot" width="132"></picture>
</p>

<p align="center"><strong>Inverse kinematics for cross-robot arm teleoperation</strong></p>

<p align="center"><strong>English</strong> · <a href="README.zh-CN.md">简体中文</a></p>

<p align="center">
  <a href="#quick-start">Quick start</a> ·
  <a href="#python-api">Python API</a> ·
  <a href="#c99-integration">C99 integration</a> ·
  <a href="#end-effector-orientation-calibration">Calibration</a> ·
  <a href="#algorithm">Algorithm</a>
</p>

<p align="center"><a href="docs/media/poinsot_demo.mp4"><img src="docs/media/poinsot_demo.webp" width="100%" alt="One real teleoperation recording: the OmniLink Lite master drives the arms of G1, H1-2, H2, Apollo, TALOS, OpenArm 2.0, NERO and CArm D3 through Poinsot in real time"></a></p>

<p align="center"><sub>One real teleoperation recording: the OmniLink Lite master (left) drives the arms of eight robots through Poinsot in real time. Click for the full video.</sub></p>

Poinsot maps master arm joint angles to follower arm joint angles in real time. It supports **6- and 7-axis anthropomorphic arms** with different dimensions and joint layouts. The library reads shoulder, elbow, and wrist geometry and joint limits from each arm’s URDF. Calibrate each arm’s end-effector orientation once, then pair it with any other calibrated arm.

| Implementation | Use |
| --- | --- |
| [**Python**](python/) | NumPy reference implementation for integration, simulation, and validation |
| [**C99**](cpp/) | Runs in a control loop or through the Python API, with no external dependencies or dynamic memory allocation |

## Quick start

### 1. Install

```bash
python -m pip install git+https://github.com/omnix-robot/poinsot.git
```

For local development, run `python -m pip install -e .` from the repository root.

### 2. Pair the master and follower arms

Create `teleop.json` and replace the example URDF paths and link names with those for your arms. URDF paths are relative to the configuration file.

```json
{
  "master": {
    "urdf": "urdf/master.urdf",
    "base": "base_link",
    "tip": "right_link_7",
    "side": "right",
    "mount_rpy_deg": [0, 0, 90]
  },
  "follower": {
    "urdf": "urdf/follower.urdf",
    "base": "base_link",
    "tip": "link7-RIGHT",
    "side": "right",
    "mount_rpy_deg": [0, 0, 0],
    "tip_xyz": [0, 0, 0.12]
  }
}
```

| Field | Meaning |
| --- | --- |
| `urdf`, `base`, `tip` | URDF file path, base link, and tip link of the kinematic chain |
| `side` | Arm side, either `left` or `right` |
| `mount_rpy_deg` | Roll, pitch, and yaw of the base frame relative to the body frame, in degrees. In the body frame, X points forward, Y points left, and Z points up |
| `tip_xyz` | Optional tool center point (TCP) offset in the `tip` link frame, in meters |

You can also use separate configuration files. Pass the master file first and the follower file second to the CLI commands or `from_config()`.

### 3. Calibrate and check

Let each arm hang naturally with its fingers pointing down and its palm facing the thigh. Replace the example angles with measured joint angles for that pose.

```bash
poinsot-calib-hand pose teleop.json --arm master --q-deg 0 0 0 10 0 0 0 --write
poinsot-calib-hand pose teleop.json --arm follower --q-deg 0 0 0 15 0 0 0 --write
poinsot-check teleop.json
```

`poinsot-check` runs an offline simulation and reports end-effector position and orientation errors, joint displacement at engagement, peak joint velocity, and solve time per step.

## Python API

Use the follower’s current joint angles to initialize the solver at engagement, then run one step for each new master sample. Joint angles are in radians and follow the URDF kinematic chain order.

```python
from poinsot import Poinsot

ik = Poinsot.from_config("teleop.json")
q = ik.engage(q_master_initial, q_follower_current)

for q_master in master_samples:
    q = ik.step(q_master)
```

`PoinsotC` provides the same API. On Linux, build the shared library from the repository root and point `POINSOT_LIB` to it.

```bash
cmake -S . -B build
cmake --build build
export POINSOT_LIB="$PWD/build/libpoinsot.so"
```

```python
from poinsot.cbackend import PoinsotC

ik = PoinsotC.from_config("teleop.json")
```

## C99 integration

Generate the C model constants from the pair configuration.

```bash
poinsot-export teleop.json -o poinsot_model_gen.c
```

Compile the generated model with `cpp/poinsot.c`, `cpp/shape_ref.c`, and `cpp/pose_ik.c`, or link against the `poinsot_static` CMake target. The caller owns the solver state.

```c
#include "poinsot.h"

extern const poinsot_model POINSOT_MODEL;
static poinsot_state state = {0};

int engage(const double *q_master, const double *q_follower, double *q_out) {
    int status = poinsot_check(&POINSOT_MODEL);
    if (status != SR_OK) {
        return status;
    }
    return poinsot_engage(&POINSOT_MODEL, &state, q_master, q_follower, q_out);
}

int track(const double *q_master, double *q_out) {
    return poinsot_step(&POINSOT_MODEL, &state, q_master, q_out);
}
```

See the API declarations and return codes in [poinsot.h](cpp/poinsot.h) and [shape_ref.h](cpp/shape_ref.h).

## End-effector orientation calibration

In the shared `poinsot_hand_v1` frame, **Z points toward the fingertips**, **X is the outward palm normal**, and Y completes the right-handed frame. For a gripper, use its extension direction for Z and the normal of the palm surface that is perpendicular to the opening and closing direction for X. For a master handle, use the orientation of the operator’s hand while holding it.

| Method | Use |
| --- | --- |
| `pose` | Record joint angles at a known pose. Use options such as `--fingers forward --palm down` to describe the hand orientation |
| `axes` | Specify directions in the tip link frame, for example `--fingers +z --palm -x` |
| `transfer` | Reuse a validated pair calibration with `--master-old-rpy` and `--follower-old-rpy` |

Add `--write` to save the calibration to the configuration. Run `poinsot-calib-hand --help` for the available options.

## Algorithm

```mermaid
flowchart LR
    A[Master joint angles] --> B[Reference configuration]
    B --> C[Target end-effector pose]
    C --> D[Follower joint angles]
```

1. **Reference configuration.** Match the master arm’s upper-arm and forearm directions and elbow axis, then fit the hand orientation within the follower’s wrist joint limits.
2. **Target pose.** Scale the wrist center displacement using the ratio of the arms’ shoulder-to-wrist lengths at full extension. Combine the mapped wrist center with the reference hand orientation and TCP offset.
3. **Inverse kinematics.** Warm-start from the follower’s previous joint angles and solve for the target pose subject to joint limits and the reference configuration.

At engagement, Poinsot evaluates elbow configurations using the follower’s current pose and the remaining travel in the elbow’s bending direction. See the defaults and model API in [teleop.py](python/teleop.py).

## License

Poinsot is licensed under the [Apache License 2.0](LICENSE).
