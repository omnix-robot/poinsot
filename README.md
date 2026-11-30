<picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/readme-banner-en-dark.webp"><img src="docs/media/readme-banner-en-light.webp" width="100%" alt="Poinsot — inverse kinematics for cross-robot arm teleoperation. Python · C99 · Apache-2.0"></picture>

**English** · [简体中文](README.zh-CN.md)

<a href="docs/media/poinsot_demo.mp4"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/poinsot_demo_dark.webp"><img src="docs/media/poinsot_demo.webp" width="100%" alt="One real teleoperation recording: the OmniLink Lite master drives the arms of G1, H1-2, H2, Apollo, TALOS, OpenArm 2.0, NERO and CArm D3 through Poinsot in real time"></picture></a>

<sub>One real teleoperation recording: the OmniLink Lite master (left) drives the arms of eight robots through Poinsot in real time. Click for the full video.</sub>

Poinsot maps master arm joint angles to follower arm joint angles in real time.

- **One master, many followers.** Pair a calibrated master with any calibrated 6- or 7-axis anthropomorphic follower, even when the arms differ in size and joint layout.
- **Geometry from URDF.** Shoulder, elbow and wrist geometry and joint limits come from each arm’s URDF. Calibrate each arm’s end-effector orientation once.
- **Python and C99.** A NumPy reference implementation in [python/](python/) for integration, simulation and validation, and a [C99](cpp/) core with no external dependencies or dynamic memory allocation that runs in a control loop or behind the same Python API.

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

- `urdf`, `base`, `tip` — URDF file path, base link and tip link of the kinematic chain
- `side` — arm side, `left` or `right`
- `mount_rpy_deg` — roll, pitch and yaw of the base frame relative to the body frame, in degrees. The body frame has X forward, Y left and Z up
- `tip_xyz` — optional tool center point (TCP) offset in the `tip` link frame, in meters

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

On Windows, run the following commands in a Visual Studio Developer PowerShell.

```powershell
cmake -S . -B build -G "NMake Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build
$env:POINSOT_LIB = (Resolve-Path .\build\poinsot.dll).Path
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

- `pose` — record joint angles at a known pose, and describe the hand with options such as `--fingers forward --palm down`
- `axes` — give directions in the tip link frame, for example `--fingers +z --palm -x`
- `transfer` — reuse a validated pair calibration with `--master-old-rpy` and `--follower-old-rpy`

Add `--write` to save the calibration to the configuration. Run `poinsot-calib-hand --help` for the available options.

## Algorithm

<picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/readme-flow-en-dark.webp"><img src="docs/media/readme-flow-en-light.webp" width="100%" alt="Master joint angles → reference configuration → target end-effector pose → follower joint angles"></picture>

- **Reference configuration.** Match the master arm’s upper-arm and forearm directions and elbow axis, then fit the hand orientation within the follower’s wrist joint limits.
- **Target pose.** Map the master’s upper-arm and forearm directions into the follower’s base frame. Starting at the follower’s shoulder center, extend along each direction by the corresponding follower segment length to get the target wrist center. Combine it with the reference hand orientation and TCP offset.
- **Inverse kinematics.** Warm-start from the follower’s previous joint angles and solve within joint limits. The objective combines end-effector pose error, joint deviation from the reference configuration, and upper-arm direction error relative to that configuration. The calling application handles joint velocity and acceleration limits.

At engagement, Poinsot evaluates elbow configurations using the follower’s current pose and the remaining travel in the elbow’s bending direction. See the defaults and model API in [teleop.py](python/teleop.py).

## License

Poinsot is licensed under the [Apache License 2.0](LICENSE).

<sub>Developed by [OMNI-X Robotics](https://www.omnix-robot.com) for the [OmniLink](https://www.omnix-robot.com/omnilink/lite) teleoperation masters.</sub>
