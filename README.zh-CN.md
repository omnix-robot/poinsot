# Poinsot

<p align="center">
  <picture><source media="(prefers-color-scheme: dark)" srcset="docs/logo-dark.svg"><img src="docs/logo.svg" alt="Poinsot" width="132"></picture>
</p>

<p align="center"><strong>面向异构机械臂的遥操作逆运动学库</strong></p>

<p align="center"><a href="README.md">English</a> · <strong>简体中文</strong></p>

<p align="center">
  <a href="#快速上手">快速上手</a> ·
  <a href="#python-api">Python API</a> ·
  <a href="#c99-集成">C99 集成</a> ·
  <a href="#末端姿态标定">末端姿态标定</a> ·
  <a href="#算法">算法</a>
</p>

<p align="center"><a href="docs/media/poinsot_demo.mp4"><img src="docs/media/poinsot_demo.webp" width="100%" alt="同一段真机遥操作录制：OmniLink Lite 主臂经 Poinsot 实时驱动 G1、H1-2、H2、Apollo、TALOS、OpenArm 2.0、NERO 与 CArm D3 的双臂"></a></p>

<p align="center"><sub>同一段真机遥操作录制：左侧的 OmniLink Lite 主臂经 Poinsot 实时驱动八款机器人的双臂。点图看完整视频。</sub></p>

Poinsot 把主臂关节角实时映射为从臂关节角。它支持不同尺寸和关节布局的 **6 轴、7 轴人形机械臂**，从 URDF 提取肩、肘、腕的几何特征和关节限位。每条臂标定一次末端朝向，就可以与其他已标定的机械臂配对。

| 实现 | 用途 |
| --- | --- |
| [**Python**](python/) | 基于 NumPy 的参考实现，用于接入、仿真和验证 |
| [**C99**](cpp/) | 无外部依赖和动态内存分配，可嵌入控制循环，也可由 Python 调用 |

## 快速上手

### 1. 安装

```bash
python -m pip install git+https://github.com/omnix-robot/poinsot.git
```

在本地开发时，可在仓库根目录运行 `python -m pip install -e .`。

### 2. 配对主臂和从臂

新建 `teleop.json`，把下面的 URDF 路径和连杆名称换成实际值。URDF 路径相对于配置文件。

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

| 字段 | 含义 |
| --- | --- |
| `urdf`、`base`、`tip` | URDF 文件路径、运动链起点及末端连杆 |
| `side` | 臂侧，取 `left` 或 `right` |
| `mount_rpy_deg` | 基座系相对身体系的滚转、俯仰、偏航角。身体系约定为 X 前、Y 左、Z 上 |
| `tip_xyz` | 可选，TCP 相对 `tip` 连杆原点的位置，单位为米 |

也可以把两条臂写在独立的配置文件中，按主臂、从臂的顺序传入命令或 `from_config()`。

### 3. 标定并检查

让手臂自然下垂，手指朝下，掌心朝大腿。用该姿态下的实测关节角替换命令中的示例角度。

```bash
poinsot-calib-hand pose teleop.json --arm master --q-deg 0 0 0 10 0 0 0 --write
poinsot-calib-hand pose teleop.json --arm follower --q-deg 0 0 0 15 0 0 0 --write
poinsot-check teleop.json
```

`poinsot-check` 运行离线仿真，报告末端位置与姿态误差、接合首拍变化、关节峰值速度和单拍耗时。

## Python API

接合时以从臂当前关节角为种子，此后每次收到主臂新数据时推进一拍。关节角的单位为弧度，顺序与 URDF 运动链一致。

```python
from poinsot import Poinsot

ik = Poinsot.from_config("teleop.json")
q = ik.engage(q_master_initial, q_follower_current)

for q_master in master_samples:
    q = ik.step(q_master)
```

`PoinsotC` 提供同一接口。以 Linux 为例，在仓库根目录构建并指定共享库。

```bash
cmake -S . -B build
cmake --build build
export POINSOT_LIB="$PWD/build/libpoinsot.so"
```

```python
from poinsot.cbackend import PoinsotC

ik = PoinsotC.from_config("teleop.json")
```

## C99 集成

从配对配置生成 C 模型常量。

```bash
poinsot-export teleop.json -o poinsot_model_gen.c
```

将模型文件与 `cpp/poinsot.c`、`cpp/shape_ref.c`、`cpp/pose_ik.c` 一起编译，或链接 CMake 生成的 `poinsot_static` 目标。执行状态由调用方持有。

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

接口和返回码见 [poinsot.h](cpp/poinsot.h) 与 [shape_ref.h](cpp/shape_ref.h)。

## 末端姿态标定

统一的手部坐标系 `poinsot_hand_v1` 以 **Z 轴指向指尖**，**X 轴为掌心向外的法线**，Y 轴按右手规则确定。对夹爪，以夹爪伸出方向作为 Z 轴，以垂直于开合方向的掌面确定 X 轴。对主臂手柄，以操作者握持时的手部朝向为准。

| 方式 | 用法 |
| --- | --- |
| `pose` | 采集一组关节角。可用 `--fingers forward --palm down` 描述该姿态下的手指与掌心方向 |
| `axes` | 直接指定末端连杆系中的方向，例如 `--fingers +z --palm -x` |
| `transfer` | 从已经验证过的主从成对标定迁移，提供 `--master-old-rpy` 与 `--follower-old-rpy` |

标定工具用 `--write` 将结果写入配置。可用 `poinsot-calib-hand --help` 查看完整参数。

## 算法

```mermaid
flowchart LR
    A[主臂关节角] --> B[构型参考]
    B --> C[末端目标]
    C --> D[从臂关节角]
```

1. **构型参考**。匹配主臂上臂、前臂方向和肘轴，再在腕部关节限位内拟合手部朝向。
2. **末端目标**。按两臂伸直时的肩腕长度比映射腕心，结合参考构型的手部朝向和 TCP 偏移得到目标位姿。
3. **末端逆解**。以从臂上一拍的关节角热启动，结合关节限位与构型参考求解目标位姿。

接合时评估肘部构型分支，并结合从臂当前姿态和弯肘方向的剩余行程选支。默认参数和模型接口见 [teleop.py](python/teleop.py)。

## 许可证

本项目使用 [Apache License 2.0](LICENSE)。
