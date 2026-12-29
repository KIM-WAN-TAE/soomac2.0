[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# SooMAC · ROS 1 task selection and camera observations

## Code overview

This team snapshot connects task selection with camera readiness. It exposes both the task lifecycle and the raw image streams, so each can be inspected separately.

**Team implementation** · This team snapshot preserves the early task-selection workflow. Service completion and camera readiness can be checked independently.

[`DefineTask.srv`](srv/DefineTask.srv) · [`TaskTailor.py`](src/vision/TaskTailor.py) · [`VisionNode.py`](src/vision/VisionNode.py) · [`ControlNode.py`](src/control/ControlNode.py)

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

**How does a saved task reach the camera?** `TaskTailor` and `VisionNode` both listen to `/task_name`. The left path describes how the archive intends to save a task file. The right path loads that file and sends coordinates when the robot is ready. This snapshot has not been verified end to end.

[![Task preparation and ROS 1 vision callbacks](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["/task_name · String · task selection"])
    B["TaskTailor.py · Read the saved demonstration images"]
    C["VisionNode.py · Load the selected task from disk"]
    D["UOIS + Siamese · Segment and match objects"]
    E["Camera handshake · Request a pose and wait for readiness"]
    F[("Task JSON · pick · place")]
    G["Vision.coord_pub() · Find the next object coordinates"]
    H(["/done · Preparation signal"])
    I(["/vision · Object coordinates"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,F source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class B,C,D,E,G operation
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class H,I result
    A -->|"task name"| B
    A -->|"task name"| C
    B -->|"PNG"| D
    C -->|"/camera_pose"| E
    D -.->|"planned file write"| F
    E -->|"/camera_ready"| G
    F -.->|"notify when saved"| H
    G -->|"coordinates"| I
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Task selection](src/vision/TaskTailor.py) | Task name | Inspect task loading and the completion topic. |
| [Vision](src/vision/VisionNode.py) | Camera status and task events | Publish RGB and depth separately from vision results. |
| [Control](src/control/ControlNode.py) | Action information | Inspect `/action_req` and `/start` against the [message types](msg/). |

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch archive/ros1-task-tailor --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12** · From the repository root

```bash
python3 - <<'PY'
from pathlib import Path
request, response = Path('srv/DefineTask.srv').read_text().split('---')
print(request.strip())
print('response', response.strip())
PY
```

The service definition contains a `string TaskName` request and a `bool Done` response. This check opens no camera.

### Run the system

The root has no catkin CMakeLists.txt. First generate the `soomac` messages and service in the team’s ROS 1 workspace. Point `folder_path` in `VisionNode.py` at your local task directory. With RealSense, cv_bridge, PyTorch, Siamese weights and a running ROS master, use `PYTHONPATH=src:src/vision:$PYTHONPATH python3 src/vision/VisionNode.py`. Check both `rostopic hz /rgb_frame` and `rostopic hz /depth_frame`.

## What to inspect

When images arrive but the task does not start, inspect task_name and camera_ready first. Verify resolution and alignment of color and depth before interpreting object coordinates.
