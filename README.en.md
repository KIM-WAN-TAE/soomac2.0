[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# SooMAC · ROS 1 task selection and camera observations

## When to use it

This ROS 1 prototype explores how before-and-after images can describe a pick-and-place task. Use it to trace saved task loading and camera readiness.

> **Example** · If images appear but the task stays idle, check the selected JSON file and the arrival of `/camera_ready` separately.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Specify](srv/DefineTask.srv) | The service takes a task name and returns a completion flag. |
| [Compare](src/vision/TaskTailor.py#L92-L101) | The prototype matches object crops across images to identify which object moved farthest. |
| [Advance](src/vision/VisionNode.py#L158-L199) | The vision node uses the robot’s readiness signal to advance through saved pick-and-place steps. |

**Team and scope** · This is a team prototype. Indexed writes to an empty list and the iteration range in `TaskTailor.py` require repair. The example below checks the service schema only.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

Both nodes receive the task name independently. The execution node does not wait for file generation, so **prepare the task JSON and reference images in advance**. The generation path still has a list-handling error.

[![TaskTailor · Task generation and playback from saved files](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Author a task** · The intended `TaskTailor` path segments and matches objects across images. It uses the largest displacement to infer a pick and a destination, writes the steps to JSON and signals preparation on `/done`.
2. **Load an existing task** · `VisionNode` independently receives `/task_name` and loads the matching JSON and reference images. Prepare the file in advance because list-handling errors interrupt the authoring path in this snapshot.
3. **Supply coordinates** · Request an observation pose and wait for `/camera_ready`. Once ready, locate the object for the current step and send pick and place coordinates on `/vision`. End-to-end execution remains unverified.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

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
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,F source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class B,C,D,E,G operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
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

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Task selection](src/vision/TaskTailor.py) | Task name | Inspect task loading and the completion topic. |
| [Vision](src/vision/VisionNode.py) | Camera status and task events | Publish RGB and depth separately from vision results. |
| [Control](src/control/ControlNode.py) | Action information | Inspect `/action_req` and `/start` against the [message types](msg/). |

[`DefineTask.srv`](srv/DefineTask.srv) · [`TaskTailor.py`](src/vision/TaskTailor.py) · [`VisionNode.py`](src/vision/VisionNode.py) · [`ControlNode.py`](src/control/ControlNode.py)

</details>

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
