[한국어](README.md) · **English**　 /　[Profile](https://github.com/KIM-WAN-TAE?tab=repositories)

# SooMAC | Grasp pose estimation for blocks and tools

## When to use it

This repository connects camera observations to pick-and-place actions. The default branch runs the original ROS 1 task flow. The ZEUS competition branches contain the later ROS 2 perception and control work.

> **Example** · If the camera is streaming but the arm never reaches for the next object, check the readiness signal. Image delivery and task progression run on different clocks.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Select a task](src/vision/VisionNode.py#L88-L103) | Load a named sequence of pickup and placement instructions. |
| [Request a target](src/control/ControlNode.py#L210-L225) | When the arm reaches its viewing pose, `/camera_ready` lets the vision node compute the next target. |
| [Estimate a grasp](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-vision) | The ZEUS branch uses a block’s top plane or a tool’s handle direction to orient the gripper. |

**My contribution** · I led the competition team and developed block and tool grasp estimation. The diagram below describes the team’s ROS 1 system.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

Images stream continuously. The ROS 1 vision node waits for **confirmation that the arm has reached the viewing pose** before locating the next object, avoiding measurements during motion. The ROS 2 detectors are on a separate branch.

[![SooMac · ROS 1 · Synchronizing vision with the arm pose](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Load the task** · On `/task_name`, vision opens the reference images and JSON steps. Each step identifies an object and a destination. RealSense color and depth streams run independently.
2. **Synchronize observation** · Vision requests a viewing pose on `/camera_pose`. Control moves the arm and responds on `/camera_ready`. That response advances the task step.
3. **Turn coordinates into motion** · Vision locates the object in the current image and publishes coordinates on `/vision`. Control turns those coordinates into motion requests on `/action_req` and `/start`.
4. **Advance or reset** · Motion feedback leads back to the observation pose for the next object. A `/task_complete` event resets the vision node’s task state.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TB
    A(["/task_name · String · load task JSON"])
    B(["RealSense · Color + depth"])
    C(["/task_complete · Bool · reset"])
    D["VisionNode.py · Load the task and publish camera frames"]
    E["Request camera pose · /camera_pose · Bool"]
    F["Object coordinates · /vision"]
    G(["Image topics · /rgb_frame · /depth_frame"])
    H["ControlNode.py · Move to the camera pose and handle targets"]
    J(["/action_req · Request a motion · action_info"])
    K(["/start · Start a motion · action_info"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class D,E,F,H operation
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class G,J,K result
    A -->|"name_callback"| D
    B -->|"RGB-D"| D
    C -->|"task_callback"| D
    D -->|"request"| E
    D -->|"coord_pub()"| F
    D -->|"image_pub()"| G
    E -->|"pose request"| H
    F -->|"target coordinates"| H
    H -->|"action_pub()"| J
    H -->|"mode_start()"| K
    H -.->|"/camera_ready · ready for next step"| D
```

</details>

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [VisionNode](src/vision/VisionNode.py) | Task name, camera status and RGB-D | Expose vision results and image streams for inspection. |
| [ControlNode](src/control/ControlNode.py) | `/vision`, `/camera_pose` and motion feedback | Publish `/camera_ready` for the next observation and send motion requests on `/action_req` and `/start`. |
| [Interfaces](msg/) | ROS 1 message definitions | Compare with the [service definitions](srv/) before changing a node boundary. |

[`DefineTask.srv`](srv/DefineTask.srv) · [`TaskTailor.py`](src/vision/TaskTailor.py) · [`VisionNode.py`](src/vision/VisionNode.py) · [`ControlNode.py`](src/control/ControlNode.py)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch master --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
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

The camera node below reads a saved task. Generating one from photos requires two fixes in [TaskTailor.py](src/vision/TaskTailor.py#L50-L76). It assigns into an empty list by index and subtracts an integer from the file list when constructing the loop.

The root has no catkin CMakeLists.txt. First generate the `soomac` messages and service in the team’s ROS 1 workspace. Point `folder_path` in `VisionNode.py` at your local task directory. With RealSense, cv_bridge, PyTorch, Siamese weights and a running ROS master, use `PYTHONPATH=src:src/vision:$PYTHONPATH python3 src/vision/VisionNode.py`. Check both `rostopic hz /rgb_frame` and `rostopic hz /depth_frame`.

## Team and competition

**November 2025 · Minister of Trade, Industry and Energy Award, ZEUS Robot Challenge**

I led the robot arm team in the ZEUS challenge.

This is my fork of the [Dongguk University SooMAC team project](https://github.com/dongguk-soomac/soomac). The default branch contains shared vision, control and GUI code. My ROS 2 vision work is on the **[project/zeus-vision branch](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-vision/src/vision_node)**.

[Block detection contribution](https://github.com/KIM-WAN-TAE/soomac2.0/commit/4fc963944) · [Block pose](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/block_detect.py) · [Tool orientation](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/tool_detect.py)

## Two different grasp experiments

| Block task | Tool orientation |
| --- | --- |
| <img src="docs/portfolio/block-task.png" alt="Block challenge workspace" width="390"> | <img src="docs/portfolio/tool-mask.png" alt="Tool instance mask and oriented box" width="300"> |
| Our team picked **24 of 41 blocks in five minutes**, second among eight teams. | The tool pose estimator succeeded in **18 of 20 trials**. This measures pose estimation before robot execution. |

[View the 2621 × 968 point plots](docs/portfolio/block-axes.png) · [Original gripper photo](docs/portfolio/tool-grasp.png)

## Related branches

- [`project/zeus-vision`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/README.en.md) · Block planes and tool orientation
- [`project/zeus-blocks`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-blocks/README.en.md) · Block challenge integration
- [`project/zeus-tools`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-tools/README.en.md) · Tool delivery from request to completion
- [`project/aiot-tools`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/aiot-tools/README.en.md) · AIoT perception and control
- [`archive/zeus-controller`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/archive/zeus-controller/README.en.md) · Early ZEUS client and server
- [`archive/dongsoo-motion`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/archive/dongsoo-motion/README.en.md) · DongSoo pose and motor control
- [`archive/ros1-task-tailor`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/archive/ros1-task-tailor/README.en.md) · ROS 1 task and camera interfaces

## Choosing a grasp reference

| Target | Problem | Method |
| --- | --- | --- |
| Block | The image box center can miss the top face. | Deproject masked depth into 3D, remove statistical and radius outliers, then fit a plane with RANSAC. |
| Orientation | A principal axis can flip between frames. | Align the major PCA axis to the projection of the camera X axis on the fitted plane. |
| Tool | The long axis alone cannot distinguish handle from tip. | Fit a rotated rectangle to the mask hull and compare width, thickness and pointiness at both ends. |

## Interfaces

The [block node](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/block_detect_node.py) publishes the matrix and pose on separate topics. The tool node sends three coordinates in meters and roll in degrees on `/info/array/target_obj_array`.

Integration requires ROS 2, RealSense intrinsics, Open3D, OpenCV, Ultralytics and task-specific weights. Verify extrinsics before transforming into the robot frame.

## Team code

[Vision](src/vision/) · [Control](src/control/) · [GUI](src/gui/) · [Messages](msg/) · [Services](srv/)
