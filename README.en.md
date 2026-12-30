[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Block picking and placement

## When to use it

This competition task sorts blocks by color. It converts a camera observation into an arm target, then moves the picked block to its assigned drop zone.

> **Example** · A wrist camera sees a stationary block move when the arm moves. Recomputing the camera transform from joint angles keeps the block target in the robot’s base frame.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Transform](src/zeus_controller/zeus_controller/zeus_main_control.py#L88-L93) | Chain the joint transforms to recover the camera pose relative to the base. |
| [Pick and place](src/zeus_controller/zeus_controller/zeus_main_control.py#L365-L418) | Keep the pickup pose and drop location separate so the active step selects the correct target. |
| [Advance](src/zeus_controller/zeus_controller/zeus_client.py#L107-L125) | Wait for execution feedback. If the sequence stops, inspect `/zeus/string/service_done`. |

**Team and scope** · I integrated block pose estimation with the team controller. The team picked 24 of 41 blocks in five minutes and placed second among eight teams.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

Block pose and drop position can arrive at different times. The controller stores them separately and **requests the drop coordinates again if missing**. Motion advances when the arm service reports completion.

[![ZEUS · Handling pick and drop positions independently](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Request a block** · Send the requested target on `/zeus/string/block_order`. Store the detected block pose and drop point separately as they arrive on distinct topics.
2. **Transform coordinates** · The camera moves with the arm. Use joint angles to reconstruct its pose, transform the block into the robot frame and choose approach, pickup and placement targets.
3. **Execute the step** · The mission sends the arm target to a client that calls `/zeus_exec`. The server publishes the low-level motion command. A separate topic opens and closes the gripper.
4. **Advance the sequence** · Motion results return on `/zeus/string/service_done`. Success advances to the next action. If the drop location is still missing after the wait, the controller sends `again` on `/zeus/string/drop_done` to request it again.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TB
    A(["Block vision · /zeus/array/block_pose"])
    B(["Drop zone · /zeus/array/drop_point"])
    C(["Arm feedback · joint_state · xy_state"])
    D["zeus_main_control · Choose a pickup pose and the next task step"]
    E["Block request · /zeus/string/block_order"]
    F(["Gripper · /zeus/string/gripper_command"])
    G["zeus_client · Convert topic data to a request"]
    H["zeus_server · Execute arm motion · /zeus_exec"]
    I(["/zeus/string/binary_command · String · motion command"])
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class D,E,G,H operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class F,I result
    A -->|"pose"| D
    B -->|"target"| D
    C -->|"state"| D
    D -->|"order"| E
    D -->|"command"| F
    D -->|"/zeus/custom/client_command"| G
    G -->|"ZeusExecutor"| H
    H -->|"publish"| I
    E -.->|"request block"| A
    G -.->|"service_done"| D
```

</details>

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Mission](src/zeus_controller/zeus_controller/zeus_main_control.py) | Block pose and arm state | Issue separate arm and gripper requests. Inspect the active phase when a pose arrives. |
| [Client](src/zeus_controller/zeus_controller/zeus_client.py) | ZeusMainCommand | Translate the topic request into a ZeusExecutor call and relay completion. |
| [Server](src/zeus_controller/zeus_controller/zeus_server.py) | Execution request and robot state | Publish the low-level command on `/zeus/string/binary_command`. |

[`zeus_main_control.py`](src/zeus_controller/zeus_controller/zeus_main_control.py) · [`dh_module.py`](src/zeus_controller/zeus_controller/dh_module.py) · [`zeus_client.py`](src/zeus_controller/zeus_controller/zeus_client.py)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch project/zeus-blocks --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12 · NumPy** · From the repository root

```bash
PYTHONPATH=src/zeus_controller/zeus_controller/ python3 - <<'PY'
from dh_module import fk
joint = dict(theta=0, d=0, a=2, alpha=0)
print(fk([joint, joint])[:3, 3].tolist())
PY
```

Two unrotated links of length two yield `[4.0, 0.0, 0.0]`. This synthetic chain does not validate the physical calibration.

### Run the system

Install the ROS 2 package dependencies first. With hardware drivers off, check the input using `ros2 topic info /zeus/array/block_pose`. A complete cycle requires executor and gripper feedback.

```bash
colcon build --base-paths src --packages-up-to zeus_controller
source install/setup.bash
ros2 run zeus_controller main_control
```

## Reference image

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-task.png" width="680" alt="ZEUS · Block picking and placement">

## What to inspect

When a pickup misses despite a correct detection, inspect block_pose_callback and cal_base_to_cam independently. For a stalled phase, trace client_state_callback into advance_step.
