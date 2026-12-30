[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Early arm control integration

## When to use it

Trace a ZEUS block pickup from detection to arm motion and gripper closure. Use this branch to isolate whether the arm or the gripper has stalled.

> **Example** · A successful motion service call does not confirm that the fingers closed. The gripper command and angle topics need their own checks.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Select](src/zeus_controller/zeus_controller/zeus_client.py#L608-L646) | Read block and destination coordinates independently. |
| [Move](src/zeus_controller/zeus_controller/zeus_server.py#L90-L169) | Send six position and orientation values through `/zeus_exec`. |
| [Grip](src/zeus_controller/zeus_controller/zeus_client.py#L578-L606) | Publish gripper commands and target angles independently of arm execution. |

**Team and scope** · This team prototype coordinates perception and execution in the client. The later block mission moves sequencing into a separate controller.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

A service carries the arm pose, while separate topics carry the gripper action and target angle. **If the arm arrives but the grasp fails**, those two gripper inputs can be checked independently.

[![ZEUS · Separate commands for arm and gripper motion](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Choose the target** · The client receives a block pose on `/zeus/array/block_pose` and destination on `/zeus/array/drop_point`. Current joints and arm position help determine the next target.
2. **Move the arm** · Pass a coordinate frame and six pose values to `/zeus_exec`. The server reads robot feedback and publishes the low-level motion string on `/zeus/string/binary_command`.
3. **Grasp and release** · Finger commands and desired angles travel on separate `gripper_command` and `target_angle` topics. If the arm arrives without grasping the block, inspect both streams independently.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TB
    A(["Block pose · /zeus/array/block_pose"])
    B(["Drop zone · /zeus/array/drop_point"])
    C(["Arm feedback · joint_state · xy_state"])
    D["ZeusClientNode · Choose the block and plan the next move"]
    E(["Gripper · /zeus/string/gripper_command"])
    F(["Gripper target angle · /zeus/string/target_angle"])
    G["zeus_server · Execute the arm request"]
    H(["/zeus/string/binary_command · String · arm motion"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class D,G operation
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class E,F,H result
    A -->|"pose"| D
    B -->|"target"| D
    C -->|"state"| D
    D -->|"command"| E
    D -->|"angle"| F
    D -->|"/zeus_exec"| G
    G -->|"publish"| H
    C -.->|"joint and Cartesian feedback"| G
```

</details>

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Client](src/zeus_controller/zeus_controller/zeus_client.py) | `/zeus/array/block_pose` and `/zeus/array/drop_point` | Track perception and arm state while dispatching the task. |
| [Server](src/zeus_controller/zeus_controller/zeus_server.py) | ZeusExecutor request | Use joint and Cartesian feedback when handling motion commands. |
| [Vision](src/zeus_vision/zeus_vision/) | Camera data | Compare the available block detection variants before choosing an entry point. |

[`ZeusExecutor.srv`](src/zeus_interfaces/srv/ZeusExecutor.srv) · [`zeus_client.py`](src/zeus_controller/zeus_controller/zeus_client.py) · [`zeus_server.py`](src/zeus_controller/zeus_controller/zeus_server.py)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch archive/zeus-controller --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12** · From the repository root

```bash
python3 - <<'PY'
from pathlib import Path
request, response = Path('src/zeus_interfaces/srv/ZeusExecutor.srv').read_text().split('---')
print(request.strip())
print('response', response.strip())
PY
```

Compare the printed request and response fields against the interface built on both client and server.

### Run the system

Install the ROS 2 package dependencies first. Use an isolated graph with the hardware bridge off. Start `ros2 run zeus_controller server_zeus` and check `ros2 service type /zeus_exec` before starting the client.

```bash
colcon build --base-paths src --packages-up-to zeus_controller
source install/setup.bash
ros2 run zeus_controller client_zeus
```

## What to inspect

Inspect the observed block, drop point and current joints independently. Trace gripper angle requests separately from arm motion to locate a stalled step.
