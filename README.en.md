[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# AIoT · Tool delivery integration

## When to use it

This controller turns a request such as “bring the nippers” into a pickup sequence. Use it to trace why a correctly interpreted request might still stall before motion.

> **Example** · A point 30 cm in front of the camera need not be 30 cm in front of the robot base. The camera position and orientation determine the actual arm target.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Select](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py#L181-L202) | Use the tool and mode in the language command to choose the task sequence. |
| [Transform](src/dongsoo_control_pkg/dongsoo_control_pkg/dh_module.py#L13-L17) | Apply the camera-to-base transform to the measured point. |
| [Confirm](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py#L136-L155) | Arm and gripper replies update the same waiting state. An arm reply of `fail` or `error` marks the step as failed. |

**Team and scope** · This branch integrates the team controller and perception module. The example checks the coordinate calculation before connecting hardware.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

The tool name selects the detection target. The controller converts its pose into robot coordinates. Arm and gripper responses arrive on different topics, but both paths require **a successful response for the current step** before advancing.

[![AIoT · Tool localization and motion sequencing](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Read the request** · Extract the mode and tool from `/aiot/string/llm_cmd`, choose the task sequence and tell the detector what to find on `/aiot/string/tool_info`.
2. **Transform the pose** · The detector returns a camera-relative pose on `/aiot/array/tool_pose`. Apply the camera transform to obtain a robot-frame target and use current motor feedback to plan the move.
3. **Dispatch each step** · The arm client forwards motion requests to `dongsoo_executor`. Opening or closing the fingers uses `/aiot/string/gripper_command` instead.
4. **Finish the task** · Arm `client_done` and gripper `gripper_done` callbacks share one waiting state. A successful reply advances the sequence. The final step publishes `/task/done`.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TB
    A(["Language command · /aiot/string/llm_cmd"])
    B(["Camera transform · /aiot/matrix/camera"])
    C(["Motor feedback · present_motor_pulse"])
    D["dongsoo_command_centor.py · Choose the tool and dispatch the current step"]
    E["tool_detect.py · /aiot/string/tool_info"]
    F["dongsoo_client_node · /aiot/custom/command"]
    G["Gripper · /aiot/string/gripper_command"]
    H["Tool pose callback · /aiot/array/tool_pose"]
    I["dongsoo_server_node · dongsoo_executor"]
    J["Gripper callback · /aiot/string/gripper_done"]
    K{"Coordinator · loop() · Check arm result on /aiot/string/client_done"}
    L(["/task/done · String · task complete"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class D,E,F,G,H,I,J operation
    classDef decision fill:#fff5dc,stroke:#b7761a,color:#7a4505,stroke-width:2px
    class K decision
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class L result
    A -->|"JSON"| D
    B -->|"matrix"| D
    C -->|"state"| D
    D -->|"tool request"| E
    D -->|"arm request"| F
    D -->|"gripper request"| G
    E -->|"RGB-D pose"| H
    F -->|"DongSooExecutor"| I
    G -->|"completion"| J
    H -->|"target pose"| K
    I -->|"arm result via client"| K
    J -->|"gripper state"| K
    K -->|"finished"| L
    K -.->|"start the next step"| D
```

</details>

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) | Intent, transform and tool pose | Dispatch arm and gripper requests using separate message types. |
| [Tool detector](src/dongsoo_vision_pkg/dongsoo_vision_pkg/tool_detect.py) | Tool selection | Publish a pose under the AIoT namespace. |
| [Client](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py) | DongSooCommand | Invoke the executor and report client completion. |

[`dongsoo_command_centor.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) · [`dh_module.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dh_module.py) · [`dongsoo_client_node.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch project/aiot-tools --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12 · NumPy** · From the repository root

```bash
PYTHONPATH=src/dongsoo_control_pkg/dongsoo_control_pkg/ python3 - <<'PY'
from dh_module import fk
joint = dict(theta=0, d=0, a=2, alpha=0)
print(fk([joint, joint])[:3, 3].tolist())
PY
```

Two unrotated links of length two yield `[4.0, 0.0, 0.0]`. This synthetic chain does not validate the physical calibration.

### Run the system

Install the ROS 2 package dependencies first. With hardware drivers off, check the input using `ros2 topic info /aiot/array/tool_pose`. A complete cycle requires executor and gripper feedback.

```bash
colcon build --base-paths src --packages-up-to dongsoo_control_pkg
source install/setup.bash
ros2 run dongsoo_control_pkg command_centor_node
```

## What to inspect

Trace the selected tool through llm_callback and cam_callback. Check the transform in cam_coor_callback separately from the execution state in client_done_callback.
