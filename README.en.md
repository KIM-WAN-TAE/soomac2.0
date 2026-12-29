[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# AIoT · Tool delivery integration

## Code overview

The team integrated tool selection, camera transforms and arm control. This branch shows where language requests enter the hardware workflow and how the coordinator tracks progress.

**Team implementation** · The team coordinator joins asynchronous tool selection and camera data. It uses a camera transform to express the tool point in the robot frame.

[`dongsoo_command_centor.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) · [`dh_module.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dh_module.py) · [`dongsoo_client_node.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py)

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

**How does a tool request turn into a completed delivery?** Read the three paths as separate exchanges. Vision returns the selected tool’s pose, the arm client reports motion completion and the gripper acknowledges its command. The coordinator uses the response for the active step before deciding whether to continue or publish `/task/done`.

[![DongSoo tool request and acknowledgements](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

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

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) | Intent, transform and tool pose | Dispatch arm and gripper requests using separate message types. |
| [Tool detector](src/dongsoo_vision_pkg/dongsoo_vision_pkg/tool_detect.py) | Tool selection | Publish a pose under the AIoT namespace. |
| [Client](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py) | DongSooCommand | Invoke the executor and report client completion. |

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
