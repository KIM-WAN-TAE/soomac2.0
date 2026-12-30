[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Tool retrieval and return

## When to use it

This robot retrieves a tool and returns it to its original storage slot. It keeps the initial pickup location separate from where the user hands the tool back.

> **Example** · If the nippers came from the middle slot but are handed back on the right, the return target stays in the middle. The first pickup associates the tool name with the nearest slot.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Select](src/zeus_controller/zeus_controller/zeus_control_main.py#L189-L211) | Read the requested tool and action, then wait for the matching observation. |
| [Remember](src/zeus_controller/zeus_controller/zeus_control_main.py#L91-L109) | `return_goal_memory()` records the nearest slot at the initial pickup. |
| [Confirm](src/zeus_controller/zeus_controller/zeus_control_main.py#L146-L162) | Separate callbacks share a waiting flag. A `done` or `success` reply from either the arm or the gripper marks the step complete. |

**Team and scope** · My tool orientation estimates feed the team’s retrieval and return logic. The slot coordinates are specific to the competition workbench.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

At pickup, the controller **stores the nearest slot under the tool’s name**. On return, a fresh detection tells the arm where to pick up the tool, and the saved slot tells it where to put it back.

[![ZEUS · Tracking the tool and remembering its return slot](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Select a task** · Read the tool and delivery or return mode from the language command. Measurements arrive separately. The detector receives a name on `/zeus/string/tool_info` and returns its pose on `/zeus/array/tool_pos`.
2. **Remember the slot** · Convert camera coordinates to the robot frame using the current joints. At first pickup, `return_goal_memory()` associates the tool name with the storage slot nearest its y coordinate.
3. **Deliver or return** · For delivery, pick up the detected tool and move toward the user. For return, locate it again but use the saved slot as the destination. Arm motion uses `/zeus_exec` and the gripper has its own topic.
4. **Advance on replies** · Arm and gripper replies arrive on separate topics but update one shared waiting state. The sequence advances on acknowledgment and ends with `/task/done`.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TB
    A(["Language command · /zeus/string/llm_cmd"])
    B(["Measurement · /zeus/float/length_val"])
    C(["Arm feedback · joint_state · xy_state"])
    D["zeus_control_main · Save the pickup pose for a later return"]
    E["tool_detect.py · /zeus/string/tool_info"]
    F["zeus_client · /zeus/custom/client_command"]
    G["Gripper · /zeus/string/gripper_command"]
    H["Tool pose callback · /zeus/array/tool_pos"]
    I["zeus_server · /zeus_exec"]
    J["Gripper callback · /zeus/string/gripper_done"]
    K{"Controller · advance_step · Check arm result on /zeus/string/service_done"}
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
    B -->|"cm"| D
    C -->|"state"| D
    D -->|"tool request"| E
    D -->|"arm request"| F
    D -->|"gripper request"| G
    E -->|"RGB-D pose"| H
    F -->|"ZeusExecutor"| I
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
| [Coordinator](src/zeus_controller/zeus_controller/zeus_control_main.py) | Intent, tool pose and robot state | Select a target and track arm and gripper acknowledgements independently. |
| [Detector](src/zeus_vision/zeus_vision/tool_detect.py) | Requested tool and RGB-D | Return the estimate on `/zeus/array/tool_pos`. This namespace differs from the standalone vision branch. |
| [Arm client](src/zeus_controller/zeus_controller/zeus_client.py) | Structured motion target | Call `/zeus_exec` and report the service result to the coordinator. |

[`zeus_control_main.py`](src/zeus_controller/zeus_controller/zeus_control_main.py) · [`dh_module.py`](src/zeus_controller/zeus_controller/dh_module.py) · [`zeus_client.py`](src/zeus_controller/zeus_controller/zeus_client.py)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch project/zeus-tools --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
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

Install the ROS 2 package dependencies first. With hardware drivers off, check the input using `ros2 topic info /zeus/array/tool_pos`. A complete cycle requires executor and gripper feedback.

```bash
colcon build --base-paths src --packages-up-to zeus_controller
source install/setup.bash
ros2 run zeus_controller main_controller
```

## Reference image

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/tool-mask.png" width="480" alt="ZEUS · Tool retrieval and return">

## What to inspect

Compare the pose stored by return_goal_memory with the latest tool_callback reading. If motion finishes but the task stalls, inspect the arm and gripper acknowledgements separately.
