[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Tool retrieval and return

The robot must find a requested tool, hand it over and put it back. A return depends on the original pickup location, which must remain available after the tool has moved.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/tool-mask.png" width="480" alt="ZEUS · Tool retrieval and return">

## System architecture

The controller saves the pickup pose for a later return. Arm service results and gripper completion arrive on separate topics.

[![ZEUS tool selection and return](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Language command · /zeus/string/llm_cmd"])
    B(["Measurement · /zeus/float/length_val"])
    C(["Arm feedback · joint_state · xy_state"])
    D["zeus_control_main · llm_callback · return_goal_memory"]
    E["tool_detect.py · /zeus/string/tool_info"]
    F["zeus_client · /zeus/custom/client_command"]
    G["Gripper · /zeus/string/gripper_command"]
    H["tool_callback · /zeus/array/tool_pos"]
    I["zeus_server · /zeus_exec"]
    J["Gripper callback · /zeus/string/gripper_done"]
    K{"Controller · advance_step · /zeus/string/service_done"}
    L(["/task/done · String · task complete"])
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
    I -->|"result via client"| K
    J -->|"gripper state"| K
    K -->|"finished"| L
    K -.->|" dispatch next step"| D
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/zeus_controller/zeus_controller/zeus_control_main.py) | Intent, tool pose and robot state | Select a target and track arm and gripper acknowledgements independently. |
| [Detector](src/zeus_vision/zeus_vision/tool_detect.py) | Requested tool and RGB-D | Return the estimate on `/zeus/array/tool_pos`. This namespace differs from the standalone vision branch. |
| [Arm client](src/zeus_controller/zeus_controller/zeus_client.py) | Structured motion target | Call `/zeus_exec` and report the service result to the coordinator. |

## What to inspect

Compare the pose stored by return_goal_memory with the latest tool_callback reading. If motion finishes but the task stalls, inspect the arm and gripper acknowledgements separately.
