[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Tool retrieval and return

The robot must find a requested tool, hand it over and put it back. A return depends on the original pickup location, which must remain available after the tool has moved.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/tool-mask.png" width="480" alt="ZEUS · Tool retrieval and return">

## System architecture

The controller owns task progress. The vision node resolves one requested tool, while the arm service and gripper return independent completion signals.

[![Tool retrieval and return](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["/zeus/string/llm_cmd"] --> B["zeus_control_main"]
B -->|/zeus/string/tool_info| C["Tool detector"]
C -->|/zeus/array/tool_pos| B
B -->|/zeus/custom/client_command| D["Arm client"]
D -->|/zeus_exec| E["Arm server"]
D -->|/zeus/string/service_done| B
B --> F["Gripper"]
F -->|/zeus/string/gripper_done| B
B --> G["/task/done"]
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
