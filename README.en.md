[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# AIoT · Tool delivery integration

The team integrated tool selection, camera transforms and arm control. This branch shows where language requests enter the hardware workflow and how the coordinator tracks progress.

## System architecture

The command coordinator joins language intent, a camera transform and tool observations. Hardware completion arrives on independent arm and gripper channels.

[![Tool delivery with DongSoo](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["/aiot/string/llm_cmd"] --> B["Command coordinator"]
C["/aiot/matrix/camera"] --> B
B -->|/aiot/string/tool_info| D["Tool detector"]
D -->|/aiot/array/tool_pose| B
B -->|/aiot/custom/command| E["DongSoo client"]
E --> F["dongsoo_executor"]
E -->|/aiot/string/client_done| B
B --> G["Gripper"]
G -->|/aiot/string/gripper_done| B
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) | Intent, transform and tool pose | Dispatch arm and gripper requests using separate message types. |
| [Tool detector](src/dongsoo_vision_pkg/dongsoo_vision_pkg/tool_detect.py) | Tool selection | Publish a pose under the AIoT namespace. |
| [Client](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py) | DongSooCommand | Invoke the executor and report client completion. |

## What to inspect

Trace the selected tool through llm_callback and cam_callback. Check the transform in cam_coor_callback separately from the execution state in client_done_callback.
