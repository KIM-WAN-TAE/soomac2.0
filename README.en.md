[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Block picking and placement

The team tracked the detected block and the drop zone separately. In the timed challenge, we picked 24 of 41 blocks in five minutes and placed second among eight teams.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-task.png" width="680" alt="ZEUS · Block picking and placement">

## System architecture

The block task separates mission decisions from service execution. The mission requests a pose, sends the arm command and listens for completion before the next step.

[![Picking and placing blocks](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["zeus_main_control"] -->|/zeus/string/block_order| B["Block vision"]
B -->|/zeus/array/block_pose| A
A -->|/zeus/custom/client_command| C["zeus_client"]
C -->|/zeus_exec| D["zeus_server"]
C -->|/zeus/string/service_done| A
A -->|/zeus/string/gripper_command| E["Gripper"]
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Mission](src/zeus_controller/zeus_controller/zeus_main_control.py) | Block pose and arm state | Issue separate arm and gripper requests. Inspect the active phase when a pose arrives. |
| [Client](src/zeus_controller/zeus_controller/zeus_client.py) | ZeusMainCommand | Translate the topic request into a ZeusExecutor call and relay completion. |
| [Server](src/zeus_controller/zeus_controller/zeus_server.py) | Execution request and robot state | Publish the low-level command on `/zeus/string/binary_command`. |

## What to inspect

When a pickup misses despite a correct detection, inspect block_pose_callback and cal_base_to_cam independently. For a stalled phase, trace client_state_callback into advance_step.
