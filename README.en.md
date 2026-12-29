[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Block picking and placement

The team tracked the detected block and the drop zone separately. In the timed challenge, we picked 24 of 41 blocks in five minutes and placed second among eight teams.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-task.png" width="680" alt="ZEUS · Block picking and placement">

## System architecture

The mission combines the block pose and drop point. The return path uses `/zeus/string/service_done`. The client translates a topic message into a service request and relays the result. Gripper commands use a separate topic.

[![ZEUS block selection and arm execution](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Block vision · /zeus/array/block_pose"])
    B(["Drop zone · /zeus/array/drop_point"])
    C(["Arm feedback · joint_state · xy_state"])
    D["zeus_main_control · cal_base_to_cam · advance_step"]
    E["Block request · /zeus/string/block_order"]
    F(["Gripper · /zeus/string/gripper_command"])
    G["zeus_client · ZeusMainCommand"]
    H["zeus_server · /zeus_exec · ZeusExecutor"]
    I(["/zeus/string/binary_command · String · motion command"])
    A -->|"pose"| D
    B -->|"target"| D
    C -->|"state"| D
    D -->|"order"| E
    D -->|"command"| F
    D -->|"/zeus/custom/client_command"| G
    G -->|"service call"| H
    H -->|"publish"| I
    E -.->|" request"| A
    G -.->|" service_done"| D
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
