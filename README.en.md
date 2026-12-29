[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Early arm control integration

This prototype lets the client coordinate block requests and arm feedback. Compare it with the block challenge branch to see which decisions moved into the mission coordinator.

## System architecture

The client owns task progress in this prototype. It sends motion through `/zeus_exec` and addresses the gripper separately. The server uses joint and Cartesian feedback.

[![ZEUS client and executor](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Block pose · /zeus/array/block_pose"])
    B(["Drop zone · /zeus/array/drop_point"])
    C(["Arm feedback · joint_state · xy_state"])
    D["ZeusClientNode · Select block · transform pose · sequence moves"]
    E(["Gripper · /zeus/string/gripper_command"])
    F(["Wrist angle · /zeus/string/target_angle"])
    G["zeus_server · ZeusExecutor"]
    H(["/zeus/string/binary_command · String · arm motion"])
    A -->|"pose"| D
    B -->|"target"| D
    C -->|"state"| D
    D -->|"command"| E
    D -->|"angle"| F
    D -->|"/zeus_exec"| G
    G -->|"publish"| H
    C -.->|" joint_state · xy_state"| G
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Client](src/zeus_controller/zeus_controller/zeus_client.py) | `/zeus/array/block_pose` and `/zeus/array/drop_point` | Track perception and arm state while dispatching the task. |
| [Server](src/zeus_controller/zeus_controller/zeus_server.py) | ZeusExecutor request | Use joint and Cartesian feedback when handling motion commands. |
| [Vision](src/zeus_vision/zeus_vision/) | Camera data | Compare the available block detection variants before choosing an entry point. |

## What to inspect

Inspect the observed block, drop point and current joints independently. Trace gripper angle requests separately from arm motion to locate a stalled step.
