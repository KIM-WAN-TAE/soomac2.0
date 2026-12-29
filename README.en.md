[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Early arm control integration

This prototype lets the client coordinate block requests and arm feedback. Compare it with the block challenge branch to see which decisions moved into the mission coordinator.

## System architecture

**Which commands go to the arm and which go to the gripper?** `ZeusClientNode` reads the detected block, its destination and the current arm state. Follow the right branch for motion through `/zeus_exec`. The other two branches send gripper commands and target angles.

[![ZEUS client and executor](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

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

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Client](src/zeus_controller/zeus_controller/zeus_client.py) | `/zeus/array/block_pose` and `/zeus/array/drop_point` | Track perception and arm state while dispatching the task. |
| [Server](src/zeus_controller/zeus_controller/zeus_server.py) | ZeusExecutor request | Use joint and Cartesian feedback when handling motion commands. |
| [Vision](src/zeus_vision/zeus_vision/) | Camera data | Compare the available block detection variants before choosing an entry point. |

## What to inspect

Inspect the observed block, drop point and current joints independently. Trace gripper angle requests separately from arm motion to locate a stalled step.
