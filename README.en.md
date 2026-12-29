[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Block picking and placement

The team tracked the detected block and the drop zone separately. In the timed challenge, we picked 24 of 41 blocks in five minutes and placed second among eight teams.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-task.png" width="680" alt="ZEUS · Block picking and placement">

## System architecture

**What triggers the next block movement?** The mission requests a block and combines its pose with the drop location. The arm client calls `/zeus_exec` and reports the result on `/zeus/string/service_done`. Follow the dashed return path to see when the mission can advance.

[![ZEUS block selection and arm execution](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Block vision · /zeus/array/block_pose"])
    B(["Drop zone · /zeus/array/drop_point"])
    C(["Arm feedback · joint_state · xy_state"])
    D["zeus_main_control · Choose a pickup pose and the next task step"]
    E["Block request · /zeus/string/block_order"]
    F(["Gripper · /zeus/string/gripper_command"])
    G["zeus_client · Convert topic data to a request"]
    H["zeus_server · Execute arm motion · /zeus_exec"]
    I(["/zeus/string/binary_command · String · motion command"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class D,E,G,H operation
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class F,I result
    A -->|"pose"| D
    B -->|"target"| D
    C -->|"state"| D
    D -->|"order"| E
    D -->|"command"| F
    D -->|"/zeus/custom/client_command"| G
    G -->|"ZeusExecutor"| H
    H -->|"publish"| I
    E -.->|"request block"| A
    G -.->|"service_done"| D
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
