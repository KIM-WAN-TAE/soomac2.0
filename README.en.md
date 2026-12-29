[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# SooMAC · ROS 1 task selection and camera observations

This team snapshot connects task selection with camera readiness. It exposes both the task lifecycle and the raw image streams, so each can be inspected separately.

## System architecture

**How does a saved task reach the camera?** `TaskTailor` and `VisionNode` both listen to `/task_name`. The left path describes how the archive intends to save a task file. The right path loads that file and sends coordinates when the robot is ready. This snapshot has not been verified end to end.

[![Task preparation and ROS 1 vision callbacks](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["/task_name · String · task selection"])
    B["TaskTailor.py · Read the saved demonstration images"]
    C["VisionNode.py · Load the selected task from disk"]
    D["UOIS + Siamese · Segment and match objects"]
    E["Camera handshake · Request a pose and wait for readiness"]
    F[("Task JSON · pick · place")]
    G["Vision.coord_pub() · Find the next object coordinates"]
    H(["/done · Preparation signal"])
    I(["/vision · Object coordinates"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,F source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class B,C,D,E,G operation
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class H,I result
    A -->|"task name"| B
    A -->|"task name"| C
    B -->|"PNG"| D
    C -->|"/camera_pose"| E
    D -.->|"planned file write"| F
    E -->|"/camera_ready"| G
    F -.->|"notify when saved"| H
    G -->|"coordinates"| I
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Task selection](src/vision/TaskTailor.py) | Task name | Inspect task loading and the completion topic. |
| [Vision](src/vision/VisionNode.py) | Camera status and task events | Publish RGB and depth separately from vision results. |
| [Control](src/control/ControlNode.py) | Action information | Inspect `/action_req` and `/start` against the [message types](msg/). |

## What to inspect

When images arrive but the task does not start, inspect task_name and camera_ready first. Verify resolution and alignment of color and depth before interpreting object coordinates.
