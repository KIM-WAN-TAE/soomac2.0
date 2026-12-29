[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# SooMAC · ROS 1 task selection and camera observations

This team snapshot connects task selection with camera readiness. It exposes both the task lifecycle and the raw image streams, so each can be inspected separately.

## System architecture

`TaskTailor` and `VisionNode` both subscribe to `/task_name`. `TaskTailor` is designed to save the task JSON that `VisionNode` reads from disk. The `/done` notification is separate. This archive has not been validated end to end.

[![Task preparation and ROS 1 vision callbacks](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["/task_name · String · task selection"])
    B["TaskTailor.py · path_callback · saved images"]
    C["VisionNode.py · name_callback · load_json"]
    D["UOIS + Siamese · Segment and match objects"]
    E["Camera handshake · /camera_pose → /camera_ready"]
    F[("Task JSON · pick · place")]
    G["Vision.coord_pub() · Advance task step"]
    H(["/done · Preparation signal"])
    I(["/vision · Object coordinates"])
    A -->|"task name"| B
    A -->|"task name"| C
    B -->|"PNG"| D
    C -->|"request"| E
    D -.->|"planned file write"| F
    E -->|"robot_callback"| G
    F -.->|"completion"| H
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
