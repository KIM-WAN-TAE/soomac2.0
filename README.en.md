[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# SooMAC · ROS 1 task selection and camera observations

This team snapshot connects task selection with camera readiness. It exposes both the task lifecycle and the raw image streams, so each can be inspected separately.

## System architecture

This ROS 1 snapshot preserves the task and camera interfaces from the original team workspace. Inspect the topics before using newer ROS 2 examples.

[![Task selection and camera readiness](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["/task_name"] --> B["TaskTailor"]
A --> C["VisionNode"]
D["/camera_ready and /task_complete"] --> C
C --> E["/rgb_frame and /depth_frame"]
C --> F["/vision"]
B --> G["/done"]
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
