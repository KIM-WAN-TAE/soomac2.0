**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# SooMAC · ROS 1 작업 선택과 카메라 관측

사용자가 선택한 작업과 카메라 준비 상태를 연결한 초기 팀 구현입니다. 작업 이름을 바꾸는 과정과 실제 영상이 도착하는 경로를 구분해 볼 수 있습니다.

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

## 코드에서 확인할 지점

영상이 표시되는데 작업이 시작되지 않으면 task_name과 camera_ready를 먼저 확인합니다. 색상 영상과 깊이 영상의 크기와 정렬을 확인한 뒤 물체 좌표를 해석합니다.
