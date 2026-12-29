**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# SooMAC · ROS 1 작업 선택과 카메라 관측

사용자가 선택한 작업과 카메라 준비 상태를 연결한 초기 팀 구현입니다. 작업 이름을 바꾸는 과정과 실제 영상이 도착하는 경로를 구분해 볼 수 있습니다.

## System architecture

This ROS 1 snapshot preserves the task and camera interfaces from the original team workspace. Inspect the topics before using newer ROS 2 examples.

[![Task selection and camera readiness](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>Mermaid 다이어그램 펼치기</summary>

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

## 코드에서 확인할 지점

영상이 표시되는데 작업이 시작되지 않으면 task_name과 camera_ready를 먼저 확인합니다. 색상 영상과 깊이 영상의 크기와 정렬을 확인한 뒤 물체 좌표를 해석합니다.
