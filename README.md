**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# SooMAC · ROS 1 작업 선택과 카메라 관측

## 코드 개요

사용자가 선택한 작업과 카메라 준비 상태를 연결한 초기 팀 구현입니다. 작업 이름을 바꾸는 과정과 실제 영상이 도착하는 경로를 구분해 볼 수 있습니다.

**팀 구현과 역할** · 팀의 초기 작업 정의 흐름을 보존한 브랜치입니다. 서비스 응답으로 받은 작업 상태와 카메라에서 실제로 들어오는 영상은 독립적으로 확인할 수 있습니다.

[`DefineTask.srv`](srv/DefineTask.srv) · [`TaskTailor.py`](src/vision/TaskTailor.py) · [`VisionNode.py`](src/vision/VisionNode.py) · [`ControlNode.py`](src/control/ControlNode.py)

[아키텍처](#system-architecture) · [빠른 실행](#빠른-실행)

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

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch archive/ros1-task-tailor --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12** · 저장소 루트에서 실행합니다.

```bash
python3 - <<'PY'
from pathlib import Path
request, response = Path('srv/DefineTask.srv').read_text().split('---')
print(request.strip())
print('response', response.strip())
PY
```

서비스 정의에서 요청 `string TaskName`과 응답 `bool Done`을 읽습니다. 이 검사는 카메라를 열지 않습니다.

### 실제 구동 조건과 순서

루트에 catkin용 CMakeLists.txt가 없어 팀의 ROS 1 환경에서 `soomac.msg`와 서비스를 먼저 생성해야 합니다. 먼저 `VisionNode.py`의 `folder_path`를 로컬 작업 폴더로 바꿉니다. RealSense, cv_bridge, PyTorch, Siamese 가중치와 ROS 마스터를 준비하고 `PYTHONPATH=src:src/vision:$PYTHONPATH python3 src/vision/VisionNode.py`로 영상 노드를 시작합니다. `rostopic hz /rgb_frame`과 `rostopic hz /depth_frame`을 각각 확인하세요.

## 코드에서 확인할 지점

영상이 표시되는데 작업이 시작되지 않으면 task_name과 camera_ready를 먼저 확인합니다. 색상 영상과 깊이 영상의 크기와 정렬을 확인한 뒤 물체 좌표를 해석합니다.
