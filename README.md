**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# SooMAC · ROS 1 작업 선택과 카메라 관측

## 언제 사용하나요?

사진에 기록된 물체의 위치 변화로 집기와 놓기 순서를 만들려던 ROS 1 초기 구현입니다. 저장된 작업을 읽는 부분과 카메라의 준비 신호를 추적할 때 유용합니다.

> **예시** · 카메라 화면은 보이는데 작업이 시작되지 않으면 작업 이름으로 선택한 JSON 파일과 `/camera_ready` 수신 여부를 따로 확인합니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [작업 정의](srv/DefineTask.srv) | 서비스 요청은 작업 이름을 받고 완료 여부를 돌려줍니다. |
| [사진 비교](src/vision/TaskTailor.py#L92-L101) | 물체별로 잘라 낸 영상을 비교해 가장 많이 이동한 대상을 찾도록 설계했습니다. |
| [순서 실행](src/vision/VisionNode.py#L158-L199) | 저장된 집기·놓기 순서와 로봇 준비 신호를 연결합니다. |

**팀 구현과 역할** · 팀의 초기 실험입니다. `TaskTailor.py`의 빈 목록에 인덱스로 쓰는 부분과 반복 범위 계산은 수정이 필요합니다. 아래 예제는 서비스 정의만 확인합니다.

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

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Task selection](src/vision/TaskTailor.py) | Task name | Inspect task loading and the completion topic. |
| [Vision](src/vision/VisionNode.py) | Camera status and task events | Publish RGB and depth separately from vision results. |
| [Control](src/control/ControlNode.py) | Action information | Inspect `/action_req` and `/start` against the [message types](msg/). |

[`DefineTask.srv`](srv/DefineTask.srv) · [`TaskTailor.py`](src/vision/TaskTailor.py) · [`VisionNode.py`](src/vision/VisionNode.py) · [`ControlNode.py`](src/control/ControlNode.py)

</details>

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
