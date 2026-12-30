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

[아키텍처](#시스템-아키텍처) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.en.md#system-architecture)

두 노드가 작업 이름을 각각 받기 때문에 실행 노드가 파일 생성 완료를 기다려 주지는 않습니다. **작업 JSON과 참조 사진을 미리 준비**해야 합니다. 현재 생성 경로에는 목록 처리 오류가 남아 있습니다.

[![TaskTailor · 시연에서 작업 생성과 저장된 작업 실행](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **작업 생성 경로** · `TaskTailor`가 시연 사진에서 물체를 분리하고 사진 사이에서 같은 물체를 찾습니다. 가장 크게 이동한 물체와 놓인 위치를 집기·놓기 단계로 저장하고 `/done`을 보내는 구조입니다.
2. **저장 파일 선택** · `VisionNode`도 `/task_name`을 직접 받아 해당 작업의 JSON과 참조 영상을 읽습니다. 이 노드가 읽을 파일은 미리 준비해야 합니다. 현재 생성 코드에는 목록 처리 오류가 있습니다.
3. **좌표 전달** · 팔에 관측 자세를 요청한 뒤 `/camera_ready`를 기다립니다. 준비 신호가 도착하면 현재 단계의 물체를 찾고 집기·놓기 좌표를 `/vision`으로 보냅니다. 전체 자동 실행은 검증되지 않았습니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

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
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,F source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class B,C,D,E,G operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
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
<summary>관련 소스와 인터페이스</summary>

| 구성 요소 | 입력 | 처리와 출력 |
| --- | --- | --- |
| [작업 선택](src/vision/TaskTailor.py) | 작업 이름 | 작업 파일을 생성하고 준비를 알리도록 설계한 초기 코드입니다. |
| [비전 노드](src/vision/VisionNode.py) | 카메라와 작업 상태 | 영상과 물체 좌표를 별도 토픽으로 보냅니다. |
| [제어 노드](src/control/ControlNode.py) | 동작 정보 | 동작 요청과 시작 신호를 메시지 정의와 대조합니다. |

[`TaskTailor.py`](src/vision/TaskTailor.py) · [`VisionNode.py`](src/vision/VisionNode.py) · [`ControlNode.py`](src/control/ControlNode.py) · [`msg/`](msg/) · [`DefineTask.srv`](srv/DefineTask.srv)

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
