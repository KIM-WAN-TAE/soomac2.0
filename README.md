**한국어** · [English](README.en.md)　 /　[프로필](https://github.com/KIM-WAN-TAE)

# SooMAC | 블록과 공구의 파지 자세 추정

## 언제 사용하나요?

로봇팔이 카메라로 물체를 찾고 집어서 옮기는 과정을 다룹니다. 현재 브랜치에는 ROS 1 기반 작업 선택과 팔 제어가 있고, ZEUS 대회에서 사용한 ROS 2 인식 코드는 별도 브랜치에 있습니다.

> **예시** · 영상이 계속 들어와도 팔이 다음 물체를 집지 않는다면 먼저 준비 신호를 확인합니다. 카메라가 영상을 보내는 주기와 로봇이 다음 좌표를 요청하는 시점이 다르기 때문입니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [작업 선택](src/vision/VisionNode.py#L88-L103) | 작업 이름으로 저장된 순서를 읽습니다. 각 단계에는 집을 대상과 놓을 위치가 있습니다. |
| [다음 좌표 요청](src/control/ControlNode.py#L210-L225) | 팔이 관측 자세에 도착해 `/camera_ready`를 보내면 비전 노드가 다음 단계의 좌표를 계산합니다. |
| [대회용 인식](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-vision) | ZEUS 브랜치에서는 블록 윗면의 기울기와 공구 손잡이 방향을 각각 구해 그리퍼의 접근 방향을 정합니다. |

**주요 기여** · 대회팀을 이끌며 블록과 공구의 파지 자세 추정을 맡았습니다. 아래 구조도는 팀의 ROS 1 시스템을 설명합니다.

[아키텍처](#시스템-아키텍처) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.en.md#system-architecture)

카메라 영상은 계속 들어오지만 ROS 1 비전 노드는 **팔이 관측 자세에 도착했다는 응답**을 받은 뒤에야 다음 좌표를 계산합니다. 이동 중인 팔의 시점에서 다음 물체를 찾는 일을 피할 수 있습니다. ROS 2 인식기는 별도 브랜치에 있습니다.

[![SooMac · ROS 1 · 팔의 관측 자세와 영상 처리 동기화](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **작업 불러오기** · `/task_name`이 들어오면 비전 노드가 해당 작업의 참조 이미지와 JSON을 엽니다. 각 단계에는 집을 물체와 놓을 위치가 있습니다. RealSense의 컬러·깊이 영상은 별도로 계속 발행합니다.
2. **관측 시점 맞추기** · 비전 노드가 `/camera_pose`로 자세 변경을 요청합니다. 제어 노드는 팔이 관측 위치에 도착하면 `/camera_ready`로 응답합니다. 이 신호가 다음 단계로 넘어가는 기준입니다.
3. **좌표에서 동작으로** · 비전 노드가 현재 영상에서 물체를 찾고 `/vision`으로 좌표를 보냅니다. 제어 노드는 이 좌표를 동작 요청으로 바꿔 `/action_req`와 `/start`로 전달합니다.
4. **다음 단계 준비** · 동작 피드백에 따라 다시 관측 자세를 잡고 다음 물체를 찾습니다. `/task_complete`를 받으면 비전 노드가 작업 상태를 초기화합니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

```mermaid
flowchart TB
    A(["/task_name · String · load task JSON"])
    B(["RealSense · Color + depth"])
    C(["/task_complete · Bool · reset"])
    D["VisionNode.py · Load the task and publish camera frames"]
    E["Request camera pose · /camera_pose · Bool"]
    F["Object coordinates · /vision"]
    G(["Image topics · /rgb_frame · /depth_frame"])
    H["ControlNode.py · Move to the camera pose and handle targets"]
    J(["/action_req · Request a motion · action_info"])
    K(["/start · Start a motion · action_info"])
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class D,E,F,H operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class G,J,K result
    A -->|"name_callback"| D
    B -->|"RGB-D"| D
    C -->|"task_callback"| D
    D -->|"request"| E
    D -->|"coord_pub()"| F
    D -->|"image_pub()"| G
    E -->|"pose request"| H
    F -->|"target coordinates"| H
    H -->|"action_pub()"| J
    H -->|"mode_start()"| K
    H -.->|"/camera_ready · ready for next step"| D
```

</details>

<details>
<summary>관련 소스와 인터페이스</summary>

| 구성 요소 | 입력 | 처리와 출력 |
| --- | --- | --- |
| [비전 노드](src/vision/VisionNode.py) | 작업 이름·카메라 상태·컬러와 깊이 | 작업 좌표와 영상 스트림을 따로 보냅니다. |
| [제어 노드](src/control/ControlNode.py) | 좌표·자세 요청·동작 피드백 | 관측 준비를 알리고 팔 동작을 요청합니다. |
| [메시지 정의](msg/) | ROS 1 메시지 | 노드 사이의 필드와 서비스 정의를 함께 확인합니다. |

[`VisionNode.py`](src/vision/VisionNode.py) · [`ControlNode.py`](src/control/ControlNode.py) · [`msg/`](msg/) · [`srv/`](srv/) · [`DefineTask.srv`](srv/DefineTask.srv) · [`TaskTailor.py`](src/vision/TaskTailor.py)

</details>

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch master --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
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

사진에서 새 작업을 만드는 [TaskTailor.py](src/vision/TaskTailor.py#L50-L76)는 빈 목록에 인덱스로 값을 쓰고 반복 범위를 잘못 계산합니다. 이 경로를 사용하려면 두 부분을 먼저 수정해야 합니다. 아래 영상 노드는 이미 저장된 작업을 사용합니다.

루트에 catkin용 CMakeLists.txt가 없어 팀의 ROS 1 환경에서 `soomac.msg`와 서비스를 먼저 생성해야 합니다. 먼저 `VisionNode.py`의 `folder_path`를 로컬 작업 폴더로 바꿉니다. RealSense, cv_bridge, PyTorch, Siamese 가중치와 ROS 마스터를 준비하고 `PYTHONPATH=src:src/vision:$PYTHONPATH python3 src/vision/VisionNode.py`로 영상 노드를 시작합니다. `rostopic hz /rgb_frame`과 `rostopic hz /depth_frame`을 각각 확인하세요.

## 팀과 대회 기록

**2025.11 · 제우스 로봇 챌린지 산업통상자원부 장관상**

로봇팔 대회팀에서 팀장을 맡았습니다.

[동국대학교 SooMAC 팀 저장소](https://github.com/dongguk-soomac/soomac)의 개인 포크입니다. 기본 브랜치에는 팀의 비전·제어·GUI 코드가 있습니다. 제가 작업한 ROS 2 비전 코드는 **[project/zeus-vision 브랜치](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-vision/src/vision_node)**에서 확인할 수 있습니다.

[블록 검출 구현 기록](https://github.com/KIM-WAN-TAE/soomac2.0/commit/4fc963944) · [블록 자세 추정](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/block_detect.py) · [공구 방향 추정](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/tool_detect.py)

## 두 가지 파지 실험

| Block task | Tool orientation |
| --- | --- |
| <img src="docs/portfolio/block-task.png" alt="Block challenge workspace" width="390"> | <img src="docs/portfolio/tool-mask.png" alt="Tool instance mask and oriented box" width="300"> |
| 공통 미션에서 팀이 **5분간 41개 중 24개**를 집어 8팀 중 2위를 기록했습니다. | 공구의 파지 자세를 **20회 중 18회** 올바르게 추정했습니다. 로봇이 집기 전의 자세 추정 단계만 평가한 수치입니다. |

[점 분포와 축 비교 원본 · 2621 × 968](docs/portfolio/block-axes.png) · [실제 그리퍼와 공구 원본](docs/portfolio/tool-grasp.png)

## 브랜치별 구현

- [`project/zeus-vision`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-vision) · 블록 평면 추정과 공구 손잡이 구분
- [`project/zeus-blocks`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-blocks) · 블록 공통 미션의 비전·제어 연동
- [`project/zeus-tools`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-tools) · 언어 명령부터 공구 전달 완료까지
- [`project/aiot-tools`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/aiot-tools) · AIoT 로봇팔의 공구 인식과 서비스 호출
- [`archive/zeus-controller`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/archive/zeus-controller) · 초기 ZEUS 클라이언트와 서버
- [`archive/dongsoo-motion`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/archive/dongsoo-motion) · DongSoo 좌표 변환과 모터 제어
- [`archive/ros1-task-tailor`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/archive/ros1-task-tailor) · ROS 1 작업 선택과 이미지 수집

## 블록은 평면에서, 공구는 손잡이에서 기준을 찾습니다

| 대상 | 문제 | 구현 |
| --- | --- | --- |
| 블록 | RGB 박스의 중심과 실제 윗면 중심이 어긋남 | 마스크 안의 깊이를 3D 점으로 복원합니다. 통계·반경 필터로 이상점을 걷어낸 뒤 RANSAC으로 평면을 찾습니다. |
| 블록 자세 | 프레임마다 주성분 축의 부호가 바뀔 수 있음 | 평면 법선과 PCA 장축을 구한 뒤 카메라 X축을 평면에 투영해 장축의 부호를 맞춥니다. |
| 공구 | 축 방향만으로는 손잡이와 날을 구분하기 어려움 | 마스크의 볼록 껍질에 회전 사각형을 맞추고 양 끝의 폭, 두께와 뾰족한 정도를 비교합니다. |

## 통합 지점

[블록 발행 노드](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/block_detect_node.py)는 행렬과 위치·자세를 별도 토픽으로 발행합니다. 공구 노드는 `/info/array/target_obj_array`로 위치 세 값과 회전각을 전달합니다. 위치는 m, 회전각은 도 단위입니다.

ROS 2, RealSense, 카메라 내부 파라미터, Open3D, OpenCV, Ultralytics와 작업에 맞는 가중치가 필요합니다. 로봇 좌표계로 옮기기 전 카메라 외부 보정을 확인해야 합니다.

## 팀 프로젝트 구조

[비전](src/vision/) · [로봇 제어](src/control/) · [사용자 화면](src/gui/) · [메시지](msg/) · [서비스](srv/)
