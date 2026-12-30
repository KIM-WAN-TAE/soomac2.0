**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS 공통 미션 · 블록 파지와 적재

## 언제 사용하나요?

색상별로 블록을 분류하는 대회 과제입니다. 카메라로 찾은 블록을 로봇 기준 위치로 변환하고, 그리퍼가 집은 뒤 지정된 위치로 옮깁니다.

> **예시** · 카메라가 팔과 함께 움직이면 같은 블록도 화면 속 위치가 달라집니다. 검출 순간의 관절각으로 카메라 위치를 다시 계산해야 로봇 기준의 목표가 일정하게 유지됩니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [좌표 변환](src/zeus_controller/zeus_controller/zeus_main_control.py#L88-L93) | 관절각을 순서대로 적용해 로봇 기준에서 카메라가 어디를 보는지 구합니다. |
| [집기와 놓기](src/zeus_controller/zeus_controller/zeus_main_control.py#L365-L418) | 블록 자세와 낙하 위치를 별도로 저장해 다음 동작의 목표를 선택합니다. |
| [완료 확인](src/zeus_controller/zeus_controller/zeus_client.py#L107-L125) | 실행 결과가 돌아오면 다음 단계로 넘어갑니다. 멈춘 경우 `/zeus/string/service_done`을 확인합니다. |

**팀 구현과 역할** · 블록 자세 추정을 맡아 팀 제어기와 연동했습니다. 팀은 5분 동안 41개 중 24개를 집어 8팀 중 2위를 기록했습니다.

[아키텍처](#시스템-아키텍처) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.en.md#system-architecture)

블록 자세와 내려놓을 위치는 서로 다른 시점에 도착할 수 있습니다. 제어기는 두 값을 따로 저장하고, **배치 지점이 비어 있으면 좌표를 다시 요청**합니다. 팔 이동은 서비스 완료 응답에 맞춰 진행합니다.

[![ZEUS · 블록 위치와 배치 지점의 독립 처리](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **블록 요청** · `/zeus/string/block_order`로 인식할 대상을 요청합니다. 검출된 블록 자세와 내려놓을 지점은 서로 다른 토픽에서 받아 따로 저장합니다.
2. **좌표 변환** · 카메라가 팔과 함께 움직이므로 관절각으로 카메라의 현재 자세를 구합니다. 화면에서 찾은 블록을 로봇 기준으로 옮겨 접근·집기·배치 목표를 정합니다.
3. **명령 실행** · 미션 노드가 팔 목표를 클라이언트에 보내면 클라이언트는 `/zeus_exec`를 호출합니다. 서버가 하위 이동 명령을 발행하고, 그리퍼는 별도 토픽으로 열고 닫습니다.
4. **순서 제어** · `/zeus/string/service_done`으로 이동 결과를 받습니다. 성공하면 다음 동작을 요청합니다. 놓을 위치가 아직 도착하지 않았다면 대기 뒤 `/zeus/string/drop_done`으로 `again`을 보내 좌표를 다시 요청합니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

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

<details>
<summary>관련 소스와 인터페이스</summary>

| 구성 요소 | 입력 | 처리와 출력 |
| --- | --- | --- |
| [미션 노드](src/zeus_controller/zeus_controller/zeus_main_control.py) | 블록 자세와 팔 상태 | 현재 단계에 맞춰 팔과 그리퍼 동작을 선택합니다. |
| [클라이언트](src/zeus_controller/zeus_controller/zeus_client.py) | 미션 명령 | 서비스 요청으로 변환하고 결과를 중계합니다. |
| [서버](src/zeus_controller/zeus_controller/zeus_server.py) | 실행 요청과 로봇 상태 | 하위 이동 명령을 발행합니다. |

[`zeus_main_control.py`](src/zeus_controller/zeus_controller/zeus_main_control.py) · [`zeus_client.py`](src/zeus_controller/zeus_controller/zeus_client.py) · [`zeus_server.py`](src/zeus_controller/zeus_controller/zeus_server.py) · [`dh_module.py`](src/zeus_controller/zeus_controller/dh_module.py)

</details>

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch project/zeus-blocks --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12 · NumPy** · 저장소 루트에서 실행합니다.

```bash
PYTHONPATH=src/zeus_controller/zeus_controller/ python3 - <<'PY'
from dh_module import fk
joint = dict(theta=0, d=0, a=2, alpha=0)
print(fk([joint, joint])[:3, 3].tolist())
PY
```

회전이 없는 길이 2의 두 링크를 연결하면 `[4.0, 0.0, 0.0]`입니다. 실제 로봇의 보정값은 별도로 필요합니다.

### 실제 구동 조건과 순서

먼저 ROS 2 패키지 의존성을 설치합니다. 실제 드라이버를 끈 테스트 환경에서 `ros2 topic info /zeus/array/block_pose`로 입력을 확인합니다. 실행기 서비스와 그리퍼 응답이 없으면 작업은 완료되지 않습니다.

```bash
colcon build --base-paths src --packages-up-to zeus_controller
source install/setup.bash
ros2 run zeus_controller main_control
```

## 실험 화면

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-task.png" width="680" alt="ZEUS · Block picking and placement">

## 코드에서 확인할 지점

블록 중심이 맞는데도 집는 위치가 어긋나면 block_pose_callback의 입력과 cal_base_to_cam의 좌표 변환을 나누어 확인합니다. 다음 단계로 넘어가지 않으면 client_state_callback과 advance_step의 순서를 확인합니다.
