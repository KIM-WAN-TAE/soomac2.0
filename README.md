**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS · 초기 제어기와 서비스 연동

## 언제 사용하나요?

ZEUS 로봇이 블록을 본 뒤 목표 위치까지 팔을 옮기고 손가락을 닫는 과정을 추적합니다. 팔 이동과 그리퍼 동작 중 어느 쪽에서 멈췄는지 구분할 때 유용합니다.

> **예시** · 팔 이동 서비스가 성공해도 손가락이 닫혔다는 뜻은 아닙니다. 그리퍼 명령과 각도 토픽은 따로 확인해야 합니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [대상 선택](src/zeus_controller/zeus_controller/zeus_client.py#L608-L646) | 블록이 있는 위치와 블록을 놓을 지점을 별도 입력으로 받습니다. |
| [팔 이동](src/zeus_controller/zeus_controller/zeus_server.py#L90-L169) | 위치와 방향을 포함한 여섯 값을 `/zeus_exec` 서비스로 전달합니다. |
| [그리퍼 제어](src/zeus_controller/zeus_controller/zeus_client.py#L578-L606) | 손가락 명령과 각도 설정을 팔 이동 서비스와 별도 토픽으로 보냅니다. |

**팀 구현과 역할** · 팀의 초기 클라이언트가 인식과 실행을 함께 조율하는 방식입니다. 이후 공통 미션 브랜치에서 작업 순서 관리를 분리했습니다.

[아키텍처](#시스템-아키텍처) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.en.md#system-architecture)

팔은 위치와 방향을 서비스로 받고, 그리퍼는 열고 닫는 동작과 목표 각도를 별도 토픽으로 받습니다. **팔이 도착해도 블록을 놓친다면** 그리퍼의 두 입력을 각각 확인할 수 있습니다.

[![ZEUS · 팔 이동과 그리퍼 제어의 분리](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **대상 결정** · 클라이언트가 `/zeus/array/block_pose`에서 블록 자세를, `/zeus/array/drop_point`에서 목적지를 받습니다. 현재 관절각과 팔 위치를 함께 읽어 다음 이동 목표를 고릅니다.
2. **팔 이동** · 좌표계와 위치·방향 여섯 값을 `/zeus_exec` 서비스로 보냅니다. 서버가 로봇 상태를 읽고 하위 제어기용 문자열을 `/zeus/string/binary_command`에 발행합니다.
3. **파지와 해제** · 손가락 동작과 목표 각도는 `gripper_command`와 `target_angle` 토픽으로 따로 보냅니다. 팔이 도착해도 블록이 잡히지 않는다면 두 토픽을 각각 확인해야 합니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

```mermaid
flowchart TB
    A(["Block pose · /zeus/array/block_pose"])
    B(["Drop zone · /zeus/array/drop_point"])
    C(["Arm feedback · joint_state · xy_state"])
    D["ZeusClientNode · Choose the block and plan the next move"]
    E(["Gripper · /zeus/string/gripper_command"])
    F(["Gripper target angle · /zeus/string/target_angle"])
    G["zeus_server · Execute the arm request"]
    H(["/zeus/string/binary_command · String · arm motion"])
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class D,G operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class E,F,H result
    A -->|"pose"| D
    B -->|"target"| D
    C -->|"state"| D
    D -->|"command"| E
    D -->|"angle"| F
    D -->|"/zeus_exec"| G
    G -->|"publish"| H
    C -.->|"joint and Cartesian feedback"| G
```

</details>

<details>
<summary>관련 소스와 인터페이스</summary>

| 구성 요소 | 입력 | 처리와 출력 |
| --- | --- | --- |
| [클라이언트](src/zeus_controller/zeus_controller/zeus_client.py) | 블록 자세와 목적지 | 팔 상태를 읽으며 다음 이동을 선택합니다. |
| [서버](src/zeus_controller/zeus_controller/zeus_server.py) | 이동 요청 | 현재 관절각과 위치를 읽어 하위 제어기 명령을 만듭니다. |
| [인식 모듈](src/zeus_vision/zeus_vision/) | 카메라 영상 | 블록 검출 구현별로 출력 형식을 확인합니다. |

[`zeus_client.py`](src/zeus_controller/zeus_controller/zeus_client.py) · [`zeus_server.py`](src/zeus_controller/zeus_controller/zeus_server.py) · [`zeus_vision/`](src/zeus_vision/zeus_vision/) · [`ZeusExecutor.srv`](src/zeus_interfaces/srv/ZeusExecutor.srv)

</details>

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch archive/zeus-controller --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12** · 저장소 루트에서 실행합니다.

```bash
python3 - <<'PY'
from pathlib import Path
request, response = Path('src/zeus_interfaces/srv/ZeusExecutor.srv').read_text().split('---')
print(request.strip())
print('response', response.strip())
PY
```

출력에서 요청 필드와 응답 필드가 나뉩니다. 클라이언트와 서버가 같은 서비스 정의로 빌드됐는지 대조하세요.

### 실제 구동 조건과 순서

먼저 ROS 2 패키지 의존성을 설치합니다. 격리된 테스트 환경에서 `server_zeus`를 먼저 실행하고 `ros2 service type /zeus_exec`를 확인합니다. 장비 연결 전까지 실제 전송 노드는 끕니다.

```bash
colcon build --base-paths src --packages-up-to zeus_controller
source install/setup.bash
ros2 run zeus_controller client_zeus
```

## 코드에서 확인할 지점

검출 좌표, 낙하 좌표, 현재 관절 상태의 세 입력을 구분합니다. 그리퍼 각도 요청과 팔 이동 요청을 따로 추적하면 동작이 멈춘 단계를 좁힐 수 있습니다.
