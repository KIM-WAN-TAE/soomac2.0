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

[아키텍처](#system-architecture) · [빠른 실행](#빠른-실행)

## System architecture

**Which commands go to the arm and which go to the gripper?** `ZeusClientNode` reads the detected block, its destination and the current arm state. Follow the right branch for motion through `/zeus_exec`. The other two branches send gripper commands and target angles.

[![ZEUS client and executor](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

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
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class D,G operation
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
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
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Client](src/zeus_controller/zeus_controller/zeus_client.py) | `/zeus/array/block_pose` and `/zeus/array/drop_point` | Track perception and arm state while dispatching the task. |
| [Server](src/zeus_controller/zeus_controller/zeus_server.py) | ZeusExecutor request | Use joint and Cartesian feedback when handling motion commands. |
| [Vision](src/zeus_vision/zeus_vision/) | Camera data | Compare the available block detection variants before choosing an entry point. |

[`ZeusExecutor.srv`](src/zeus_interfaces/srv/ZeusExecutor.srv) · [`zeus_client.py`](src/zeus_controller/zeus_controller/zeus_client.py) · [`zeus_server.py`](src/zeus_controller/zeus_controller/zeus_server.py)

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
