**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# DongSoo · 자세 명령과 모터 실행 분리

## 코드 개요

초기 ROS 2 실험입니다. 카메라에서 관측한 물체 좌표를 작업 명령으로 바꾸는 부분과 실제 모터 목표값을 내보내는 부분 사이에 서비스 경계를 뒀습니다.

**팀 구현과 역할** · 팀 코드에는 실제 모터와 같은 피드백 토픽을 사용하는 모의 노드가 있습니다. 손목 요청과 팔 위치 요청이 서로 다른 채널로 도착하는지 장비 없이 확인할 수 있습니다.

[`DongSooExecutor.srv`](src/dongsoo_interfaces/srv/DongSooExecutor.srv) · [`dongsoo_server.py`](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py) · [`motor_dummy.py`](src/dongsoo_py_pkg/dongsoo_py_pkg/motor_dummy.py)

[아키텍처](#system-architecture) · [빠른 실행](#빠른-실행)

## System architecture

**How does a camera target move the arm and wrist?** The coordinator converts the detected position into the robot’s frame. The client sends one pose request to the executor, which publishes separate arm and wrist targets. The dashed line signals when the next move can start.

[![DongSoo pose requests and motor commands](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Tool detector · /info/array/target_obj_array"])
    B(["Camera transform · /info/matrix/camera"])
    C(["Joint feedback · /motor/position"])
    D["dongsoo_command_centor.py · Convert camera coordinates into a target pose"]
    E["DongsooClient · Queue the pose, wrist target and duration"]
    F["dongsoo_server.py · Solve joint angles and interpolate the motion"]
    G(["/motor/command_position · Arm motor targets · Int32MultiArray"])
    H(["/motor/command_dxl5_position · Wrist target · Int32MultiArray"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class D,E,F operation
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class G,H result
    A -->|"XYZ · roll"| D
    B -->|"matrix"| D
    C -->|"pulses"| D
    D -->|"/command/array/pose"| E
    E -->|"dongsoo_executor"| F
    F -->|"joint targets"| G
    F -->|"wrist target"| H
    F -.->|"/info/string/movement_done"| D
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_command_centor.py) | Target array and camera transform | Request a pose while listening for motion completion. |
| [Client](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_client.py) | Pose, orientation and duration | Forward structured requests to the executor. |
| [Server](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py) | Gripper transform and joint feedback | Route arm and wrist commands separately and publish completion. |

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch archive/dongsoo-motion --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12** · 저장소 루트에서 실행합니다.

```bash
python3 - <<'PY'
from pathlib import Path
request, response = Path('src/dongsoo_interfaces/srv/DongSooExecutor.srv').read_text().split('---')
print(request.strip())
print('response', response.strip())
PY
```

위치 3개와 방향·시간·손목 요청 다음에 `bool success`가 나옵니다.

### 실제 구동 조건과 순서

먼저 ROS 2 패키지 의존성을 설치합니다. 실제 모터 노드를 끈 상태에서 모의 노드만 실행하고 다른 터미널에서 `ros2 topic echo /motor/position --once`를 확인합니다.

```bash
colcon build --base-paths src --packages-up-to dongsoo_py_pkg
source install/setup.bash
ros2 run dongsoo_py_pkg motor_dummy
```

## 코드에서 확인할 지점

서비스 입력에서 위치와 손목 명령이 분리되는 지점을 확인합니다. 관절 피드백과 그리퍼 변환 행렬을 확인한 뒤 모터 ID와 영점 설정을 실제 장비와 대조하세요.
