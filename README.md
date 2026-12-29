**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS 공통 미션 · 블록 파지와 적재

## 코드 개요

무작위로 놓인 블록을 제한 시간 안에 집기 위해 블록 위치와 낙하 지점을 따로 관리했습니다. 팀은 공통 미션에서 5분간 41개 중 24개를 집어 8팀 중 2위를 기록했습니다.

**팀 구현과 역할** · 블록의 파지 위치와 색상별 낙하 지점을 분리했습니다. 제 비전 모듈이 전달한 자세를 팀 제어기에서 어떻게 변환하고 다음 단계로 넘기는지 보여 줍니다.

[`zeus_main_control.py`](src/zeus_controller/zeus_controller/zeus_main_control.py) · [`dh_module.py`](src/zeus_controller/zeus_controller/dh_module.py) · [`zeus_client.py`](src/zeus_controller/zeus_controller/zeus_client.py)

[아키텍처](#system-architecture) · [빠른 실행](#빠른-실행)

## System architecture

**What triggers the next block movement?** The mission requests a block and combines its pose with the drop location. The arm client calls `/zeus_exec` and reports the result on `/zeus/string/service_done`. Follow the dashed return path to see when the mission can advance.

[![ZEUS block selection and arm execution](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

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

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Mission](src/zeus_controller/zeus_controller/zeus_main_control.py) | Block pose and arm state | Issue separate arm and gripper requests. Inspect the active phase when a pose arrives. |
| [Client](src/zeus_controller/zeus_controller/zeus_client.py) | ZeusMainCommand | Translate the topic request into a ZeusExecutor call and relay completion. |
| [Server](src/zeus_controller/zeus_controller/zeus_server.py) | Execution request and robot state | Publish the low-level command on `/zeus/string/binary_command`. |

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
