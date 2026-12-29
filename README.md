**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# AIoT · 공구 전달 로봇 통합

## 코드 개요

공구 이름을 받아 카메라 좌표를 로봇 기준으로 변환한 뒤 팔과 그리퍼를 순서대로 움직이는 팀 시스템입니다. 자연어 인터페이스와 실제 장비 제어 사이의 연결을 확인할 수 있습니다.

**팀 구현과 역할** · 도구 이름, 카메라 좌표, 팔·그리퍼 응답의 도착 시점이 다릅니다. 팀 제어기는 변환이 준비된 뒤에만 도구 위치를 로봇 기준으로 해석합니다.

[`dongsoo_command_centor.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) · [`dh_module.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dh_module.py) · [`dongsoo_client_node.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py)

[아키텍처](#system-architecture) · [빠른 실행](#빠른-실행)

## System architecture

**How does a tool request turn into a completed delivery?** Read the three paths as separate exchanges. Vision returns the selected tool’s pose, the arm client reports motion completion and the gripper acknowledges its command. The coordinator uses the response for the active step before deciding whether to continue or publish `/task/done`.

[![DongSoo tool request and acknowledgements](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Language command · /aiot/string/llm_cmd"])
    B(["Camera transform · /aiot/matrix/camera"])
    C(["Motor feedback · present_motor_pulse"])
    D["dongsoo_command_centor.py · Choose the tool and dispatch the current step"]
    E["tool_detect.py · /aiot/string/tool_info"]
    F["dongsoo_client_node · /aiot/custom/command"]
    G["Gripper · /aiot/string/gripper_command"]
    H["Tool pose callback · /aiot/array/tool_pose"]
    I["dongsoo_server_node · dongsoo_executor"]
    J["Gripper callback · /aiot/string/gripper_done"]
    K{"Coordinator · loop() · Check arm result on /aiot/string/client_done"}
    L(["/task/done · String · task complete"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class D,E,F,G,H,I,J operation
    classDef decision fill:#fff5dc,stroke:#b7761a,color:#7a4505,stroke-width:2px
    class K decision
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class L result
    A -->|"JSON"| D
    B -->|"matrix"| D
    C -->|"state"| D
    D -->|"tool request"| E
    D -->|"arm request"| F
    D -->|"gripper request"| G
    E -->|"RGB-D pose"| H
    F -->|"DongSooExecutor"| I
    G -->|"completion"| J
    H -->|"target pose"| K
    I -->|"arm result via client"| K
    J -->|"gripper state"| K
    K -->|"finished"| L
    K -.->|"start the next step"| D
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) | Intent, transform and tool pose | Dispatch arm and gripper requests using separate message types. |
| [Tool detector](src/dongsoo_vision_pkg/dongsoo_vision_pkg/tool_detect.py) | Tool selection | Publish a pose under the AIoT namespace. |
| [Client](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py) | DongSooCommand | Invoke the executor and report client completion. |

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch project/aiot-tools --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12 · NumPy** · 저장소 루트에서 실행합니다.

```bash
PYTHONPATH=src/dongsoo_control_pkg/dongsoo_control_pkg/ python3 - <<'PY'
from dh_module import fk
joint = dict(theta=0, d=0, a=2, alpha=0)
print(fk([joint, joint])[:3, 3].tolist())
PY
```

회전이 없는 길이 2의 두 링크를 연결하면 `[4.0, 0.0, 0.0]`입니다. 실제 로봇의 보정값은 별도로 필요합니다.

### 실제 구동 조건과 순서

먼저 ROS 2 패키지 의존성을 설치합니다. 실제 드라이버를 끈 테스트 환경에서 `ros2 topic info /aiot/array/tool_pose`로 입력을 확인합니다. 실행기 서비스와 그리퍼 응답이 없으면 작업은 완료되지 않습니다.

```bash
colcon build --base-paths src --packages-up-to dongsoo_control_pkg
source install/setup.bash
ros2 run dongsoo_control_pkg command_centor_node
```

## 코드에서 확인할 지점

먼저 llm_callback과 cam_callback에서 요청한 도구와 좌표가 일치하는지 봅니다. 이후 cam_coor_callback의 변환 행렬과 client_done_callback의 완료 상태를 구분해 점검합니다.
