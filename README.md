**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS 자유 미션 · 공구 요청부터 반납까지

## 코드 개요

사용자가 요청한 도구를 찾아 전달하고 다시 돌려놓는 과제입니다. 반납할 때는 처음 집었던 위치가 필요하므로 현재 검출한 자세와 반납용 위치를 구분합니다.

**팀 구현과 역할** · 제가 맡은 공구 방향 추정과 팀의 반납 로직이 만나는 지점입니다. 최초 파지 위치에서 보관 슬롯을 정해 두면 전달 후 새로 검출한 위치와 섞이지 않습니다.

[`zeus_control_main.py`](src/zeus_controller/zeus_controller/zeus_control_main.py) · [`dh_module.py`](src/zeus_controller/zeus_controller/dh_module.py) · [`zeus_client.py`](src/zeus_controller/zeus_controller/zeus_client.py)

[아키텍처](#system-architecture) · [빠른 실행](#빠른-실행)

## System architecture

**How does the robot know where to return a tool?** The controller saves the pickup pose in `return_goal_memory` before moving the tool. It can reuse that pose during return. The arm and gripper acknowledge their own commands, so the controller can tell which step has finished.

[![ZEUS tool selection and return](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Language command · /zeus/string/llm_cmd"])
    B(["Measurement · /zeus/float/length_val"])
    C(["Arm feedback · joint_state · xy_state"])
    D["zeus_control_main · Save the pickup pose for a later return"]
    E["tool_detect.py · /zeus/string/tool_info"]
    F["zeus_client · /zeus/custom/client_command"]
    G["Gripper · /zeus/string/gripper_command"]
    H["Tool pose callback · /zeus/array/tool_pos"]
    I["zeus_server · /zeus_exec"]
    J["Gripper callback · /zeus/string/gripper_done"]
    K{"Controller · advance_step · Check arm result on /zeus/string/service_done"}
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
    B -->|"cm"| D
    C -->|"state"| D
    D -->|"tool request"| E
    D -->|"arm request"| F
    D -->|"gripper request"| G
    E -->|"RGB-D pose"| H
    F -->|"ZeusExecutor"| I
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
| [Coordinator](src/zeus_controller/zeus_controller/zeus_control_main.py) | Intent, tool pose and robot state | Select a target and track arm and gripper acknowledgements independently. |
| [Detector](src/zeus_vision/zeus_vision/tool_detect.py) | Requested tool and RGB-D | Return the estimate on `/zeus/array/tool_pos`. This namespace differs from the standalone vision branch. |
| [Arm client](src/zeus_controller/zeus_controller/zeus_client.py) | Structured motion target | Call `/zeus_exec` and report the service result to the coordinator. |

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch project/zeus-tools --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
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

먼저 ROS 2 패키지 의존성을 설치합니다. 실제 드라이버를 끈 테스트 환경에서 `ros2 topic info /zeus/array/tool_pos`로 입력을 확인합니다. 실행기 서비스와 그리퍼 응답이 없으면 작업은 완료되지 않습니다.

```bash
colcon build --base-paths src --packages-up-to zeus_controller
source install/setup.bash
ros2 run zeus_controller main_controller
```

## 실험 화면

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/tool-mask.png" width="480" alt="ZEUS · Tool retrieval and return">

## 코드에서 확인할 지점

return_goal_memory에서 보관하는 위치와 tool_callback에서 받은 새 좌표를 비교합니다. 팔이 도착했는데 작업이 멈추면 서비스 응답과 그리퍼 완료 신호 중 어느 쪽이 빠졌는지 구분합니다.
