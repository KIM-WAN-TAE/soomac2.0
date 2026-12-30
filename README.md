**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS 자유 미션 · 공구 요청부터 반납까지

## 언제 사용하나요?

공구를 건네준 뒤 원래 보관 칸에 되돌려 놓는 로봇입니다. 공구를 집는 순간의 위치와 사용자가 돌려줄 때의 위치를 구분합니다.

> **예시** · 니퍼가 가운데 칸에 있었는데 사용자가 오른쪽에서 돌려줘도 복귀 목적지는 가운데입니다. 처음 집을 때 가장 가까운 보관 칸을 공구 이름과 함께 저장하기 때문입니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [요청 연결](src/zeus_controller/zeus_controller/zeus_control_main.py#L189-L211) | 명령에서 도구와 작업을 읽고 해당 공구의 검출 결과를 기다립니다. |
| [위치 기억](src/zeus_controller/zeus_controller/zeus_control_main.py#L91-L109) | `return_goal_memory()`가 처음 집은 위치에서 가장 가까운 보관 칸을 선택합니다. |
| [동작 확인](src/zeus_controller/zeus_controller/zeus_control_main.py#L146-L162) | 팔과 그리퍼의 응답을 별도 토픽으로 받습니다. 대기 중 어느 쪽에서든 `done` 또는 `success`가 오면 같은 완료 상태로 바뀝니다. |

**팀 구현과 역할** · 제가 맡은 공구 방향 추정이 팀의 전달·반납 로직에 연결되는 부분입니다. 보관 칸 좌표는 대회 작업대 기준입니다.

[아키텍처](#시스템-아키텍처) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.en.md#system-architecture)

처음 공구를 집을 때 가장 가까운 보관 칸을 **공구 이름과 함께 저장**합니다. 반납 시에는 영상으로 집을 위치를 다시 찾고, 저장한 칸을 내려놓을 위치로 사용합니다.

[![ZEUS · 공구의 현재 위치와 반납 위치 관리](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **작업 선택** · 언어 명령에서 공구와 전달·반납 모드를 읽습니다. 길이 측정값은 별도 입력입니다. 제어기가 `/zeus/string/tool_info`로 대상 이름을 보내면 인식기는 `/zeus/array/tool_pos`로 자세를 돌려줍니다.
2. **보관 칸 기억** · 팔의 현재 관절각으로 카메라 좌표를 로봇 좌표로 바꿉니다. 처음 집을 때 `return_goal_memory()`가 물체의 y 좌표와 가장 가까운 보관 칸을 찾아 공구 이름에 연결합니다.
3. **집기와 반납** · 전달할 때는 검출 위치에서 집어 사용자 쪽으로 이동합니다. 반납할 때는 공구를 새로 찾되 내려놓을 위치는 저장한 칸에서 가져옵니다. 팔 이동은 `/zeus_exec`, 그리퍼 동작은 별도 토픽을 사용합니다.
4. **단계 완료** · 팔과 그리퍼의 응답은 서로 다른 토픽에서 같은 대기 상태를 갱신합니다. 응답을 받아 순서를 진행하고 마지막에 `/task/done`을 발행합니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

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

<details>
<summary>관련 소스와 인터페이스</summary>

| 구성 요소 | 입력 | 처리와 출력 |
| --- | --- | --- |
| [제어기](src/zeus_controller/zeus_controller/zeus_control_main.py) | 의도·공구 자세·로봇 상태 | 집을 때 공구별로 보관 칸을 저장합니다. |
| [검출기](src/zeus_vision/zeus_vision/tool_detect.py) | 공구 이름과 영상 | 선택한 공구의 자세를 발행합니다. |
| [팔 클라이언트](src/zeus_controller/zeus_controller/zeus_client.py) | 이동 목표 | 실행 서비스 호출 결과를 미션 노드에 돌려줍니다. |

[`zeus_control_main.py`](src/zeus_controller/zeus_controller/zeus_control_main.py) · [`tool_detect.py`](src/zeus_vision/zeus_vision/tool_detect.py) · [`zeus_client.py`](src/zeus_controller/zeus_controller/zeus_client.py) · [`dh_module.py`](src/zeus_controller/zeus_controller/dh_module.py)

</details>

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
