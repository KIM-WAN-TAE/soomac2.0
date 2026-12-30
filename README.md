**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# AIoT · 공구 전달 로봇 통합

## 언제 사용하나요?

“니퍼 가져다줘”라는 요청을 받은 뒤 실제 공구의 위치를 찾아 팔과 그리퍼가 순서대로 움직이게 합니다. 요청이 정상적으로 해석됐는데도 로봇이 움직이지 않을 때 연결 상태를 확인할 수 있습니다.

> **예시** · 카메라에서 앞쪽으로 30 cm인 위치가 로봇 받침대에서도 앞쪽으로 30 cm인 것은 아닙니다. 카메라 위치와 기울기를 적용한 뒤에야 팔이 쓸 수 있는 목표가 됩니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [도구 선택](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py#L181-L202) | 언어 명령에서 도구 이름과 작업 모드를 읽고 처리 순서를 선택합니다. |
| [위치 변환](src/dongsoo_control_pkg/dongsoo_control_pkg/dh_module.py#L13-L17) | 카메라에서 받은 점에 변환 행렬을 곱해 로봇 기준 좌표를 얻습니다. |
| [실행 확인](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py#L136-L155) | 팔과 그리퍼의 완료 신호는 같은 대기 상태를 갱신합니다. 팔에서 `fail`이나 `error`가 오면 실패로 처리합니다. |

**팀 구현과 역할** · 팀 제어기와 도구 인식 모듈 사이의 연결을 다룹니다. 아래 예제로 장비를 연결하기 전에 좌표 계산부터 확인할 수 있습니다.

[아키텍처](#시스템-아키텍처) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.en.md#system-architecture)

공구 이름으로 인식 대상을 고르고 카메라 좌표를 로봇 좌표로 바꿉니다. 팔과 그리퍼는 서로 다른 토픽으로 응답하지만, 제어기는 **현재 동작의 성공 응답**을 받아야 다음 단계로 넘어갑니다.

[![AIoT · 공구 위치 변환과 동작 순서 제어](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **요청 해석** · `/aiot/string/llm_cmd`에서 작업 모드와 공구를 읽고 실행 순서를 정합니다. `/aiot/string/tool_info`로 찾을 공구를 인식기에 알립니다.
2. **위치 변환** · 인식기가 `/aiot/array/tool_pose`로 카메라 기준 위치를 돌려줍니다. 제어기는 카메라 변환 행렬로 로봇 기준 좌표를 구하고 현재 모터 위치를 참고해 목표를 만듭니다.
3. **동작 분배** · 팔 목표는 클라이언트가 `dongsoo_executor`로 전달합니다. 손가락을 열거나 닫는 단계에서는 `/aiot/string/gripper_command`를 사용합니다.
4. **완료 처리** · 팔의 `client_done`과 그리퍼의 `gripper_done`은 같은 대기 상태를 갱신합니다. 성공 응답이 오면 다음 단계로 넘어가고 마지막 단계 뒤에 `/task/done`을 보냅니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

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

<details>
<summary>관련 소스와 인터페이스</summary>

| 구성 요소 | 입력 | 처리와 출력 |
| --- | --- | --- |
| [제어기](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) | 의도·변환 행렬·공구 자세 | 팔과 그리퍼에 서로 다른 메시지를 보냅니다. |
| [공구 인식기](src/dongsoo_vision_pkg/dongsoo_vision_pkg/tool_detect.py) | 공구 이름 | 카메라 기준 공구 자세를 발행합니다. |
| [클라이언트](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py) | 팔 이동 명령 | 실행 서비스를 호출하고 이동 결과를 알립니다. |

[`dongsoo_command_centor.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) · [`tool_detect.py`](src/dongsoo_vision_pkg/dongsoo_vision_pkg/tool_detect.py) · [`dongsoo_client_node.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py) · [`dh_module.py`](src/dongsoo_control_pkg/dongsoo_control_pkg/dh_module.py)

</details>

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
