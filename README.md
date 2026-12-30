**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# DongSoo · 자세 명령과 모터 실행 분리

## 언제 사용하나요?

물체 위치를 받은 뒤 로봇의 팔과 손목이 어떤 명령을 받는지 확인하는 ROS 2 코드입니다. 실제 모터 대신 모의 노드로 피드백을 시험할 수 있습니다.

> **예시** · 팔은 목표에 도착했는데 손목만 돌지 않는다면 위치 명령과 손목 명령을 따로 확인합니다. 같은 요청에서 두 명령이 서로 다른 경로로 나갑니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [작업 요청](src/dongsoo_interfaces/srv/DongSooExecutor.srv) | 위치, 바라볼 방향, 이동 시간과 손목 각도를 하나의 서비스 요청으로 전달합니다. |
| [경로 계산](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py#L141-L231) | 서버가 팔 관절과 손목의 중간 목표를 각각 계산합니다. |
| [모의 피드백](src/dongsoo_py_pkg/dongsoo_py_pkg/motor_dummy.py#L100-L118) | 가상 모터가 위치·속도·전류를 발행해 제어기의 수신 동작을 확인할 수 있습니다. |

**팀 구현과 역할** · 팀의 초기 제어 구조입니다. 빠른 실행은 요청 형식을 확인합니다. 모의 노드로 피드백을 시험하는 방법은 그 아래에 있습니다.

[아키텍처](#시스템-아키텍처) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.en.md#system-architecture)

카메라에서 본 공구 위치를 현재 관절값과 보정 행렬로 로봇 좌표로 변환합니다. 서버는 팔과 손목의 목표를 따로 보내고, 제어기는 **이동 완료 신호를 받은 뒤에만** 다음 자세를 요청합니다.

[![Dongsoo · 검출 위치에서 팔과 손목의 목표 계산](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **목표 계산** · 제어기가 검출된 위치·회전각과 카메라 변환 행렬을 읽습니다. 현재 관절 위치를 반영해 로봇 기준 목표를 만들고 `/command/array/pose`로 보냅니다.
2. **이동 요청** · 클라이언트가 위치, 바라볼 방향, 이동 시간, 손목 각도를 묶어 `dongsoo_executor`를 호출합니다. 서버는 목표 자세에 맞는 관절각과 중간 지점을 계산합니다.
3. **모터별 실행** · 팔은 `/motor/command_position`, 손목은 `/motor/command_dxl5_position`으로 목표를 받습니다. `/info/string/movement_done`이 제어기에 돌아와야 다음 이동으로 넘어갑니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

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
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class D,E,F operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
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

<details>
<summary>관련 소스와 인터페이스</summary>

| 구성 요소 | 입력 | 처리와 출력 |
| --- | --- | --- |
| [제어기](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_command_centor.py) | 목표 배열과 변환 행렬 | 팔의 좌표계에서 이동할 자세를 정합니다. |
| [클라이언트](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_client.py) | 자세·시간·손목 각도 | 실행 서비스에 하나의 요청을 보냅니다. |
| [서버](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py) | 그리퍼 변환과 관절 피드백 | 팔과 손목 명령을 나누고 이동 완료를 알립니다. |

[`dongsoo_command_centor.py`](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_command_centor.py) · [`dongsoo_client.py`](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_client.py) · [`dongsoo_server.py`](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py) · [`DongSooExecutor.srv`](src/dongsoo_interfaces/srv/DongSooExecutor.srv) · [`motor_dummy.py`](src/dongsoo_py_pkg/dongsoo_py_pkg/motor_dummy.py)

</details>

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
