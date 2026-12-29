**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# DongSoo · 자세 명령과 모터 실행 분리

초기 ROS 2 실험입니다. 카메라에서 관측한 물체 좌표를 작업 명령으로 바꾸는 부분과 실제 모터 목표값을 내보내는 부분 사이에 서비스 경계를 뒀습니다.

## System architecture

The coordinator transforms the camera observation into an arm target. The server publishes separate arm and wrist commands, then reports movement completion to the coordinator.

[![DongSoo pose requests and motor commands](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Tool detector · /info/array/target_obj_array"])
    B(["Camera transform · /info/matrix/camera"])
    C(["Joint feedback · /motor/position"])
    D["dongsoo_command_centor.py · Transform point · choose next pose"]
    E["DongsooClient · Queue pose and wrist goals"]
    F["dongsoo_server.py · IK · trajectory interpolation"]
    G(["/motor/command_position · Int32MultiArray · arm"])
    H(["/motor/command_dxl5_position · Int32MultiArray · wrist"])
    A -->|"XYZ · roll"| D
    B -->|"matrix"| D
    C -->|"pulses"| D
    D -->|"/command/array/pose"| E
    E -->|"dongsoo_executor"| F
    F -->|"joint targets"| G
    F -->|"wrist target"| H
    F -.->|" /info/string/movement_done"| D
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_command_centor.py) | Target array and camera transform | Request a pose while listening for motion completion. |
| [Client](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_client.py) | Pose, orientation and duration | Forward structured requests to the executor. |
| [Server](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py) | Gripper transform and joint feedback | Route arm and wrist commands separately and publish completion. |

## 코드에서 확인할 지점

서비스 입력에서 위치와 손목 명령이 분리되는 지점을 확인합니다. 관절 피드백과 그리퍼 변환 행렬을 확인한 뒤 모터 ID와 영점 설정을 실제 장비와 대조하세요.
