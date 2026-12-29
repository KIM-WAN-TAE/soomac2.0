**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# DongSoo · 자세 명령과 모터 실행 분리

초기 ROS 2 실험입니다. 카메라에서 관측한 물체 좌표를 작업 명령으로 바꾸는 부분과 실제 모터 목표값을 내보내는 부분 사이에 서비스 경계를 뒀습니다.

## System architecture

The task layer requests an end-effector pose. A service boundary isolates motor commands and movement feedback from the camera and task code.

[![Pose requests and motor execution](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>Mermaid 다이어그램 펼치기</summary>

```mermaid
flowchart TD
A["Object coordinates and camera matrix"] --> B["Command coordinator"]
B -->|/command/array/pose| C["DongSoo client"]
C -->|dongsoo_executor| D["DongSoo server"]
D --> E["/motor/command_position"]
D --> F["/motor/command_dxl5_position"]
D -->|/info/string/movement_done| B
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
