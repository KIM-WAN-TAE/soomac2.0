**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS · 초기 제어기와 서비스 연동

초기 구현에서는 클라이언트가 블록 인식 요청과 팔의 상태를 함께 관리했습니다. 공통 미션 브랜치와 비교하면 과제 순서와 하드웨어 명령이 어떻게 분리됐는지 볼 수 있습니다.

## System architecture

The client owns task progress in this prototype. It sends motion through `/zeus_exec` and addresses the gripper separately. The server uses joint and Cartesian feedback.

[![ZEUS client and executor](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Block pose · /zeus/array/block_pose"])
    B(["Drop zone · /zeus/array/drop_point"])
    C(["Arm feedback · joint_state · xy_state"])
    D["ZeusClientNode · Select block · transform pose · sequence moves"]
    E(["Gripper · /zeus/string/gripper_command"])
    F(["Wrist angle · /zeus/string/target_angle"])
    G["zeus_server · ZeusExecutor"]
    H(["/zeus/string/binary_command · String · arm motion"])
    A -->|"pose"| D
    B -->|"target"| D
    C -->|"state"| D
    D -->|"command"| E
    D -->|"angle"| F
    D -->|"/zeus_exec"| G
    G -->|"publish"| H
    C -.->|" joint_state · xy_state"| G
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Client](src/zeus_controller/zeus_controller/zeus_client.py) | `/zeus/array/block_pose` and `/zeus/array/drop_point` | Track perception and arm state while dispatching the task. |
| [Server](src/zeus_controller/zeus_controller/zeus_server.py) | ZeusExecutor request | Use joint and Cartesian feedback when handling motion commands. |
| [Vision](src/zeus_vision/zeus_vision/) | Camera data | Compare the available block detection variants before choosing an entry point. |

## 코드에서 확인할 지점

검출 좌표, 낙하 좌표, 현재 관절 상태의 세 입력을 구분합니다. 그리퍼 각도 요청과 팔 이동 요청을 따로 추적하면 동작이 멈춘 단계를 좁힐 수 있습니다.
