**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS 공통 미션 · 블록 파지와 적재

무작위로 놓인 블록을 제한 시간 안에 집기 위해 블록 위치와 낙하 지점을 따로 관리했습니다. 팀은 공통 미션에서 5분간 41개 중 24개를 집어 8팀 중 2위를 기록했습니다.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-task.png" width="680" alt="ZEUS · Block picking and placement">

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

## 코드에서 확인할 지점

블록 중심이 맞는데도 집는 위치가 어긋나면 block_pose_callback의 입력과 cal_base_to_cam의 좌표 변환을 나누어 확인합니다. 다음 단계로 넘어가지 않으면 client_state_callback과 advance_step의 순서를 확인합니다.
