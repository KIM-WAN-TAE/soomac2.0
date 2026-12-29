**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS 공통 미션 · 블록 파지와 적재

무작위로 놓인 블록을 제한 시간 안에 집기 위해 블록 위치와 낙하 지점을 따로 관리했습니다. 팀은 공통 미션에서 5분간 41개 중 24개를 집어 8팀 중 2위를 기록했습니다.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-task.png" width="680" alt="ZEUS · Block picking and placement">

## System architecture

The block task separates mission decisions from service execution. The mission requests a pose, sends the arm command and listens for completion before the next step.

[![Picking and placing blocks](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>Mermaid 다이어그램 펼치기</summary>

```mermaid
flowchart TD
A["zeus_main_control"] -->|/zeus/string/block_order| B["Block vision"]
B -->|/zeus/array/block_pose| A
A -->|/zeus/custom/client_command| C["zeus_client"]
C -->|/zeus_exec| D["zeus_server"]
C -->|/zeus/string/service_done| A
A -->|/zeus/string/gripper_command| E["Gripper"]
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
