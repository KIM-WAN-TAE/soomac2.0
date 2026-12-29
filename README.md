**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# AIoT · 공구 전달 로봇 통합

공구 이름을 받아 카메라 좌표를 로봇 기준으로 변환한 뒤 팔과 그리퍼를 순서대로 움직이는 팀 시스템입니다. 자연어 인터페이스와 실제 장비 제어 사이의 연결을 확인할 수 있습니다.

## System architecture

The command coordinator joins language intent, a camera transform and tool observations. Hardware completion arrives on independent arm and gripper channels.

[![Tool delivery with DongSoo](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>Mermaid 다이어그램 펼치기</summary>

```mermaid
flowchart TD
A["/aiot/string/llm_cmd"] --> B["Command coordinator"]
C["/aiot/matrix/camera"] --> B
B -->|/aiot/string/tool_info| D["Tool detector"]
D -->|/aiot/array/tool_pose| B
B -->|/aiot/custom/command| E["DongSoo client"]
E --> F["dongsoo_executor"]
E -->|/aiot/string/client_done| B
B --> G["Gripper"]
G -->|/aiot/string/gripper_done| B
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_command_centor.py) | Intent, transform and tool pose | Dispatch arm and gripper requests using separate message types. |
| [Tool detector](src/dongsoo_vision_pkg/dongsoo_vision_pkg/tool_detect.py) | Tool selection | Publish a pose under the AIoT namespace. |
| [Client](src/dongsoo_control_pkg/dongsoo_control_pkg/dongsoo_client_node.py) | DongSooCommand | Invoke the executor and report client completion. |

## 코드에서 확인할 지점

먼저 llm_callback과 cam_callback에서 요청한 도구와 좌표가 일치하는지 봅니다. 이후 cam_coor_callback의 변환 행렬과 client_done_callback의 완료 상태를 구분해 점검합니다.
