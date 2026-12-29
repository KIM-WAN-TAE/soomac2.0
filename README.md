**한국어** · [English](README.en.md)　 /　[프로필](https://github.com/KIM-WAN-TAE)

# SooMAC | 블록과 공구의 파지 자세 추정

**2025.11 · 제우스 로봇 챌린지 산업통상자원부 장관상**

로봇팔 대회팀 팀장으로 공통 미션의 블록 자세 추정과 자유 미션의 공구 방향 인식을 담당했습니다.

[동국대학교 SooMAC 팀 저장소](https://github.com/dongguk-soomac/soomac)의 개인 포크입니다. 기본 브랜치에는 팀의 비전·제어·GUI 코드가 있습니다. 제가 작업한 ROS 2 비전 코드는 **[project/zeus-vision 브랜치](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-vision/src/vision_node)**에서 확인할 수 있습니다.

[블록 검출 구현 기록](https://github.com/KIM-WAN-TAE/soomac2.0/commit/4fc963944) · [블록 자세 추정](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/block_detect.py) · [공구 방향 추정](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/tool_detect.py)

## 두 가지 파지 실험

| Block task | Tool orientation |
| --- | --- |
| <img src="docs/portfolio/block-task.png" alt="Block challenge workspace" width="390"> | <img src="docs/portfolio/tool-mask.png" alt="Tool instance mask and oriented box" width="300"> |
| 공통 미션에서 팀이 **5분간 41개 중 24개**를 집어 8팀 중 2위를 기록했습니다. | 공구의 파지 자세를 **20회 중 18회** 올바르게 추정했습니다. 로봇이 집기 전의 자세 추정 단계만 평가한 수치입니다. |

[점 분포와 축 비교 원본 · 2621 × 968](docs/portfolio/block-axes.png) · [실제 그리퍼와 공구 원본](docs/portfolio/tool-grasp.png)

## 브랜치별 구현

- [`project/zeus-vision`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-vision) · 블록 평면 추정과 공구 손잡이 구분
- [`project/zeus-blocks`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-blocks) · 블록 공통 미션의 비전·제어 연동
- [`project/zeus-tools`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-tools) · 언어 명령부터 공구 전달 완료까지
- [`project/aiot-tools`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/aiot-tools) · AIoT 로봇팔의 공구 인식과 서비스 호출
- [`archive/zeus-controller`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/archive/zeus-controller) · 초기 ZEUS 클라이언트와 서버
- [`archive/dongsoo-motion`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/archive/dongsoo-motion) · DongSoo 좌표 변환과 모터 제어
- [`archive/ros1-task-tailor`](https://github.com/KIM-WAN-TAE/soomac2.0/tree/archive/ros1-task-tailor) · ROS 1 작업 선택과 이미지 수집

## System architecture

The default branch contains the original ROS 1 team system. The ROS 2 ZEUS work is documented in the project branches above. These versions have different message contracts.

[![Camera-guided manipulation](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>Mermaid 다이어그램 펼치기</summary>

```mermaid
flowchart TD
A["Task selection"] -->|/task_name| B["VisionNode"]
C["RealSense RGB and depth"] --> B
D["Camera readiness"] -->|/camera_ready| B
B --> E["/vision"]
B --> F["/rgb_frame and /depth_frame"]
G["ControlNode"] --> H["/action_req and /start"]
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [VisionNode](src/vision/VisionNode.py) | Task name, camera status and RGB-D | Expose vision results and image streams for inspection. |
| [ControlNode](src/control/ControlNode.py) | Control requests | Publish action requests separately from perception. Check the message definitions before replay. |
| [Interfaces](msg/) | ROS 1 message definitions | Compare with the [service definitions](srv/) before changing a node boundary. |

## 블록은 평면에서, 공구는 손잡이에서 기준을 찾습니다

| 대상 | 문제 | 구현 |
| --- | --- | --- |
| 블록 | RGB 박스의 중심과 실제 윗면 중심이 어긋남 | 마스크 안의 깊이를 3D 점으로 복원합니다. 통계·반경 필터로 이상점을 걷어낸 뒤 RANSAC으로 평면을 찾습니다. |
| 블록 자세 | 프레임마다 주성분 축의 부호가 바뀔 수 있음 | 평면 법선과 PCA 장축을 구한 뒤 카메라 X축을 평면에 투영해 장축의 부호를 맞춥니다. |
| 공구 | 축 방향만으로는 손잡이와 날을 구분하기 어려움 | 마스크의 볼록 껍질에 회전 사각형을 맞추고 양 끝의 폭, 두께와 뾰족한 정도를 비교합니다. |

## 통합 지점

[블록 발행 노드](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/block_detect_node.py)는 행렬과 위치·자세를 별도 토픽으로 발행합니다. 공구 노드는 `/info/array/target_obj_array`로 위치 세 값과 회전각을 전달합니다. 위치는 m, 회전각은 도 단위입니다.

ROS 2, RealSense, 카메라 내부 파라미터, Open3D, OpenCV, Ultralytics와 작업에 맞는 가중치가 필요합니다. 로봇 좌표계로 옮기기 전 카메라 외부 보정을 확인해야 합니다.

## 팀 프로젝트 구조

[비전](src/vision/) · [로봇 제어](src/control/) · [사용자 화면](src/gui/) · [메시지](msg/) · [서비스](srv/)
