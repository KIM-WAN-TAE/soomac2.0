**한국어** · [English](README.en.md)　 /　[프로필](https://github.com/KIM-WAN-TAE)

# SooMAC | 블록과 공구의 파지 자세 추정

[동국대학교 SooMAC 팀 저장소](https://github.com/dongguk-soomac/soomac)의 개인 포크입니다. 기본 브랜치에는 팀의 비전·제어·GUI 코드가 있습니다. 제가 작업한 ROS 2 비전 코드는 **[zeus_wt 브랜치](https://github.com/KIM-WAN-TAE/soomac2.0/tree/zeus_wt/src/vision_node)**에서 확인할 수 있습니다.

[블록 검출 구현 기록](https://github.com/KIM-WAN-TAE/soomac2.0/commit/4fc963944) · [블록 자세 추정](https://github.com/KIM-WAN-TAE/soomac2.0/blob/zeus_wt/src/vision_node/vision_node/block_detect.py) · [공구 방향 추정](https://github.com/KIM-WAN-TAE/soomac2.0/blob/zeus_wt/src/vision_node/vision_node/tool_detect.py)

## 블록은 평면에서, 공구는 손잡이에서 기준을 찾습니다

| 대상 | 문제 | 구현 |
| --- | --- | --- |
| 블록 | RGB 박스의 중심과 실제 윗면 중심이 어긋남 | 마스크 안의 깊이를 3D 점으로 복원합니다. 통계·반경 필터로 이상점을 걷어낸 뒤 RANSAC으로 평면을 찾습니다. |
| 블록 자세 | 프레임마다 주성분 축의 부호가 바뀔 수 있음 | 평면 법선과 PCA 장축을 구한 뒤 카메라 X축을 평면에 투영해 장축의 부호를 맞춥니다. |
| 공구 | 축 방향만으로는 손잡이와 날을 구분하기 어려움 | 마스크의 볼록 껍질에 회전 사각형을 맞추고 양 끝의 폭, 두께와 뾰족한 정도를 비교합니다. |

## 통합 지점

[블록 발행 노드](https://github.com/KIM-WAN-TAE/soomac2.0/blob/zeus_wt/src/vision_node/vision_node/block_detect_node.py)는 행렬과 위치·자세를 별도 토픽으로 발행합니다. 공구 노드는 `/info/array/target_obj_array`로 위치 세 값과 회전각을 전달합니다. 위치는 m, 회전각은 도 단위입니다.

ROS 2, RealSense, 카메라 내부 파라미터, Open3D, OpenCV, Ultralytics와 작업에 맞는 가중치가 필요합니다. 로봇 좌표계로 옮기기 전 카메라 외부 보정을 확인해야 합니다. 이 페이지는 비전 코드의 판단 과정을 설명하며 전체 팀 시스템의 파지 성공률을 제시하지 않습니다.

## 팀 프로젝트 구조

[비전](src/vision/) · [로봇 제어](src/control/) · [사용자 화면](src/gui/) · [메시지](msg/) · [서비스](srv/)
