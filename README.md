**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS · 블록과 공구의 파지 자세 추정

## 언제 사용하나요?

카메라에서 물체를 찾은 뒤 로봇 손목을 어느 방향으로 돌릴지 결정합니다. 블록은 윗면에 맞춰 잡고 공구는 날을 피해 손잡이 쪽으로 접근해야 합니다.

> **예시** · 드라이버를 180도 돌려도 길쭉한 외곽선의 축은 같습니다. 그래서 축을 찾은 뒤 양 끝의 모양을 한 번 더 비교해 손잡이가 있는 방향을 결정합니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [블록 자세](src/vision_node/vision_node/block_detect_node.py#L79-L100) | 깊이 영상에서 윗면을 지지하는 점을 찾습니다. 평면 위에 남은 점이 50개 미만이면 자세를 반환하지 않습니다. |
| [손잡이 판별](src/vision_node/vision_node/tool_detect.py#L143-L193) | 일반 공구는 양 끝의 폭 차이를 먼저 봅니다. 차이가 작으면 두께와 뾰족함을 함께 비교합니다. |
| [출력 선택](src/vision_node/setup.py) | 블록 노드는 3차원 자세를, 공구 노드는 카메라 기준 중심점과 손목 회전각을 발행합니다. |

**주요 기여** · 두 인식 방식을 구현했습니다. 공구 방향 평가에서 20회 중 18회 올바른 자세를 추정했습니다. 팔이 물체를 들기 전까지의 평가입니다.

[아키텍처](#시스템-아키텍처) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.en.md#system-architecture)

블록을 위에서 집으려면 윗면의 수직 방향이 필요합니다. 공구는 긴 축만으로 양 끝을 구별할 수 없어 **끝의 폭과 모양을 비교**합니다. 두 경로는 같은 RGB-D 입력에서 서로 다른 파지 정보를 계산합니다.

[![ZEUS · RGB-D · 블록의 표면 방향과 공구의 손잡이 추정](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **대상 선택** · 블록 요청은 `/zeus/string/block_order`, 공구 요청은 `/info/string/obj_name`으로 받습니다. 해당 노드가 영상에서 대상 영역을 분리한 뒤 같은 위치의 깊이를 읽습니다.
2. **블록 경로** · 영역 안의 점을 3차원으로 복원하고 이상점을 제거합니다. RANSAC으로 윗면을 찾고 평면의 수직 방향과 면 위의 주축으로 좌표계를 만듭니다. 평면을 지지하는 점이 50개 미만이면 자세를 내보내지 않습니다.
3. **공구 경로** · 회전 사각형의 긴 축 양끝을 비교해 손잡이 방향을 정합니다. 깊이의 중앙값과 카메라 보정값으로 공구 중심을 3차원으로 바꾸고 손목 회전각을 계산합니다.
4. **결과 전달** · 블록은 `/zeus/array/block_pose`에 위치와 축을, 공구는 `/info/array/target_obj_array`에 중심 좌표(m)와 회전각(도)을 보냅니다. 팔의 이동 경로는 후속 제어기가 계산합니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

```mermaid
flowchart TB
    A(["Block request · /zeus/string/block_order"])
    B(["Tool request · /info/string/obj_name"])
    C["block_detect_node.py · Extract the block from aligned RGB-D"]
    D["tool_detect.py · Extract the tool from aligned RGB-D"]
    E["Top surface points · Reconstruct 3D points and remove outliers"]
    F["Oriented box · Find the long axis of the tool mask"]
    G["Plane fit and principal axes · Fit with RANSAC and align to camera X"]
    H["choose_handle_tip · Compare the two ends of the tool"]
    I["Block frame · Origin and three perpendicular axes"]
    J["Tool center and angle · Use median depth and handle direction"]
    K(["/zeus/array/block_pose · Pose also on /zeus/xyzrpy/block_pose"])
    L(["/info/array/target_obj_array · x, y, z (m) · roll (°)"])
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,B source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class C,D,E,F,G,H,I,J operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class K,L result
    A -->|"block order"| C
    B -->|"tool name"| D
    C -->|"depth + intrinsics"| E
    D -->|"mask"| F
    E -->|"3D points"| G
    F -->|"end bands"| H
    G -->|"normal + major axis"| I
    H -->|"handle → tip"| J
    I -->|"matrix and pose"| K
    J -->|"position and roll"| L
```

</details>

### 공구를 180도 돌려도 손잡이를 찾는 방법

긴 축만 보면 두 끝의 방향이 모호합니다. 일반 공구는 폭 차이가 크면 넓은 쪽을 손잡이로 보고, 비슷하면 두께와 뾰족함까지 비교합니다. 버니어 캘리퍼스 전용 모드는 반대로 좁은 쪽을 선택합니다.

[![ZEUS · 공구 양 끝을 비교한 손잡이 판별](docs/architecture/runtime.ko.svg)](docs/architecture/runtime.ko.svg)

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

```mermaid
flowchart TB
    A(["Tool mask · Fit a rotated rectangle to the outline"])
    B["Project along the long axis · Sample a narrow region at each end"]
    C["First end · Width, radius and taper"]
    D["Opposite end · Width, radius and taper"]
    E{"choose_handle_tip · Compare widths, then resolve close scores"}
    F["Handle-to-tip direction · Smooth the roll angle"]
    G(["Aligned depth · Median depth and camera calibration"])
    H(["/info/array/target_obj_array · 3D midpoint (m) · roll (°)"])
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,G source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class B,C,D,F operation
    classDef decision fill:#bdd3ea,stroke:#3c7bbe,color:#162d46,stroke-width:2px
    class E decision
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class H result
    A -->|"mask points"| B
    B -->|"end A"| C
    B -->|"end B"| D
    C -->|"shape A"| E
    D -->|"shape B"| E
    E -->|"handle · tip"| F
    F -->|"midpoint · roll"| H
    G -->|"recover 3D location"| H
```

</details>

<details>
<summary>관련 소스와 인터페이스</summary>

| 구성 요소 | 입력 | 처리와 출력 |
| --- | --- | --- |
| [블록 기하 계산](src/vision_node/vision_node/block_detect.py) | 깊이에서 복원한 점 | 특이점을 거르고 평면과 주축을 구합니다. |
| [블록 노드](src/vision_node/vision_node/block_detect_node.py) | 블록 요청과 영상 | 중심과 직교하는 세 축으로 자세를 표현합니다. |
| [공구 노드](src/vision_node/vision_node/tool_detect.py) | 공구 이름과 영상 | 중심은 미터, 손목 회전각은 도 단위로 보냅니다. |

[`block_detect.py`](src/vision_node/vision_node/block_detect.py) · [`block_detect_node.py`](src/vision_node/vision_node/block_detect_node.py) · [`tool_detect.py`](src/vision_node/vision_node/tool_detect.py) · [`setup.py`](src/vision_node/setup.py)

</details>

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch project/zeus-vision --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12** · 저장소 루트에서 실행합니다.

```bash
python3 - <<'PY'
from pathlib import Path
import ast
for path in ('block_detect_node.py', 'tool_detect.py'):
    tree = ast.parse((Path('src/vision_node/vision_node') / path).read_text())
    for call in ast.walk(tree):
        if isinstance(call, ast.Call) and getattr(call.func, 'attr', '') in ('create_subscription', 'create_publisher'):
            print(path, call.func.attr, ast.unparse(call.args[1]))
PY
```

카메라 없이 구독·발행 토픽을 출력합니다. 블록은 `/zeus/array/block_pose`, 공구는 `/info/array/target_obj_array`를 확인하세요.

### 실제 구동 조건과 순서

먼저 ROS 2 패키지 의존성을 설치합니다. RealSense, Open3D, Ultralytics와 각 노드의 `WEIGHTS` 경로를 준비합니다. 공구 모드는 `ros2 run vision_node vision_node`로 별도 실행합니다.

```bash
colcon build --base-paths src --packages-up-to vision_node
source install/setup.bash
ros2 run vision_node block_detect_node
```

## 실험 화면

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-axes.png" width="680" alt="ZEUS · Grasp poses for blocks and tools">

## 코드에서 확인할 지점

깊이가 비거나 평면을 지지하는 점이 부족하면 자세를 신뢰하기 어렵습니다. 블록 노드의 get_plane_axes에서 최소 점 개수를, 공구 노드의 choose_handle_tip에서 양 끝을 비교하는 기준을 확인할 수 있습니다. 실제 제어 전에는 카메라 외부 보정과 축 방향을 점검해야 합니다.
