[한국어](README.md) · **English**　 /　[Profile](https://github.com/KIM-WAN-TAE/KIM-WAN-TAE/blob/main/README.en.md)

# SooMAC | Grasp pose estimation for blocks and tools

**November 2025 · Minister of Trade, Industry and Energy Award, ZEUS Robot Challenge**

I led the robot arm team and worked on block pose estimation for the common task and tool orientation for the open task.

This is my fork of the [Dongguk University SooMAC team project](https://github.com/dongguk-soomac/soomac). The default branch contains shared vision, control and GUI code. My ROS 2 vision work is on the **[project/zeus-vision branch](https://github.com/KIM-WAN-TAE/soomac2.0/tree/project/zeus-vision/src/vision_node)**.

[Block detection contribution](https://github.com/KIM-WAN-TAE/soomac2.0/commit/4fc963944) · [Block pose](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/block_detect.py) · [Tool orientation](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/tool_detect.py)

## Two different grasp experiments

| Block task | Tool orientation |
| --- | --- |
| <img src="docs/portfolio/block-task.png" alt="Block challenge workspace" width="390"> | <img src="docs/portfolio/tool-mask.png" alt="Tool instance mask and oriented box" width="300"> |
| Our team picked **24 of 41 blocks in five minutes**, second among eight teams. | The tool pose estimator succeeded in **18 of 20 trials**. This measures pose estimation before robot execution. |

[View the 2621 × 968 point plots](docs/portfolio/block-axes.png) · [Original gripper photo](docs/portfolio/tool-grasp.png)

## Related branches

- [`project/zeus-vision`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/README.en.md) · Block planes and tool orientation
- [`project/zeus-blocks`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-blocks/README.en.md) · Block challenge integration
- [`project/zeus-tools`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-tools/README.en.md) · Tool delivery from request to completion
- [`project/aiot-tools`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/aiot-tools/README.en.md) · AIoT perception and control
- [`archive/zeus-controller`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/archive/zeus-controller/README.en.md) · Early ZEUS client and server
- [`archive/dongsoo-motion`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/archive/dongsoo-motion/README.en.md) · DongSoo pose and motor control
- [`archive/ros1-task-tailor`](https://github.com/KIM-WAN-TAE/soomac2.0/blob/archive/ros1-task-tailor/README.en.md) · ROS 1 task and camera interfaces

## System architecture

The default branch contains the original ROS 1 team system. The ROS 2 ZEUS work is documented in the project branches above. These versions have different message contracts.

[![Camera-guided manipulation](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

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

## Choosing a grasp reference

| Target | Problem | Method |
| --- | --- | --- |
| Block | The image box center can miss the top face. | Deproject masked depth into 3D, remove statistical and radius outliers, then fit a plane with RANSAC. |
| Orientation | A principal axis can flip between frames. | Align the major PCA axis to the projection of the camera X axis on the fitted plane. |
| Tool | The long axis alone cannot distinguish handle from tip. | Fit a rotated rectangle to the mask hull and compare width, thickness and pointiness at both ends. |

## Interfaces

The [block node](https://github.com/KIM-WAN-TAE/soomac2.0/blob/project/zeus-vision/src/vision_node/vision_node/block_detect_node.py) publishes the matrix and pose on separate topics. The tool node sends three coordinates in meters and roll in degrees on `/info/array/target_obj_array`.

Integration requires ROS 2, RealSense intrinsics, Open3D, OpenCV, Ultralytics and task-specific weights. Verify extrinsics before transforming into the robot frame.

## Team code

[Vision](src/vision/) · [Control](src/control/) · [GUI](src/gui/) · [Messages](msg/) · [Services](srv/)
