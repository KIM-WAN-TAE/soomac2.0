[한국어](README.md) · **English**　 /　[Profile](https://github.com/KIM-WAN-TAE/KIM-WAN-TAE/blob/main/README.en.md)

# SooMAC | Grasp pose estimation for blocks and tools

This is my fork of the [Dongguk University SooMAC team project](https://github.com/dongguk-soomac/soomac). The default branch contains shared vision, control and GUI code. My ROS 2 vision work is on the **[zeus_wt branch](https://github.com/KIM-WAN-TAE/soomac2.0/tree/zeus_wt/src/vision_node)**.

[Block detection contribution](https://github.com/KIM-WAN-TAE/soomac2.0/commit/4fc963944) · [Block pose](https://github.com/KIM-WAN-TAE/soomac2.0/blob/zeus_wt/src/vision_node/vision_node/block_detect.py) · [Tool orientation](https://github.com/KIM-WAN-TAE/soomac2.0/blob/zeus_wt/src/vision_node/vision_node/tool_detect.py)

## Choosing a grasp reference

| Target | Problem | Method |
| --- | --- | --- |
| Block | The image box center can miss the top face. | Deproject masked depth into 3D, remove statistical and radius outliers, then fit a plane with RANSAC. |
| Orientation | A principal axis can flip between frames. | Align the major PCA axis to the projection of the camera X axis on the fitted plane. |
| Tool | The long axis alone cannot distinguish handle from tip. | Fit a rotated rectangle to the mask hull and compare width, thickness and pointiness at both ends. |

## Interfaces

The [block node](https://github.com/KIM-WAN-TAE/soomac2.0/blob/zeus_wt/src/vision_node/vision_node/block_detect_node.py) publishes the matrix and pose on separate topics. The tool node sends three coordinates in meters and roll in degrees on `/info/array/target_obj_array`.

Integration requires ROS 2, RealSense intrinsics, Open3D, OpenCV, Ultralytics and task-specific weights. Verify extrinsics before transforming into the robot frame. This is a vision implementation guide. End-to-end team grasp rates are outside its scope.

## Team code

[Vision](src/vision/) · [Control](src/control/) · [GUI](src/gui/) · [Messages](msg/) · [Services](srv/)
