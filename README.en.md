[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# DongSoo · Pose requests and motor execution

## When to use it

Use this ROS 2 branch to trace how one target becomes arm and wrist commands. A dummy node can supply feedback without motors.

> **Example** · If the arm reaches the target but the wrist does not rotate, inspect the two outputs separately. They come from one request but travel on different channels.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Request](src/dongsoo_interfaces/srv/DongSooExecutor.srv) | Send position, viewing direction, duration and wrist angle in one service call. |
| [Plan](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py#L141-L231) | The server calculates intermediate arm and wrist targets independently. |
| [Simulate](src/dongsoo_py_pkg/dongsoo_py_pkg/motor_dummy.py#L100-L118) | The dummy node publishes position, velocity and current for testing feedback consumers. |

**Team and scope** · This is the team’s early control design. Check the request format first, then use the dummy node to test the feedback path.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

The controller combines joint feedback with camera calibration to express the tool pose in robot coordinates. The server sends separate arm and wrist targets, and the controller **waits for motion completion** before requesting the next pose.

[![Dongsoo · Converting tool detections into arm and wrist targets](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Compute the target** · Combine the detected position and roll with the camera transform and joint feedback. Publish the target in robot coordinates on `/command/array/pose`.
2. **Request motion** · The client passes position, viewing direction, duration and wrist angle to `dongsoo_executor`. The server solves for joint angles and interpolates intermediate targets.
3. **Drive the motors** · The arm receives `/motor/command_position` and the wrist receives `/motor/command_dxl5_position`. The coordinator waits for `/info/string/movement_done` before advancing.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TB
    A(["Tool detector · /info/array/target_obj_array"])
    B(["Camera transform · /info/matrix/camera"])
    C(["Joint feedback · /motor/position"])
    D["dongsoo_command_centor.py · Convert camera coordinates into a target pose"]
    E["DongsooClient · Queue the pose, wrist target and duration"]
    F["dongsoo_server.py · Solve joint angles and interpolate the motion"]
    G(["/motor/command_position · Arm motor targets · Int32MultiArray"])
    H(["/motor/command_dxl5_position · Wrist target · Int32MultiArray"])
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,B,C source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class D,E,F operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class G,H result
    A -->|"XYZ · roll"| D
    B -->|"matrix"| D
    C -->|"pulses"| D
    D -->|"/command/array/pose"| E
    E -->|"dongsoo_executor"| F
    F -->|"joint targets"| G
    F -->|"wrist target"| H
    F -.->|"/info/string/movement_done"| D
```

</details>

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_command_centor.py) | Target array and camera transform | Request a pose while listening for motion completion. |
| [Client](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_client.py) | Pose, orientation and duration | Forward structured requests to the executor. |
| [Server](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py) | Gripper transform and joint feedback | Route arm and wrist commands separately and publish completion. |

[`DongSooExecutor.srv`](src/dongsoo_interfaces/srv/DongSooExecutor.srv) · [`dongsoo_server.py`](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py) · [`motor_dummy.py`](src/dongsoo_py_pkg/dongsoo_py_pkg/motor_dummy.py)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch archive/dongsoo-motion --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12** · From the repository root

```bash
python3 - <<'PY'
from pathlib import Path
request, response = Path('src/dongsoo_interfaces/srv/DongSooExecutor.srv').read_text().split('---')
print(request.strip())
print('response', response.strip())
PY
```

Expect a three-value position, look, time and wrist fields, followed by `bool success`.

### Run the system

Install the ROS 2 package dependencies first. Keep the hardware driver off. In a second sourced terminal, inspect `ros2 topic echo /motor/position --once`.

```bash
colcon build --base-paths src --packages-up-to dongsoo_py_pkg
source install/setup.bash
ros2 run dongsoo_py_pkg motor_dummy
```

## What to inspect

Trace how a service request becomes distinct arm and wrist targets. Check joint feedback and the gripper transform before comparing motor IDs and zero offsets with the physical rig.
