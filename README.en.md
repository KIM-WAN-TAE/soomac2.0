[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# DongSoo · Pose requests and motor execution

This early ROS 2 experiment separates the conversion of camera observations into task requests from the calculation of motor setpoints.

## System architecture

The task layer requests an end-effector pose. A service boundary isolates motor commands and movement feedback from the camera and task code.

[![Pose requests and motor execution](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["Object coordinates and camera matrix"] --> B["Command coordinator"]
B -->|/command/array/pose| C["DongSoo client"]
C -->|dongsoo_executor| D["DongSoo server"]
D --> E["/motor/command_position"]
D --> F["/motor/command_dxl5_position"]
D -->|/info/string/movement_done| B
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Coordinator](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_command_centor.py) | Target array and camera transform | Request a pose while listening for motion completion. |
| [Client](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_client.py) | Pose, orientation and duration | Forward structured requests to the executor. |
| [Server](src/dongsoo_py_pkg/dongsoo_py_pkg/dongsoo_server.py) | Gripper transform and joint feedback | Route arm and wrist commands separately and publish completion. |

## What to inspect

Trace how a service request becomes distinct arm and wrist targets. Check joint feedback and the gripper transform before comparing motor IDs and zero offsets with the physical rig.
