[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# DongSoo · Pose requests and motor execution

This early ROS 2 experiment separates the conversion of camera observations into task requests from the calculation of motor setpoints.

## System architecture

The coordinator transforms the camera observation into an arm target. The server publishes separate arm and wrist commands, then reports movement completion to the coordinator.

[![DongSoo pose requests and motor commands](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Tool detector · /info/array/target_obj_array"])
    B(["Camera transform · /info/matrix/camera"])
    C(["Joint feedback · /motor/position"])
    D["dongsoo_command_centor.py · Transform point · choose next pose"]
    E["DongsooClient · Queue pose and wrist goals"]
    F["dongsoo_server.py · IK · trajectory interpolation"]
    G(["/motor/command_position · Int32MultiArray · arm"])
    H(["/motor/command_dxl5_position · Int32MultiArray · wrist"])
    A -->|"XYZ · roll"| D
    B -->|"matrix"| D
    C -->|"pulses"| D
    D -->|"/command/array/pose"| E
    E -->|"dongsoo_executor"| F
    F -->|"joint targets"| G
    F -->|"wrist target"| H
    F -.->|" /info/string/movement_done"| D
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
