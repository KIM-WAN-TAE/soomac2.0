[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Early arm control integration

This prototype lets the client coordinate block requests and arm feedback. Compare it with the block challenge branch to see which decisions moved into the mission coordinator.

## System architecture

This early design places block selection, drop-zone handling and service calls in the client. Later branches move the mission logic into its own coordinator.

[![Early ZEUS arm controller](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["Block pose and drop point"] --> B["ZeusClientNode"]
C["Joint and Cartesian state"] --> B
B -->|/zeus_exec| D["Zeus server"]
B --> E["Gripper command and target angle"]
D --> F["Binary command topic"]
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Client](src/zeus_controller/zeus_controller/zeus_client.py) | `/zeus/array/block_pose` and `/zeus/array/drop_point` | Track perception and arm state while dispatching the task. |
| [Server](src/zeus_controller/zeus_controller/zeus_server.py) | ZeusExecutor request | Use joint and Cartesian feedback when handling motion commands. |
| [Vision](src/zeus_vision/zeus_vision/) | Camera data | Compare the available block detection variants before choosing an entry point. |

## What to inspect

Inspect the observed block, drop point and current joints independently. Trace gripper angle requests separately from arm motion to locate a stalled step.
