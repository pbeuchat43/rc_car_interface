# Repository guidance

Follow the [Lucid Conduct naming conventions](../robot_runtime/docs/naming-conventions.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/naming-conventions.md)) when introducing or reviewing names.

Use the [code structure and control flow guide](../robot_runtime/docs/code-structure-and-control-flow.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/code-structure-and-control-flow.md)) when organizing implementation code.
Use the [interface ownership and behavioral contracts guide](../robot_runtime/docs/interface-ownership-and-behavioral-contracts.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/interface-ownership-and-behavioral-contracts.md)) when defining or changing a public interface.

Follow the shared [repository setup and release guide](../robot_runtime/docs/repository-setup-and-releases.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/repository-setup-and-releases.md)) for branching, integration and releases.

The interface owns exclusive Linux serial I/O, ROS 2 Jazzy messages, freshness checks and launch. The Pico decides authority. Keep the vendored codec and fixtures synchronized with rc_car_firmware. Keep ESC model programming in robot_deployment.

Run the [Linux PTY tests](README.md) and the [Jazzy fake-Pico tests](.github/workflows/verify.yml) for relevant changes. Tests must not open a real serial device or publish into an operating robot's ROS graph.
