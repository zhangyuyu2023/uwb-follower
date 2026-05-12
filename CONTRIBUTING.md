# Contributing

Thanks for considering a contribution to `UWB Follower`.

## Before You Start

- Open an issue first for large changes, design changes, or behavior changes
- Keep pull requests focused and small when possible
- Test changes on ROS 2 Humble before submitting
- Document any hardware assumptions or parameter changes clearly

## Development Workflow

1. Clone the repository
2. Build the workspace
3. Make your changes
4. Rebuild and test
5. Update documentation if behavior or parameters changed

Example build flow:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Coding Guidelines

- Keep the code ROS 2 Humble compatible
- Prefer simple, readable logic over clever abstractions
- Preserve the existing topic interfaces unless there is a strong reason to change them
- If you add parameters, document them in the YAML file and README
- If you change hardware assumptions, document the mounting and serial expectations

## Pull Request Checklist

- The code builds successfully
- The new behavior is explained in the relevant README
- Parameter changes are documented in YAML comments
- Generated files such as `build/`, `install/`, and `log/` are not included

## Bug Reports

When reporting a bug, please include:

- platform and CPU architecture
- ROS 2 distribution
- robot base type
- UWB hardware model
- serial device names
- launch command used
- relevant console logs

