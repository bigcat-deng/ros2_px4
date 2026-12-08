# px4_ros2 — Gazebo tree models

Pink flowering tree + oak tree models and demo worlds for PX4 / ROS 2 Gazebo.

## Layout

```text
px4_ros2/
  models/
    oak_tree/
    pink_tree/
  worlds/
    pink_oak_trees.sdf              # Gazebo Sim (gz)
    pink_oak_trees_classic.world    # Gazebo Classic
  scripts/
    setup_gazebo_paths.sh
    run_pink_oak_world.sh
  MODEL_SOURCES.md
```

## Install on this machine

Intended path:

```bash
mkdir -p ~/Documents/workspaces
# If you received this folder as a zip/tarball:
#   unzip px4_ros2-trees.zip -d ~/Documents/workspaces
# Or copy the folder:
#   cp -R px4_ros2 ~/Documents/workspaces/
```

Result: `~/Documents/workspaces/px4_ros2/`

## Run

```bash
cd ~/Documents/workspaces/px4_ros2
source scripts/setup_gazebo_paths.sh
gz sim -r worlds/pink_oak_trees.sdf
# or
./scripts/run_pink_oak_world.sh
```

Trees: `pink_tree` at `(-6, 0, 0)`, `oak_tree` at `(6, 0, 0)`.
