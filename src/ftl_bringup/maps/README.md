# Maps

Put the map of the simulation world here (`tb3_world.yaml` + `tb3_world.pgm`).
`nav.launch.py` uses `tb3_world.yaml` by default.

Build it once with:

```bash
ros2 launch ftl_bringup mapping.launch.py      # drive around with teleop until the map is complete
bash scripts/save_map.sh                        # saves here and rebuilds ftl_bringup
```

The map frame starts at the robot's spawn pose, so always map from the same
spawn pose (`x_pose`, `y_pose`, `yaw`) you use for experiments.
