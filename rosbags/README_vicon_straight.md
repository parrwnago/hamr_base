# HAMR Vicon Straight-Run Bags

`waypoint_traj_simple` currently commands a straight 2 m run from `(0, 0, 0)` to
`(2, 0, 0)`. Record Vicon before starting the trajectory, then analyze the bag
after the run.

## Record

From the workspace root:

```bash
source install/setup.bash
bash src/hamr_holonomic_robot/rosbags/record_hamr_vicon_straight.sh
```

In another terminal, run the hardware controller:

```bash
source install/setup.bash
ros2 launch hamr_bringup hamr_HW.launch.xml
```

In a third terminal, start the 2 m waypoint trajectory:

```bash
source install/setup.bash
ros2 run reference_trajectory waypoint_traj_simple
```

The recorder captures:

- `/HAMR_base/odom`, `/HAMR_base/pose`
- `/HAMR_turret/odom`, `/HAMR_turret/pose`
- `/reference_trajectory`, `/waypoints_path`, `/state_error`, `/live_gains`
- `/left_wheel/cmd_vel`, `/right_wheel/cmd_vel`, `/turret/cmd_vel`

## Analyze

```bash
source install/setup.bash
python3 src/hamr_holonomic_robot/rosbags/analyze_hamr_vicon_straight.py \
  src/hamr_holonomic_robot/rosbags/hamr_vicon_straight_YYYYMMDD_HHMMSS \
  --plot /tmp/hamr_vicon_straight.png \
  --json /tmp/hamr_vicon_straight.json \
  --csv /tmp/hamr_vicon_straight.csv
```

The analyzer reports start-relative forward travel, lateral error, path length,
mean speed, yaw drift, and reference-tracking error when `/reference_trajectory`
was recorded.
