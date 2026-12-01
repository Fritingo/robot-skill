# Navigation & Manipulation (Isaac Sim 6.x / Kit 110)

## 1. Mobile Robot Navigation

- **Occupancy Map**: use `isaacsim.asset.gen.omap` (or Kit UI Occupancy Map generator) with the
  scene's collision geometry to export 2D occupancy grids (`.png` + `.yaml` for Nav2).
- **Navigation Primitives & MobilityGen**:
  - Use `isaacsim.robot.wheeled_robots` (`DifferentialController`, `WheeledRobot`) for differential
    drive kinematics.
  - Use `MobilityGen` for automated mobile-robot trajectory generation and multi-sensor SDG
    recording in cluttered environments.
  - Verify Nav2 `/clock`, `/tf`, `/odom`, and `/scan` or `/pointcloud` via ROS 2 bridge only while
    `timeline.play()` is active.

## 2. Manipulation & Motion Generation

- **IK & Motion Generation**: use `isaacsim.robot_motion.motion_generation` (`LulaKinematicsSolver`,
  `ArticulationKinematicsSolver`, `RmpFlow`).
- **Articulation Control**:
  - Wrap the robot with `isaacsim.core.prims.Articulation` (or `SingleArticulation`).
  - Set joint targets via `ArticulationAction(joint_positions=...)` rather than teleporting
    transforms (`xformOp:translate`) when physical contact/grasping is claimed.
  - Verify `fix_base=True` in URDF import for fixed-base arms.
