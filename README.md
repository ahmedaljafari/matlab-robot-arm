# 7-DOF robot arm pick-and-place in plain MATLAB

A 3D animation of a 7-joint arm that picks up a cup and places it somewhere else. The arm uses the link lengths of a KUKA LBR iiwa 14. No Robotics System Toolbox is needed.

![Robot arm animation](robot_arm_sim.gif)

## What it does

- Forward kinematics from a Denavit-Hartenberg table
- Inverse kinematics with damped least squares, plus a null-space term that pulls the arm toward a comfortable posture
- Minimum-jerk motion between waypoints
- Joint limits, applied by clamping at each solver step

![Joint angles](joint_angles.png)

## Run it

```matlab
robot_arm_sim                 % live animation, saves a GIF
robot_arm_sim(Live=false)     % off-screen, saves the GIF only
log = robot_arm_sim();        % also returns time, joint angles and tool path
```

Last run on MATLAB R2026a.

## Limits

This is a kinematic simulation. It has no dynamics, joint speed limits or collision checking, and the cup is attached to the gripper instead of being held by contact forces.
