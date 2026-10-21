# Differential Drive Husky Robot Simulation in PyBullet

A robotics simulation project implementing kinematic control for a Clearpath Husky 4-wheel skid-steer / differential-drive mobile robot in the PyBullet physics engine.

---

# Overview

- **Step 1 (Open-Loop Motion):** `driveV2.py` drives the Husky through pre-timed sequences (straight line, curve, in-place spin, and stop).
- **Step 2 (Closed-Loop Navigation):** `closed_loop_nav.py` closes the feedback loop. The robot reads its actual position and orientation (pose) from PyBullet and uses a proportional (P) controller to steer towards target coordinates `(x, y)`, decelerate as it arrives, and stop within a configurable tolerance (0.1 m).

---

# How It Works

### Step 1: Open-Loop (`driveV2.py`)
- Loads `plane.urdf` and the Clearpath Husky URDF.
- Inspects joint names dynamically to separate left wheels (`front_left_wheel`, `rear_left_wheel`) and right wheels (`front_right_wheel`, `rear_right_wheel`).
- Commands constant wheel angular velocities for fixed time durations.
- Differential-drive steering is achieved purely by wheel speed difference.

# Step 2: Closed-Loop Point-to-Point (`closed_loop_nav.py`)
At every simulation timestep (240 Hz which has been used), the robot:
1. Reads Odometry/Pose: Retrieves base position $(x, y)$ and quaternion orientation from PyBullet, converting the quaternion to yaw angle 
2. Computes Distance & Heading Errors:
   - Euclidean distance
   - Desired heading angle
   - Heading error wrapped to (-\pi, \pi)
3. Proportional Control Law:
   - Linear velocity
   - Angular velocity 
   - Forward velocity drops to zero so the robot turns in place first rather than rushing in the wrong direction.
4. Differential-Drive Kinematics: Converts into left and right wheel angular speeds:
 where track width  = 0.5708
 and,  wheel radius r = 0.17775 (extracted directly from the URDF)
5. Termination & Verification:
   - Stops when (initially 0.1 m) or when timeout expires.
   - Sets wheel velocities to zero.
   - Measures final resting distance and reports (ARRIVED) only if strictly within tolerance; otherwise reports (MISS) with closest distance recorded.

---

# Requirements

- Python 3.10+
- `pybullet`

Tested on macOS (Apple Silicon).

---

# Running the Code

# Step 1 (Open-Loop)

python3 driveV2.py

Runs for 15 seconds and exits cleanly when the terminal prints "Done".

# Step 2 (Closed-Loop Point-to-Point Navigation)

# GUI mode (standard 3D visualizer with target markers)
python3 closed_loop_nav.py

# Headless / Fast test mode (no GUI window, runs physics as fast as CPU allows)
python3 closed_loop_nav.py --headless



# Simulation Results (Step 2)

Tested on 3 sequential target points with tolerance = 0.1 m, timeout = 20.0 s:

| Target (x, y)| Mission Stage | Status | Final Distance | Closest Distance | Time Elapsed |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **(3.0, 1.5)** | 1. Straight & slight turn | **ARRIVED** | 0.0994 m | 0.0994 m | 4.2 s |
| **(1.0, 4.0)** | 2. Sharp left turn | **ARRIVED** | 0.0994 m | 0.0994 m | 4.8 s |
| **(-1.5, 1.5)** | 3. 180° turnaround | **ARRIVED** | 0.0995 m | 0.0995 m | 5.2 s |

*Timeout / Miss Test (Target (10.0, 10.0) with 1.0s limit):*  
`RESULT: MISS | Final dist: 13.5186 m | Closest: 13.5186 m` (Properly reports failure when tolerance is not reached).

---

## Files

 File and Purpose 
 `closed_loop_nav.py`  Step 2: Closed-loop proportional point-to-point navigation with arrival verification and telemetry. 
 `driveV2.py`  Step 1: Open-loop timed straight, curve, and spin maneuvers. 
 `emptyworld.py` simulator test (spawns plane + cube)


# AI Assistance Disclosure

- Step 1: PyBullet setup were developed with assistance from Claude.
- Step 2: discussed the control maths(Euclidean distance, Clamping and limits), command line arguments, error handling and debugging with claude and ChatGPT and  Antigravity.


## Author

Divyansh Mathur
