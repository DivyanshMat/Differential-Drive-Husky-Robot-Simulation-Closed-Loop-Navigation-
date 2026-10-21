
#Clearpath Husky Differential-Drive Robot: Closed-Loop Point-to-Point Navigation (Step 2)


import math
import time
import sys
import pybullet as p
import pybullet_data

# simulator setup
use_gui = "--headless" not in sys.argv and "--direct" not in sys.argv

physicsClient = p.connect(p.GUI if use_gui else p.DIRECT)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# load the ground and husky robot
plane_id = p.loadURDF("plane.urdf")
husky = p.loadURDF("husky/husky.urdf", [0, 0, 0.2])

# identify left and right wheel
left_wheels = []
right_wheels = []
print("\n[Setup] Scanning Husky joints:")
for j in range(p.getNumJoints(husky)):
    name = p.getJointInfo(husky, j)[1].decode()
    if "wheel" in name and "left" in name:
        left_wheels.append(j)
    elif "wheel" in name and "right" in name:
        right_wheels.append(j)

print(f"  Left wheel joints : {left_wheels}")
print(f"  Right wheel joints: {right_wheels}")
if not left_wheels or not right_wheels:
    raise SystemExit("Error: Could not find wheel joints on the Husky model.")

# set a fixed camerra of workspace
if use_gui:
    p.resetDebugVisualizerCamera(
        cameraDistance=10.0,
        cameraYaw=0.0,
        cameraPitch=-60.0,
        cameraTargetPosition=[1.5, 1.5, 0.0]
    )

# let the robot drop and reach floor
for _ in range(240):
    if not p.isConnected():
        raise SystemExit("Simulator closed during startup.")
    p.stepSimulation()
    if use_gui:
        time.sleep(1.0 / 240.0)


#  helper functions

def normalize_angle(angle_rad):
    """
    [-pi, +pi]
    This prevents the robot from turning 350 degrees when it only needs
    to turn -10 degrees.
    """
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def stop_wheels():
    """this makes all the wheels halt"""
    for j in left_wheels + right_wheels:
        p.setJointMotorControl2(
            husky, j, p.VELOCITY_CONTROL,
            targetVelocity=0.0, force=1000
        )


def draw_target_marker(target_x, target_y):
    """draw a vertical visual marker pin and label at the target location in GUI mode"""
    if not use_gui:
        return None
    # draw vertical line at the target position
    line_id = p.addUserDebugLine(
        [target_x, target_y, 0.0],
        [target_x, target_y, 1.0],
        [0.0, 0.8, 1.0],
        lineWidth=3
    )
    # add a label right above the pin
    text_id = p.addUserDebugText(
        f"Target ({target_x:.1f}, {target_y:.1f})",
        [target_x, target_y, 1.1],
        [0.0, 0.8, 1.0],
        textSize=1.2
    )
    return (line_id, text_id)


def clear_target_marker(marker_handles):
    """remove target marker line and text from the PyBullet visualizer"""
    if marker_handles and use_gui:
        line_id, text_id = marker_handles
        if line_id is not None:
            p.removeUserDebugItem(line_id)
        if text_id is not None:
            p.removeUserDebugItem(text_id)



# closed-Loop navigation function

def navigate_to_target(
    target_x,
    target_y,
    tolerance=0.1,        # stop when distance <= 0.1 m
    max_seconds=20.0,     # timeout limit so robot cannot run forever
    kp_linear=1.2,        # linear velocity 
    kp_angular=3.5,       # angular velocity 
    max_linear_vel=1.2,   # maximum linear speed
    max_angular_vel=2.0   # maximum turning speed 
):
    """
    drives the husky robot to (target_x, target_y) using proportional feedback
    
    returns:
        arrived (bool): True if final distance <= tolerance, False otherwise.
        final_distance (float): Distance to target at stop
        closest_distance (float): Minimum distance observed across the run
        elapsed_seconds (float): Time spent reaching the target
    """
    # husky physical dimensions from URDF:
    # wheel radius r = 0.17775 m, track width L = 0.5708 m (distance between left and right wheels)
    WHEEL_RADIUS = 0.17775
    TRACK_WIDTH = 0.5708
    SIM_TIMESTEP = 1.0 / 240.0
    max_iterations = int(max_seconds * 240)

    # starting state reading
    pos, orn = p.getBasePositionAndOrientation(husky)
    init_dist = math.hypot(target_x - pos[0], target_y - pos[1])
    closest_distance = init_dist

    print(f"\n>>> Starting navigation to Target ({target_x:.2f}, {target_y:.2f})")
    print(f"    Initial position : x={pos[0]:.2f} m, y={pos[1]:.2f} m")
    print(f"    Initial distance : {init_dist:.2f} m | Tolerance: {tolerance} m | Timeout: {max_seconds} s")

    # Place a visual marker in the GUI
    marker = draw_target_marker(target_x, target_y)

    arrived = False
    iteration = 0
    last_print_time = 0.0

    for iteration in range(max_iterations):
        # clean exit if window is closed
        if not p.isConnected():
            raise SystemExit("\nThe simulator window was closed - stopping.")

        # read robot base position (x, y) and orientation quaternion(x, y, z, w)
        pos, orn = p.getBasePositionAndOrientation(husky)
        curr_x, curr_y = pos[0], pos[1]

        # calculate distance to target (euclidean distance: sqrt(dx^2 + dy^2))
        dx = target_x - curr_x
        dy = target_y - curr_y
        dist = math.hypot(dx, dy)

        # track closest distance reached
        if dist < closest_distance:
            closest_distance = dist

        # 4. check arrival condition
        if dist <= tolerance:
            arrived = True
            break

        # 5. tell current yaw around z-axis
        euler = p.getEulerFromQuaternion(orn)
        current_yaw = euler[2]

        # calculate desired heading to target and heading error
        # target_yaw is the angle of the line connecting robot to target
        target_yaw = math.atan2(dy, dx)
        # heading_error = target_yaw - current_yaw, wrapped to [-pi, +pi]
        heading_error = normalize_angle(target_yaw - current_yaw)

        """proportional control law:
        linear velocity (v) scales with distance (slows down as it approaches)
        heading_factor = max(0, cos(heading_error)): scales forward speed down
        if robot is not aligned with target. If facing > 90 deg away, robot
         prioritizes turning in place rather than driving away."""
        heading_factor = max(0.0, math.cos(heading_error))
        v_desired = min(max_linear_vel, kp_linear * dist) * heading_factor

        # angular velocity (omega) scales proportionally with heading error
        omega_desired = max(-max_angular_vel, min(max_angular_vel, kp_angular * heading_error))

        # differential drive kinematics:
        # convert unicycle commands (v_desired, omega_desired) into wheel speeds.
        # linear velocity of left/right wheel contact points:
        #   v_left  = v - (omega * L / 2)
        #   v_right = v + (omega * L / 2)
        # target rotational velocity in rad/s:
        #   omega_wheel = v_wheel / r
        left_wheel_rad_s = (v_desired - (omega_desired * TRACK_WIDTH / 2.0)) / WHEEL_RADIUS
        right_wheel_rad_s = (v_desired + (omega_desired * TRACK_WIDTH / 2.0)) / WHEEL_RADIUS

        # apply velocity commands to wheel joints
        for j in left_wheels:
            p.setJointMotorControl2(
                husky, j, p.VELOCITY_CONTROL,
                targetVelocity=left_wheel_rad_s, force=1000
            )
        for j in right_wheels:
            p.setJointMotorControl2(
                husky, j, p.VELOCITY_CONTROL,
                targetVelocity=right_wheel_rad_s, force=1000
            )

        # advance physics simulation
        p.stepSimulation()
        if use_gui:
            time.sleep(SIM_TIMESTEP)

        # every 1 simulated second
        current_sim_time = iteration * SIM_TIMESTEP
        if current_sim_time - last_print_time >= 1.0:
            last_print_time = current_sim_time
            print(
                f"    [t={current_sim_time:4.1f}s] pos=({curr_x:.2f}, {curr_y:.2f}) | "
                f"dist={dist:.3f}m | head_err={math.degrees(heading_error):+5.1f}° | "
                f"v={v_desired:.2f}m/s, w={omega_desired:.2f}rad/s",
                flush=True
            )

    # stop the robot completely upon arrival or timeout
    stop_wheels()

    # allow 0.2s of settling physics with wheels stopped
    for _ in range(48):
        if p.isConnected():
            p.stepSimulation()
            if use_gui:
                time.sleep(SIM_TIMESTEP)

    # final distance reading
    pos_final, orn_final = p.getBasePositionAndOrientation(husky)
    final_distance = math.hypot(target_x - pos_final[0], target_y - pos_final[1])
    if final_distance < closest_distance:
        closest_distance = final_distance
    elapsed_time = iteration * SIM_TIMESTEP

    # verify if actually inside tolerance at stop
    arrived = final_distance <= tolerance

    # clean up visual marker
    clear_target_marker(marker)

    # 13. onscreen 3D banner in the PyBullet window
    if use_gui:
        if arrived:
            banner_text = f"ARRIVED! (Dist: {final_distance:.3f}m)"
            banner_color = [0.0, 1.0, 0.2]  # Bright Green
        else:
            banner_text = f"MISS! (Closest: {closest_distance:.3f}m)"
            banner_color = [1.0, 0.2, 0.2]  # Red
        p.addUserDebugText(
            banner_text,
            [pos_final[0], pos_final[1], 1.2],
            textColorRGB=banner_color,
            textSize=1.6,
            lifeTime=3.0
        )

    # 14. honest terminal reporting
    print("-" * 65, flush=True)
    if arrived:
        print(f"  RESULT: ARRIVED (Success)", flush=True)
    else:
        print(f"  RESULT: MISS (not reached within limit)", flush=True)
    print(f"  Final Position    : x={pos_final[0]:.3f} m, y={pos_final[1]:.3f} m", flush=True)
    print(f"  Final Distance    : {final_distance:.4f} m (Tolerance: {tolerance} m)", flush=True)
    print(f"  Closest Distance  : {closest_distance:.4f} m", flush=True)
    print(f"  Time Elapsed      : {elapsed_time:.2f} s", flush=True)
    print("-" * 65, flush=True)

    return arrived, final_distance, closest_distance, elapsed_time



#  main point of this exercise : navigate to three distinct target points
def main():
    # t6hree targets to test straight navigation, curving, and sharp turns:

    targets = [
        (2.0, 1.5),
        (2.0, 4.0),
        (-1.5, 2.5)
    ]

    print("\n" + "=" * 65)
    print("  HUSKY CLOSED-LOOP POINT-TO-POINT NAVIGATION TEST")
    print(f"  Number of Targets: {len(targets)}")
    print(f"  Target List      : {targets}")
    print("=" * 65)

    results = []

    for idx, (tx, ty) in enumerate(targets, start=1):
        print(f"\n--- MISSION STAGE {idx}/{len(targets)}: TARGET ({tx}, {ty}) ---")
        arrived, final_dist, closest_dist, time_taken = navigate_to_target(
            target_x=tx,
            target_y=ty,
            tolerance=0.1,
            max_seconds=10.0
        )
        results.append({
            "stage": idx,
            "target": (tx, ty),
            "arrived": arrived,
            "final_distance": final_dist,
            "closest_distance": closest_dist,
            "time": time_taken
        })

        # pause briefly (1 second) between waypoints so the stop is clearly visible
        if idx < len(targets) and p.isConnected():
            time.sleep(1.0)

    # final summary table
    print("\n" + "=" * 65)
    print("                  FINAL MISSION SUMMARY REPORT")
    print("=" * 65)
    print(f"{'Target':<18} | {'Status':<10} | {'Final Dist':<12} | {'Closest Dist':<12} | {'Time':<6}")
    print("-" * 65)
    for res in results:
        t_str = f"({res['target'][0]:.1f}, {res['target'][1]:.1f})"
        status_str = "ARRIVED" if res["arrived"] else "MISS"
        print(
            f"{t_str:<18} | {status_str:<10} | "
            f"{res['final_distance']:.4f} m     | "
            f"{res['closest_distance']:.4f} m       | "
            f"{res['time']:4.1f}s"
        )
    print("=" * 65)

    # keep window open until user closes it in GUI mode
    if use_gui and p.isConnected():
        print("\nAll targets completed! Close the simulator window to exit.")
        try:
            while p.isConnected():
                p.stepSimulation()
                time.sleep(1.0 / 240.0)
        except KeyboardInterrupt:
            pass

    if p.isConnected():
        p.disconnect()
    print("Simulation session closed cleanly.")


if __name__ == "__main__":
    main()
