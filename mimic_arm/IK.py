#ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=wx200 hardware_type:=fake

from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
from interbotix_common_modules.common_robot.robot import robot_startup, robot_shutdown

#commands
bot = InterbotixManipulatorXS("wx200", "arm", "gripper")
robot_startup()

bot.arm.go_to_home_pose()
bot.arm.go_to_sleep_pose()

# IK + move: x, y, z in meters, angles in radians (yaw is ignored on 5 joints, leave roll at 0)
bot.arm.set_ee_pose_components(x=0.25, y=0.0, z=0.2, roll=0.0, pitch=0.0)
bot.arm.set_ee_pose_matrix(T_sd)                       # same, from a 4x4 matrix
bot.arm.set_ee_cartesian_trajectory(x=0.05, z=-0.05)   # move by an offset

# no IK
bot.arm.set_single_joint_position("waist", 0.5)
bot.arm.set_joint_positions([0, 0, 0, 0, 0])

bot.arm.get_ee_pose()                                  # 4x4 matrix
bot.arm.get_joint_commands()                           # current joint targets

bot.gripper.grasp()
bot.gripper.release()

robot_shutdown()

#how to use output
# returns (joint angles in radians, success)
theta, ok = bot.arm.set_ee_pose_components(x=0.25, y=0.0, z=0.2, pitch=0.0)
if ok:
    print(theta)

# solve only, don't move
theta, ok = bot.arm.set_ee_pose_components(x=0.25, z=0.2, pitch=0.0, execute=False)

# follow a moving target
while True:
    x, y, z = get_target()   # meters, in the arm's frame
    theta, ok = bot.arm.set_ee_pose_components(
        x=x, y=y, z=z, pitch=0.0,
        custom_guess=bot.arm.get_joint_commands(),
        moving_time=0.2, blocking=False,
    )
    if not ok:
        continue

# current gripper position
T = bot.arm.get_ee_pose()
x, y, z = T[:3, 3]