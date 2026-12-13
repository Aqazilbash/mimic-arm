import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool

from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
from interbotix_common_modules.common_robot.robot import robot_startup, robot_shutdown


class ArmController(Node):
    def __init__(self, bot):
        super().__init__('arm_controller')
        self.bot = bot

        p = self.declare_parameter
        self.pose_topic = p('pose_topic', '/hand/pose').value
        self.closed_topic = p('closed_topic', '/hand/closed').value
        self.rate_hz = p('rate_hz', 20.0).value
        self.pose_timeout = p('pose_timeout', 0.5).value

        self.hand_origin = np.array(p('hand_origin', [0.0, 0.0, 1.0]).value, dtype=float)
        self.R_rh = np.array(p('R_rh', [1.0, 0.0, 0.0,0.0, 1.0, 0.0, 0.0, 0.0, 1.0]).value, dtype=float).reshape(3, 3)
        self.scale = np.array(p('scale', [0.5, 0.5, 0.5]).value, dtype=float)
        self.robot_origin = np.array(p('robot_origin', [0.25, 0.0, 0.20]).value, dtype=float)
        self.ws_min = np.array(p('workspace_min', [0.10, -0.30, 0.05]).value, dtype=float)
        self.ws_max = np.array(p('workspace_max', [0.40,  0.30, 0.40]).value, dtype=float)
        self.ee_pitch      = p('ee_pitch', 0.0).value
        self.max_ee_step   = p('max_ee_step', 0.01).value
        self.moving_time   = p('moving_time', 0.2).value
        self.accel_time    = p('accel_time', 0.1).value

        self.target = None
        self.target_time = None
        self.ee_cmd = None 
        self.last_q = None   
        self.gripper_closed = None

        self.create_subscription(PointStamped, self.pose_topic, self.on_pose, 10)
        self.create_subscription(Bool, self.closed_topic, self.on_closed, 10)
        self.timer = self.create_timer(1.0 / self.rate_hz, self.run_loop)

        self.get_logger().info(f'arm_controller ready: {self.pose_topic} -> Interbotix API')

    def on_pose(self, msg):
        hand = np.array([msg.point.x, msg.point.y, msg.point.z])
        target = self.robot_origin + self.scale * (self.R_rh @ (hand - self.hand_origin))
        self.target = np.clip(target, self.ws_min, self.ws_max)
        self.target_time = self.get_clock().now()

    def on_closed(self, msg):
        if msg.data == self.gripper_closed:
            return
        self.gripper_closed = msg.data
        if msg.data:
            self.bot.gripper.grasp(delay=0.0)
        else:
            self.bot.gripper.release(delay=0.0)

    def run_loop(self):
        if self.target is None:
            return

        age = (self.get_clock().now() - self.target_time).nanoseconds * 1e-9
        if age > self.pose_timeout:
            return              

        if self.ee_cmd is None:
            self.ee_cmd = self.robot_origin.copy()
        delta = self.target - self.ee_cmd
        dist = np.linalg.norm(delta)
        if dist > self.max_ee_step:
            delta *= self.max_ee_step / dist
        goal = self.ee_cmd + delta

        q, ok = self.solve_and_move(goal)
        if not ok:
            self.get_logger().warn(f'no IK solution for {np.round(goal, 3).tolist()}',
                                   throttle_duration_sec=2.0)
            return
        self.ee_cmd = goal
        self.last_q = q

    def solve_and_move(self, goal):
        x, y, z = (float(v) for v in goal)
        kwargs = dict(x=x, y=y, z=z, pitch=float(self.ee_pitch),
                      moving_time=self.moving_time, accel_time=self.accel_time,
                      blocking=False)
        if self.last_q is not None:
            q, ok = self.bot.arm.set_ee_pose_components(custom_guess=list(self.last_q), **kwargs)
            if ok:
                return q, ok
        return self.bot.arm.set_ee_pose_components(**kwargs)


def main():
    robot_model = 'wx200'
    bot = InterbotixManipulatorXS(robot_model=robot_model, group_name='arm', gripper_name='gripper')
    robot_startup()

    bot.arm.go_to_home_pose()      
    bot.gripper.release()

    node = ArmController(bot)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            bot.arm.go_to_home_pose()
            bot.arm.go_to_sleep_pose() 
        except Exception:
            pass
        node.destroy_node()
        robot_shutdown()


if __name__ == '__main__':
    main()