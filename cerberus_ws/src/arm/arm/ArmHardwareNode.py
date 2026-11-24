"""Drive the Braccio arm over serial, with a TRAC-IK solver for x, y, z targets."""

import math

from geometry_msgs.msg import Point
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial
import time
from std_msgs.msg import Float64MultiArray



try:
    from trac_ik import TracIK  # installed with: pip install pytracik
except ImportError:
    TracIK = None  # the node still runs; x, y, z targets are just ignored


def approach_candidates(preferred):
    """
    List gripper approach angles to try, nearest to the preferred one first.

    Approach angle (degrees): 0 = gripper level, 90 = pointing straight down,
    negative = pointing up, above 90 = tucked back toward the base.
    """
    angles = [preferred] + list(range(-90, 136, 5))
    return sorted(set(angles), key=lambda angle: abs(angle - preferred))


def solve_point(solver, target, seed, preferred_approach=90.0, wrist_roll=90.0,
                tolerance=0.005):
    """
    Find 5 joint angles (radians) that put the gripper at target = [x, y, z] metres.

    TRAC-IK needs a full pose (position + orientation), but a 5-joint arm can
    only point its gripper in directions inside the vertical plane facing the
    target. So for each approach angle we build an orientation the arm CAN
    reach, by running forward kinematics on a template pose with the same base
    angle, wrist roll and total tilt, then ask TRAC-IK for that pose.
    Returns (joint_angles, approach_angle), or (None, None) if out of reach.
    """
    target = np.asarray(target, dtype=float)
    x, y = target[0], target[1]
    azimuth = math.degrees(math.atan2(y, x))   # compass direction of the target
    in_front = x >= 0.0
    if in_front:
        base = 90.0 - azimuth                  # base faces the target, arm leans forward
    elif azimuth > 0.0:
        base = 270.0 - azimuth                 # target behind: arm leans back over the top
    else:
        base = -90.0 - azimuth

    for approach in approach_candidates(preferred_approach):
        # Template pose: shoulder and elbow at 90, the wrist sets the total tilt
        wrist = -approach if in_front else 180.0 + approach
        template = np.radians([base, 90.0, 90.0, wrist, wrist_roll])
        _, rotation = solver.fk(template)
        joints = solver.ik(target, rotation, seed)
        if joints is None:
            continue
        reached, _ = solver.fk(joints)          # double-check before trusting it
        if np.linalg.norm(reached - target) < tolerance:
            return joints, approach
    return None, None


class ArmHardware(Node):

    def __init__(self):
        super().__init__('listener')
        self.subscription_ = self.create_subscription(
            Float64MultiArray,
            '/cmd_joint_pos',
            self.listener_callback,
            10)
        self.subscription_  # prevent unused variable warning
        joint_states_deg = [90, 45, 180, 0, 90, 0.0]
        self.joint_states = [math.radians(deg) for deg in joint_states_deg]

        port = self.declare_parameter('serial_port', '/dev/ttyACM0').value
        self.arduino = serial.Serial(port=port, baudrate=115200, timeout=.1)
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.feedback_timer = self.create_timer(0.01, self.feedback_callback)
        self.moving = False

        # ---- TRAC-IK: send a point to /target_point and the arm goes there ----
        urdf_path = self.declare_parameter(
            'urdf_path', '/workspace/braccio_description-master/urdf/braccio.urdf').value
        base_link = self.declare_parameter('base_link', 'base_link').value
        tip_link = self.declare_parameter('tip_link', 'gripper_fix').value
        self.declare_parameter('approach_angle', 90.0)   # 90 = gripper pointing down
        self.declare_parameter('wrist_roll', 90.0)       # wrist roll servo, degrees
        self.ik_solver = self.make_ik_solver(urdf_path, base_link, tip_link)
        self.target_sub = self.create_subscription(
            Point, '/target_point', self.target_callback, 10)

    def make_ik_solver(self, urdf_path, base_link, tip_link):
        """Load TRAC-IK for the chain base_link -> tip_link, or return None."""
        if TracIK is None:
            self.get_logger().warn('TRAC-IK not installed (pip install pytracik); '
                                   '/target_point is disabled')
            return None
        try:
            solver = TracIK(base_link, tip_link, urdf_path,
                            timeout=0.005, solver_type='Distance')
        except ValueError as error:
            self.get_logger().error(f'Could not load URDF: {error}')
            return None
        if solver.dof != 5:
            self.get_logger().error(
                f'Expected 5 joints from {base_link} to {tip_link}, found {solver.dof}. '
                'Check the base_link / tip_link parameters against the URDF.')
            return None
        self.get_logger().info(f'TRAC-IK ready: {base_link} -> {tip_link}')
        return solver

    def listener_callback(self, msg):
        print('Listens')
        self.get_logger().info('I heard: "%s"' % msg.data)
        self.send_to_arm(list(msg.data))

    def target_callback(self, msg):
        """Solve IK for an x, y, z point (metres, base_link frame) and move there."""
        if self.ik_solver is None:
            self.get_logger().warn('Got a target point, but TRAC-IK is not available')
            return
        target = [msg.x, msg.y, msg.z]
        lower, upper = self.ik_solver.joint_limits
        seed = np.clip(self.joint_states[:5], lower, upper)   # start from where the arm is
        joints, approach = solve_point(
            self.ik_solver, target, seed,
            self.get_parameter('approach_angle').value,
            self.get_parameter('wrist_roll').value)
        if joints is None:
            self.get_logger().warn(f'No IK solution for {target} (out of reach?)')
            return
        degrees = [round(math.degrees(j)) for j in joints]
        self.get_logger().info(f'IK {target} -> servo degrees {degrees}, '
                               f'approach {approach} deg')
        self.send_to_arm(list(joints))

    def send_to_arm(self, positions):
        """Send joint angles (radians) to the Arduino as degrees, e.g. "90,45,180,0,90,"."""
        serial_message = ''
        for position in positions[:5]:
            serial_message += str(round(math.degrees(position))) + ','
        print(serial_message)
        serial_message += '\n'
        if list(positions[:5]) != list(self.joint_states[:5]):
            self.arduino.write(bytes(serial_message, 'utf-8'))
        data = self.arduino.readline()
        print('FROM ARDUINO')
        print(data)
        # keep any extra joints (like fake_wrist_joint) that weren't sent
        self.joint_states = list(positions) + list(self.joint_states[len(positions):])

    def feedback_callback(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name.append('base') ##add _joint
        js.name.append('shoulder')
        js.name.append('elbow')
        js.name.append('wrist_pitch')
        js.name.append('wrist_roll')
        js.name.append('gripper_movable') #fake_wrist_joint
        # js.name.append("gripper_joint")
        # js.name.append("braccio_virtual_joint")
        # js.name.append("gripper_joint")
        positions_rad = []
        for p in self.joint_states:
            rad = float(p)
            positions_rad.append(rad)
        js.position = positions_rad
        self.joint_state_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)

    minimal_subscriber = ArmHardware()

    rclpy.spin(minimal_subscriber)

    minimal_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()