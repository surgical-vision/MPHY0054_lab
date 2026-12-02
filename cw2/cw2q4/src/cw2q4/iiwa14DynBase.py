from math import pi
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped, Quaternion
from trajectory_msgs.msg import JointTrajectory
from tf2_ros import TransformBroadcaster


class Iiwa14DynamicBase(Node):
    def __init__(self, tf_suffix=''):
        super().__init__(f'iiwa_dyn_{tf_suffix}' if tf_suffix else 'iiwa_dyn_base')

        self.tf_suffix = tf_suffix
        self.X_alpha = [pi / 2, pi / 2, pi / 2, pi / 2, pi / 2, pi / 2, 0.0]
        self.Y_alpha = [pi, pi, 0, pi, 0, pi, 0]
        # Joint translations [x,y,z], metres.
        self.translation_vec = np.array([[0, 0, 0.2025],
                                         [0, 0.2045, 0],
                                         [0, 0, 0.2155],
                                         [0, 0.1845, 0],
                                         [0, 0, 0.2155],
                                         [0, 0.081, 0],
                                         [0, 0, 0.045]])

        # Link COM positions relative to the preceding joint frame [x,y,z], metres.
        self.link_cm = np.array([[0, -0.03, 0.12],
                                 [0.0003, 0.059, 0.042],
                                 [0, 0.03, 0.13],
                                 [0, 0.067, 0.034],
                                 [0.0001, 0.021, 0.076],
                                 [0, 0.0006, 0.0004],
                                 [0, 0, 0.02]])

        self.mass = [4, 4, 3, 2.7, 1.7, 1.8, 0.3]

        # Link inertia at each COM: (Ixx, Iyy, Izz), kg m^2; off-diagonal terms are zero.
        self.Ixyz = np.array([[0.1, 0.09, 0.02],
                              [0.05, 0.018, 0.044],
                              [0.08, 0.075, 0.01],
                              [0.03, 0.01, 0.029],
                              [0.02, 0.018, 0.005],
                              [0.005, 0.0036, 0.0047],
                              [0.001, 0.001, 0.001]])
        self.g = 9.8

        self.current_joint_position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.current_joint_velocity = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        self.joint_limit_min = [-170 * pi / 180, -120 * pi / 180, -170 * pi / 180, -120 * pi / 180, -170 * pi / 180,
                                -120 * pi / 180, -175 * pi / 180]
        self.joint_limit_max = [170 * pi / 180, 120 * pi / 180, 170 * pi / 180, 120 * pi / 180, 170 * pi / 180,
                                120 * pi / 180, 175 * pi / 180]

        self.joint_state_sub = self.create_subscription(JointState, '/iiwa/joint_states',
                                                        self.joint_state_callback, 5)
        self.traj_publisher = self.create_publisher(JointTrajectory,
                                                    '/EffortJointInterface_trajectory_controller/joint_trajectory', 5)
        self.pose_broadcaster = TransformBroadcaster(self)

    def joint_state_callback(self, msg):
        """Receive joint states and broadcast the end-effector pose."""
        for i in range(0, 7):
            self.current_joint_position[i] = msg.position[i]
            self.current_joint_velocity[i] = msg.velocity[i]

        current_pose = self.forward_kinematics(self.current_joint_position, 7)
        self.broadcast_pose(current_pose)

    def broadcast_pose(self, pose):
        """Broadcast pose (4,4) relative to iiwa_link_0."""
        transform = TransformStamped()

        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'iiwa_link_0'
        transform.child_frame_id = 'iiwa_ee_' + self.tf_suffix

        transform.transform.translation.x = pose[0, 3]
        transform.transform.translation.y = pose[1, 3]
        transform.transform.translation.z = pose[2, 3]
        transform.transform.rotation = self.rotmat2q(pose)

        self.pose_broadcaster.sendTransform(transform)

    def forward_kinematics(self, joint_readings, up_to_joint=7):
        """Input: seven joint readings (rad), frame index 0..7. Return a transform (4,4).

        Frames 0..6 precede joints 1..7; frame 7 is iiwa_link_ee.
        """
        raise NotImplementedError

    @staticmethod
    def T_translation(t):
        """Return a transform (4,4) for translation t = [x,y,z], metres."""
        T = np.identity(4)
        for i in range(0, 3):
            T[i, 3] = t[i]
        return T

    @staticmethod
    def T_rotationZ(theta):
        """Return a transform (4,4) for a rotation about z, radians."""
        T = np.identity(4)
        T[0, 0] = np.cos(theta)
        T[0, 1] = -np.sin(theta)
        T[1, 0] = np.sin(theta)
        T[1, 1] = np.cos(theta)
        return T

    @staticmethod
    def T_rotationX(theta):
        """Return a transform (4,4) for a rotation about x, radians."""
        T = np.identity(4)
        T[1, 1] = np.cos(theta)
        T[1, 2] = -np.sin(theta)
        T[2, 1] = np.sin(theta)
        T[2, 2] = np.cos(theta)
        return T

    @staticmethod
    def T_rotationY(theta):
        """Return a transform (4,4) for a rotation about y, radians."""
        T = np.identity(4)
        T[0, 0] = np.cos(theta)
        T[0, 2] = np.sin(theta)
        T[2, 0] = -np.sin(theta)
        T[2, 2] = np.cos(theta)
        return T

    def get_B(self, joint_readings):
        """Input: seven joint readings (rad). Output: B (7,7), inertia matrix."""
        raise NotImplementedError

    def get_C_times_qdot(self, joint_readings, joint_velocities):
        """Inputs: seven joint readings (rad) and velocities (rad/s). Output: C (7,), N m."""
        raise NotImplementedError

    def get_G(self, joint_readings):
        """Input: seven joint readings (rad). Output: G (7,), gravity torques, N m."""
        raise NotImplementedError

    def rotmat2rodrigues(self, T):
        """Input: transform T (4,4). Return position (m) then rotation vector (rad)."""
        assert isinstance(T, np.ndarray)
        q = self.rotmat2q(T)
        vector = np.array([q.x, q.y, q.z])
        sine = np.linalg.norm(vector)
        if sine < 1e-12:
            rotation = 2.0 * vector
        else:
            rotation = vector * (2.0 * np.arctan2(sine, q.w) / sine)
        return np.concatenate((T[:3, 3], rotation))

    @staticmethod
    def rotmat2q(T):
        """Provided helper: rotation block to ROS quaternion, robust at 0 and pi."""
        R = np.asarray(T, dtype=float)[:3, :3]
        K = np.array([
            [R[0,0]-R[1,1]-R[2,2], R[0,1]+R[1,0], R[0,2]+R[2,0], R[2,1]-R[1,2]],
            [R[0,1]+R[1,0], R[1,1]-R[0,0]-R[2,2], R[1,2]+R[2,1], R[0,2]-R[2,0]],
            [R[0,2]+R[2,0], R[1,2]+R[2,1], R[2,2]-R[0,0]-R[1,1], R[1,0]-R[0,1]],
            [R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1], np.trace(R)],
        ]) / 3.0
        _, vectors = np.linalg.eigh(K)
        values = vectors[:, -1]
        if values[3] < 0.0:
            values = -values
        q = Quaternion()
        q.x, q.y, q.z, q.w = map(float, values)
        return q
