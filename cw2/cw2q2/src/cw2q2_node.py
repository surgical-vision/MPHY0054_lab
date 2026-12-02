#!/usr/bin/env python3
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from ament_index_python.packages import get_package_share_directory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker
from builtin_interfaces.msg import Duration

import sqlite3
import glob
from rclpy.serialization import deserialize_message

from youbot_kdl_utils import YoubotKinematicKDL
import itertools

class YoubotTrajectoryPlanning(Node):
    def __init__(self):
        super().__init__('youbot_traj_cw2')
        self.kdl_youbot = YoubotKinematicKDL(self)

        self.traj_pub = self.create_publisher(
            JointTrajectory,
            '/EffortJointInterface_trajectory_controller/joint_trajectory',
            5
        )

        marker_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL, 
            history=QoSHistoryPolicy.KEEP_LAST
        )
        self.checkpoint_pub = self.create_publisher(Marker, 'visualization_marker', marker_qos)
        
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)

        self._q_path = None
        self._path_index = 0
        self._publish_timer = None
        
        self._checkpoint_markers = [] 
        self._checkpoint_positions = []
        self._checkpoint_reached = []
        self._marker_timer = None

    def run(self):
        """Show the initial pose while planning and retain it if planning fails."""
        self._initial_positions = np.array(
            self.kdl_youbot.kdl_jnt_array_to_list(self.kdl_youbot.current_joint_position))
        self._status_marker = None
        self._publish_timer = self.create_timer(0.05, self._publish_next_state)
        self._marker_timer = self.create_timer(1.0, self._republish_markers)
        self._publish_next_state()
        self._plan_timer = self.create_timer(2.0, self._plan_once)

    def _plan_once(self):
        self._plan_timer.cancel()
        try:
            traj, q_path = self.q2()
            times = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                              for p in traj.points])
            positions = np.array([p.positions for p in traj.points])
            if (not len(traj.points) or positions.shape != (len(traj.points), 5)
                    or not np.all(np.isfinite(positions)) or not np.all(np.isfinite(times))
                    or times[0] < 0 or not np.all(np.diff(times) > 0)):
                raise ValueError('Expected five finite positions per point and increasing nonnegative times')
        except (RuntimeError, ValueError, AssertionError) as error:
            self._q_path = None
            self.get_logger().error(f'Planning failed; holding the initial pose. {error}')
            marker = Marker()
            marker.header.frame_id = 'base_link'
            marker.ns = 'cw2_status'
            marker.id = 0
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position.z = 0.75
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.035
            marker.color.r = marker.color.a = 1.0
            marker.text = 'Planning failed: see terminal. Holding initial pose.'
            self._status_marker = marker
            self._republish_markers()
            return
        self._trajectory_times, self._trajectory_positions = times, positions
        self._playback_start = self.get_clock().now()
        self._q_path = q_path
        traj.header.stamp = self._playback_start.to_msg()
        traj.joint_names = [f'arm_joint_{i}' for i in range(1, 6)]
        self.traj_pub.publish(traj)
        if getattr(self, '_detour_segments', []):
            self.get_logger().info(f'Cartesian detours used for checkpoint segments: {self._detour_segments}')
        self.get_logger().info(f'Playing {len(traj.points)} trajectory points.')
        self._publish_next_state()

    def q2(self):
        """Q2e. Outputs: traj (JointTrajectory), q_path (5,N), radians."""
        ############################################################################
        # BEGIN STUDENT CODE: q2



        raise NotImplementedError("Complete q2 inside this region")



        # END STUDENT CODE: q2
        ############################################################################
        assert isinstance(traj, JointTrajectory), "traj must be a JointTrajectory"
        assert isinstance(q_path, np.ndarray) and q_path.ndim == 2 and q_path.shape[0] == 5 and q_path.shape[1] > 0, "q_path must have shape (5,N), N > 0"
        assert np.isrealobj(q_path) and np.all(np.isfinite(q_path)), "q_path must be finite and real"
        assert len(traj.points) == q_path.shape[1], "One trajectory point is required per q_path column"
        _previous_ns = -1
        for _i, _point in enumerate(traj.points):
            assert len(_point.positions) == 5, "Each trajectory point must contain five positions"
            assert np.allclose(_point.positions, q_path[:, _i]), "Trajectory positions must match q_path"
            for _optional in (_point.velocities, _point.accelerations, _point.effort):
                assert len(_optional) in (0, 5) and np.all(np.isfinite(_optional)), "Optional trajectory fields must be empty or length five"
            _ns = _point.time_from_start.sec * 1000000000 + _point.time_from_start.nanosec
            assert 0 <= _point.time_from_start.nanosec < 1000000000 and _ns > _previous_ns, "Trajectory times must be nonnegative and strictly increasing"
            _previous_ns = _ns
        return traj, q_path

    def load_targets(self):
        """Q2a. Outputs: checkpoint_tfs (4,4,5), joint_positions (5,5), metres/radians.

        Index 0 is the initial pose; indices 1..4 are the recorded targets.
        """
        ############################################################################
        # BEGIN STUDENT CODE: load_targets



        raise NotImplementedError("Complete load_targets inside this region")



        # END STUDENT CODE: load_targets
        ############################################################################
        assert isinstance(checkpoint_tfs, np.ndarray), "checkpoint_tfs must be a NumPy array"
        assert checkpoint_tfs.shape == (4, 4, 5), "checkpoint_tfs has the wrong shape; expected (4, 4, 5)"
        assert np.issubdtype(checkpoint_tfs.dtype, np.number) and np.isrealobj(checkpoint_tfs), "checkpoint_tfs must be real numeric data"
        assert np.all(np.isfinite(checkpoint_tfs)), "checkpoint_tfs must contain only finite values"
        for _index in range(checkpoint_tfs.shape[2]):
            _T = checkpoint_tfs[:, :, _index]
            assert isinstance(_T, np.ndarray), "_T must be a NumPy array"
            assert _T.shape == (4, 4), "_T has the wrong shape; expected (4, 4)"
            assert np.issubdtype(_T.dtype, np.number) and np.isrealobj(_T), "_T must be real numeric data"
            assert np.all(np.isfinite(_T)), "_T must contain only finite values"
            assert np.allclose(_T[3], [0, 0, 0, 1]), "Invalid homogeneous bottom row"
            assert np.allclose(_T[:3, :3].T @ _T[:3, :3], np.eye(3), atol=1e-6), "Rotation must be orthonormal"
            assert np.isclose(np.linalg.det(_T[:3, :3]), 1.0, atol=1e-6), "Rotation determinant must be +1"
        assert isinstance(joint_positions, np.ndarray), "joint_positions must be a NumPy array"
        assert joint_positions.shape == (5, 5), "joint_positions has the wrong shape; expected (5, 5)"
        assert np.issubdtype(joint_positions.dtype, np.number) and np.isrealobj(joint_positions), "joint_positions must be real numeric data"
        assert np.all(np.isfinite(joint_positions)), "joint_positions must contain only finite values"
        return checkpoint_tfs, joint_positions

    def get_shortest_path(self, checkpoints_tf):
        """Q2b. Input: checkpoints_tf (4,4,5).

        Outputs: ordered_indices (5,), total_distance (scalar, metres).
        """
        ############################################################################
        # BEGIN STUDENT CODE: get_shortest_path



        raise NotImplementedError("Complete get_shortest_path inside this region")



        # END STUDENT CODE: get_shortest_path
        ############################################################################
        assert isinstance(ordered_indices, (list, tuple, np.ndarray)), "Return an index sequence"
        assert np.shape(ordered_indices) == (5,), "Expected five checkpoint indices"
        assert all(isinstance(_i, (int, np.integer)) and not isinstance(_i, bool) for _i in ordered_indices), "Indices must be integers"
        assert ordered_indices[0] == 0 and sorted(ordered_indices) == list(range(5)), "Start at 0 and visit every checkpoint exactly once"
        assert np.isscalar(total_distance) and np.isreal(total_distance) and np.isfinite(total_distance) and total_distance >= 0, "Distance must be a finite nonnegative scalar"
        _measured = sum(np.linalg.norm(checkpoints_tf[:3, 3, ordered_indices[_i+1]] - checkpoints_tf[:3, 3, ordered_indices[_i]]) for _i in range(4))
        assert np.isclose(total_distance, _measured), "Distance must match the returned order, without a return leg"
        return ordered_indices, total_distance

    def intermediate_tfs(self, sorted_checkpoint_idx, target_checkpoint_tfs, num_points):
        """Q2c. Inputs: checkpoint indices (5,), transforms (4,4,5), num_points >= 2.

        Output: full_checkpoint_tfs (4,4,N), in traversal order.
        """
        ############################################################################
        # BEGIN STUDENT CODE: intermediate_tfs



        raise NotImplementedError("Complete intermediate_tfs inside this region")



        # END STUDENT CODE: intermediate_tfs
        ############################################################################
        assert isinstance(full_checkpoint_tfs, np.ndarray) and full_checkpoint_tfs.ndim == 3 and full_checkpoint_tfs.shape[:2] == (4, 4) and full_checkpoint_tfs.shape[2] >= 5, "Expected transforms (4,4,N), N >= 5"
        assert isinstance(full_checkpoint_tfs, np.ndarray), "full_checkpoint_tfs must be a NumPy array"
        assert full_checkpoint_tfs.shape == (4, 4, full_checkpoint_tfs.shape[2]), "full_checkpoint_tfs has the wrong shape; expected (4, 4, full_checkpoint_tfs.shape[2])"
        assert np.issubdtype(full_checkpoint_tfs.dtype, np.number) and np.isrealobj(full_checkpoint_tfs), "full_checkpoint_tfs must be real numeric data"
        assert np.all(np.isfinite(full_checkpoint_tfs)), "full_checkpoint_tfs must contain only finite values"
        for _index in range(full_checkpoint_tfs.shape[2]):
            _T = full_checkpoint_tfs[:, :, _index]
            assert isinstance(_T, np.ndarray), "_T must be a NumPy array"
            assert _T.shape == (4, 4), "_T has the wrong shape; expected (4, 4)"
            assert np.issubdtype(_T.dtype, np.number) and np.isrealobj(_T), "_T must be real numeric data"
            assert np.all(np.isfinite(_T)), "_T must contain only finite values"
            assert np.allclose(_T[3], [0, 0, 0, 1]), "Invalid homogeneous bottom row"
            assert np.allclose(_T[:3, :3].T @ _T[:3, :3], np.eye(3), atol=1e-6), "Rotation must be orthonormal"
            assert np.isclose(np.linalg.det(_T[:3, :3]), 1.0, atol=1e-6), "Rotation determinant must be +1"
        assert np.allclose(full_checkpoint_tfs[:, :, 0], target_checkpoint_tfs[:, :, sorted_checkpoint_idx[0]]), "Incorrect first checkpoint"
        assert np.allclose(full_checkpoint_tfs[:, :, -1], target_checkpoint_tfs[:, :, sorted_checkpoint_idx[-1]]), "Incorrect last checkpoint"
        return full_checkpoint_tfs

    def decoupled_rot_and_trans(self, checkpoint_a_tf, checkpoint_b_tf, num_points):
        """Q2c. Inputs: two transforms (4,4), num_points >= 2.

        Output: tfs (4,4,num_points), including both endpoints; metres.
        """
        ############################################################################
        # BEGIN STUDENT CODE: decoupled_rot_and_trans



        raise NotImplementedError("Complete decoupled_rot_and_trans inside this region")



        # END STUDENT CODE: decoupled_rot_and_trans
        ############################################################################
        assert isinstance(tfs, np.ndarray), "tfs must be a NumPy array"
        assert tfs.shape == (4, 4, num_points), "tfs has the wrong shape; expected (4, 4, num_points)"
        assert np.issubdtype(tfs.dtype, np.number) and np.isrealobj(tfs), "tfs must be real numeric data"
        assert np.all(np.isfinite(tfs)), "tfs must contain only finite values"
        for _index in range(tfs.shape[2]):
            _T = tfs[:, :, _index]
            assert isinstance(_T, np.ndarray), "_T must be a NumPy array"
            assert _T.shape == (4, 4), "_T has the wrong shape; expected (4, 4)"
            assert np.issubdtype(_T.dtype, np.number) and np.isrealobj(_T), "_T must be real numeric data"
            assert np.all(np.isfinite(_T)), "_T must contain only finite values"
            assert np.allclose(_T[3], [0, 0, 0, 1]), "Invalid homogeneous bottom row"
            assert np.allclose(_T[:3, :3].T @ _T[:3, :3], np.eye(3), atol=1e-6), "Rotation must be orthonormal"
            assert np.isclose(np.linalg.det(_T[:3, :3]), 1.0, atol=1e-6), "Rotation determinant must be +1"
        assert np.allclose(tfs[:, :, 0], checkpoint_a_tf), "Interpolation must include its start"
        assert np.allclose(tfs[:, :, -1], checkpoint_b_tf), "Interpolation must include its end"
        return tfs

    def full_checkpoints_to_joints(self, full_checkpoint_tfs, init_joint_position):
        """Q2d. Inputs: transforms (4,4,N), five initial joint readings (radians).

        Output: q_path (5,N), radians.
        """
        ############################################################################
        # BEGIN STUDENT CODE: full_checkpoints_to_joints



        raise NotImplementedError("Complete full_checkpoints_to_joints inside this region")



        # END STUDENT CODE: full_checkpoints_to_joints
        ############################################################################
        assert isinstance(q_path, np.ndarray), "q_path must be a NumPy array"
        assert q_path.shape == (5, full_checkpoint_tfs.shape[2]), "q_path has the wrong shape; expected (5, full_checkpoint_tfs.shape[2])"
        assert np.issubdtype(q_path.dtype, np.number) and np.isrealobj(q_path), "q_path must be real numeric data"
        assert np.all(np.isfinite(q_path)), "q_path must contain only finite values"
        return q_path

    def ik_position_only(self, pose, q0):
        """Q2d. Inputs: pose (4,4), q0 (five joint readings, radians).

        Outputs: q (5,), radians; error (scalar position residual), metres.
        """
        ############################################################################
        # BEGIN STUDENT CODE: ik_position_only



        raise NotImplementedError("Complete ik_position_only inside this region")



        # END STUDENT CODE: ik_position_only
        ############################################################################
        assert isinstance(q, np.ndarray), "q must be a NumPy array"
        assert q.shape == (5,), "q has the wrong shape; expected (5,)"
        assert np.issubdtype(q.dtype, np.number) and np.isrealobj(q), "q must be real numeric data"
        assert np.all(np.isfinite(q)), "q must contain only finite values"
        assert np.isscalar(error) and np.isreal(error) and np.isfinite(error) and error >= 0, "Position error must be a finite nonnegative scalar"
        assert np.isclose(error, np.linalg.norm(pose[:3, 3] - self.kdl_youbot.forward_kinematics(q)[:3, 3]), atol=1e-7), "Report the residual for the returned joints"
        return q, error

    def init_markers(self, tfs):
        """Display checkpoint transforms tfs (4,4,N) in the base frame."""
        self._checkpoint_markers = []
        marker_id = 0
        
        for i in range(0, tfs.shape[2]):
            marker = Marker()
            marker.id = marker_id
            marker_id += 1
            marker.header.frame_id = 'base_link' 
            marker.ns = "cw2_checkpoints"
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            marker.scale.x = 0.04 
            marker.scale.y = 0.04
            marker.scale.z = 0.04
            
            marker.color.a = 1.0
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            
            marker.lifetime = Duration(sec=0, nanosec=0)
            marker.frame_locked = True
            
            marker.pose.orientation.w = 1.0
            marker.pose.position.x = float(tfs[0, -1, i])
            marker.pose.position.y = float(tfs[1, -1, i])
            marker.pose.position.z = float(tfs[2, -1, i])
            
            self._checkpoint_markers.append(marker)
        
        self._republish_markers()

    def _republish_markers(self):
        """Timer callback to keep markers visible and update colors."""
        if getattr(self, '_status_marker', None) is not None:
            self.checkpoint_pub.publish(self._status_marker)
        if not self._checkpoint_markers:
            return
        stamp_zero = rclpy.time.Time(seconds=0).to_msg()
            
        for i, marker in enumerate(self._checkpoint_markers):
            marker.header.stamp = stamp_zero
            reached = self._checkpoint_reached[i] if i < len(self._checkpoint_reached) else False
            
            if reached:
                marker.color.r = 0.0
                marker.color.g = 1.0
            else:
                marker.color.r = 1.0
                marker.color.g = 0.0
            marker.color.b = 0.0
            
            self.checkpoint_pub.publish(marker)

    def _publish_next_state(self):
        """Interpolate at trajectory times and keep publishing the final pose."""
        now = self.get_clock().now()
        if self._q_path is None:
            positions = self._initial_positions
        else:
            elapsed = max(0.0, (now - self._playback_start).nanoseconds * 1e-9)
            positions = np.array([
                np.interp(elapsed, self._trajectory_times, self._trajectory_positions[:, i])
                for i in range(5)
            ])
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = [f'arm_joint_{i}' for i in range(1, 6)] + [
            'gripper_finger_joint_l', 'gripper_finger_joint_r'
        ]
        msg.position = positions.tolist() + [0.0, 0.0]
        self.joint_state_pub.publish(msg)
        ee_pos = self.kdl_youbot.forward_kinematics(positions)[:3, 3]
        for idx, checkpoint in enumerate(self._checkpoint_positions):
            if checkpoint is not None and len(checkpoint) and np.linalg.norm(ee_pos - checkpoint) < 0.03:
                self._checkpoint_reached[idx] = True

def main(args=None):
    rclpy.init(args=args)
    node = YoubotTrajectoryPlanning()
    try:
        node.run()
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


############################################################################
# BEGIN STUDENT CODE: helpers






# END STUDENT CODE: helpers
############################################################################

if __name__ == '__main__':
    main()
