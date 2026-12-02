#!/usr/bin/env python3

import numpy as np
import PyKDL
from ament_index_python.packages import get_package_share_directory
from cw2q4.iiwa14DynBase import Iiwa14DynamicBase
from cw2q4.urdf_kdl_utils import build_kdl_chain_from_urdf


class Iiwa14DynamicKDL(Iiwa14DynamicBase):
    def __init__(self, tf_suffix='kdl'):
        super(Iiwa14DynamicKDL, self).__init__(tf_suffix)

        iiwa_description_path = get_package_share_directory('cw2q4')
        with open(iiwa_description_path + '/model.urdf', 'r', encoding='utf-8') as urdf_file:
            robot_description = urdf_file.read()

        self.kine_chain = build_kdl_chain_from_urdf(robot_description, "iiwa_link_0", "iiwa_link_ee")
        self.NJoints = self.kine_chain.getNrOfJoints()
        self.fk_solver = PyKDL.ChainFkSolverPos_recursive(self.kine_chain)
        self.ik_v_kdl = PyKDL.ChainIkSolverVel_pinv(self.kine_chain)

        self.ik_solver = PyKDL.ChainIkSolverPos_NR_JL(self.kine_chain,
                                                      self.list_to_kdl_jnt_array(self.joint_limit_min),
                                                      self.list_to_kdl_jnt_array(self.joint_limit_max),
                                                      self.fk_solver, self.ik_v_kdl, 1000)
        self.jac_calc = PyKDL.ChainJntToJacSolver(self.kine_chain)
        self.dyn_solver = PyKDL.ChainDynParam(self.kine_chain, PyKDL.Vector(0, 0, -9.8))

    def forward_kinematics(self, joints_readings, up_to_joint=7):
        """Return frame 0..7 relative to the base, as a transform (4,4).

        Frames 0..6 precede joints 1..7; frame 7 is iiwa_link_ee.
        """
        if len(joints_readings) != 7 or not 0 <= up_to_joint <= 7:
            raise ValueError('Expected seven joint values and a frame index in 0..7')
        frame_name = (f'iiwa_joint_{up_to_joint + 1}_origin'
                      if up_to_joint < 7 else 'iiwa_link_ee')
        segment_count = next(i + 1 for i in range(self.kine_chain.getNrOfSegments())
                             if self.kine_chain.getSegment(i).getName() == frame_name)
        joints_kdl = self.list_to_kdl_jnt_array(joints_readings)
        pose_kdl = PyKDL.Frame()
        if self.fk_solver.JntToCart(joints_kdl, pose_kdl, segment_count) < 0:
            raise RuntimeError('KDL forward kinematics failed')
        pose = self.convert_kdl_frame_to_mat(pose_kdl)
        return pose
    
    def get_B(self, joint_readings):
        """Input: seven joint readings (rad). Output: B (7,7), inertia matrix."""
        q = PyKDL.JntArray(self.NJoints)
        KDL_B = PyKDL.JntSpaceInertiaMatrix(self.NJoints)

        for i in range(0, self.kine_chain.getNrOfJoints()):
            q[i] = joint_readings[i]

        self.dyn_solver.JntToMass(q, KDL_B)
        return self.kdl_to_mat(KDL_B)

    def get_C_times_qdot(self, joint_readings, joint_velocities):
        """Inputs: seven joint readings (rad) and velocities (rad/s). Output: C (7,), N m."""
        q = PyKDL.JntArray(self.NJoints)
        qdot = PyKDL.JntArray(self.NJoints)
        KDL_C = PyKDL.JntArray(self.NJoints)

        for i in range(0, self.NJoints):
            q[i] = joint_readings[i]
            qdot[i] = joint_velocities[i]

        self.dyn_solver.JntToCoriolis(q, qdot, KDL_C)

        return np.asarray(self.kdl_jnt_array_to_list(KDL_C), dtype=float)

    def get_jacobian_centre_of_mass(self, joint_readings, up_to_joint=7):
        """Input: seven joint readings (rad), link index 1..7.

        Return the link COM Jacobian (6,7) in the base frame; linear rows first.
        """
        if len(joint_readings) != 7 or not 1 <= up_to_joint <= 7:
            raise ValueError('Expected seven joint values and a link index in 1..7')
        q = self.list_to_kdl_jnt_array(joint_readings)
        link_name = f'iiwa_link_{up_to_joint}'
        segment_count = next(i + 1 for i in range(self.kine_chain.getNrOfSegments())
                             if self.kine_chain.getSegment(i).getName() == link_name)
        pose = PyKDL.Frame()
        fk = PyKDL.ChainFkSolverPos_recursive(self.kine_chain)
        if fk.JntToCart(q, pose, segment_count) < 0:
            raise RuntimeError('KDL FK failed while locating the link COM')
        jac = PyKDL.Jacobian(7)
        if self.jac_calc.JntToJac(q, jac, segment_count) < 0:
            raise RuntimeError('KDL Jacobian calculation failed')
        centre = self.kine_chain.getSegment(segment_count - 1).getInertia().getCOG()
        jac.changeRefPoint(pose.M * centre)
        return np.array([[jac[r, c] for c in range(7)] for r in range(6)])

    def get_G(self, joint_readings):
        """Input: seven joint readings (rad). Output: G (7,), gravity torques, N m."""
        q = PyKDL.JntArray(self.NJoints)
        KDL_G = PyKDL.JntArray(self.NJoints)

        for i in range(0, self.NJoints):
            q[i] = joint_readings[i]

        self.dyn_solver.JntToGravity(q, KDL_G)
        return np.asarray(self.kdl_jnt_array_to_list(KDL_G), dtype=float)

    @staticmethod
    def convert_kdl_frame_to_mat(frame):
        mat = np.identity(4)
        mat[:3, -1] = np.array([frame.p.x(), frame.p.y(), frame.p.z()])
        mat[:3, :3] = np.array([[frame.M[0, 0], frame.M[0, 1], frame.M[0, 2]],
                                [frame.M[1, 0], frame.M[1, 1], frame.M[1, 2]],
                                [frame.M[2, 0], frame.M[2, 1], frame.M[2, 2]]])
        return mat

    @staticmethod
    def kdl_to_mat(m):
        mat = np.asarray(np.zeros((m.rows(), m.columns())))
        for i in range(m.rows()):
            for j in range(m.columns()):
                mat[i, j] = m[i, j]
        return mat

    @staticmethod
    def list_to_kdl_jnt_array(joints):
        kdl_array = PyKDL.JntArray(7)
        for i in range(0, 7):
            kdl_array[i] = joints[i]
        return kdl_array

    @staticmethod
    def kdl_jnt_array_to_list(kdl_array):
        joints = []
        for i in range(0, 7):
            joints.append(kdl_array[i])
        return joints
