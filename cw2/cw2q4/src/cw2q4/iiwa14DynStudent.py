#!/usr/bin/env python3
import numpy as np
import PyKDL
from ament_index_python.packages import get_package_share_directory
from cw2q4.iiwa14DynBase import Iiwa14DynamicBase
from cw2q4.urdf_kdl_utils import build_kdl_chain_from_urdf


class Iiwa14DynamicStudent(Iiwa14DynamicBase):
    def __init__(self):
        super(Iiwa14DynamicStudent, self).__init__(tf_suffix='student')
        urdf_path = get_package_share_directory('cw2q4') + '/model.urdf'
        with open(urdf_path, 'r', encoding='utf-8') as f:
            robot_description = f.read()
        self.kine_chain = build_kdl_chain_from_urdf(robot_description, "iiwa_link_0", "iiwa_link_ee")
        self.NJoints = self.kine_chain.getNrOfJoints()
        self.jac_calc = PyKDL.ChainJntToJacSolver(self.kine_chain)
        self.dyn_solver = PyKDL.ChainDynParam(self.kine_chain, PyKDL.Vector(0, 0, -self.g))

    def forward_kinematics(self, joints_readings, up_to_joint=7):
        """Input: seven joint readings (rad), frame index 0..7. Output: T (4,4), metres.

        Frames 0..6 precede joints 1..7; frame 7 is iiwa_link_ee.
        """
        assert isinstance(joints_readings, list), "joint readings of type " + str(type(joints_readings))
        assert isinstance(up_to_joint, int)
        ############################################################################
        # BEGIN STUDENT CODE: forward_kinematics



        raise NotImplementedError("CW2 Q4: implement forward_kinematics")



        # END STUDENT CODE: forward_kinematics
        ############################################################################
        assert isinstance(T, np.ndarray), "T must be a NumPy array"
        assert T.shape == (4, 4), "T has the wrong shape; expected (4, 4)"
        assert np.issubdtype(T.dtype, np.number) and np.isrealobj(T), "T must be real numeric data"
        assert np.all(np.isfinite(T)), "T must contain only finite values"
        assert np.allclose(T[3], [0, 0, 0, 1]), "Invalid homogeneous bottom row"
        assert np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-6), "Rotation must be orthonormal"
        assert np.isclose(np.linalg.det(T[:3, :3]), 1.0, atol=1e-6), "Rotation determinant must be +1"
        return T

    def get_jacobian_centre_of_mass(self, joint_readings, up_to_joint=7):
        """Input: seven joint readings (rad), link index 1..7.

        Output: jacobian (6,7) at the link COM, in the base frame; linear rows first.
        """
        assert isinstance(joint_readings, list)
        assert len(joint_readings) == 7
        ############################################################################
        # BEGIN STUDENT CODE: get_jacobian_centre_of_mass



        raise NotImplementedError("CW2 Q4: implement get_jacobian_centre_of_mass")



        # END STUDENT CODE: get_jacobian_centre_of_mass
        ############################################################################
        assert isinstance(jacobian, np.ndarray), "jacobian must be a NumPy array"
        assert jacobian.shape == (6, 7), "jacobian has the wrong shape; expected (6, 7)"
        assert np.issubdtype(jacobian.dtype, np.number) and np.isrealobj(jacobian), "jacobian must be real numeric data"
        assert np.all(np.isfinite(jacobian)), "jacobian must contain only finite values"
        assert np.allclose(jacobian[:, up_to_joint:], 0.0, atol=1e-10), "Downstream joints cannot move this link COM"
        return jacobian

    def forward_kinematics_centre_of_mass(self, joints_readings, up_to_joint=7):
        """Return the selected link COM transform (4,4) relative to the base frame."""
        T= np.identity(4)
        T[2, 3] = 0.1575

        T = self.forward_kinematics(joints_readings, up_to_joint-1)
        T = T.dot(self.T_rotationZ(joints_readings[up_to_joint-1]))
        T = T.dot(self.T_translation(self.link_cm[up_to_joint-1, :]))

        return T

    def get_B(self, joint_readings):
        """Input: seven joint readings (rad). Output: B (7,7), inertia matrix."""
        ############################################################################
        # BEGIN STUDENT CODE: get_B



        raise NotImplementedError("CW2 Q4: implement get_B")



        # END STUDENT CODE: get_B
        ############################################################################
        assert isinstance(B, np.ndarray), "B must be a NumPy array"
        assert B.shape == (7, 7), "B has the wrong shape; expected (7, 7)"
        assert np.issubdtype(B.dtype, np.number) and np.isrealobj(B), "B must be real numeric data"
        assert np.all(np.isfinite(B)), "B must contain only finite values"
        assert np.allclose(B, B.T, atol=1e-8), "Inertia matrix must be symmetric"
        assert np.all(np.linalg.eigvalsh(B) > 0), "Inertia matrix must be positive definite"
        return B

    def get_C_times_qdot(self, joint_readings, joint_velocities):
        """Inputs: seven joint readings (rad) and velocities (rad/s). Output: C (7,), N m."""
        assert isinstance(joint_readings, list)
        assert len(joint_readings) == 7
        assert isinstance(joint_velocities, list)
        assert len(joint_velocities) == 7
        ############################################################################
        # BEGIN STUDENT CODE: get_C_times_qdot



        raise NotImplementedError("CW2 Q4: implement get_C_times_qdot")



        # END STUDENT CODE: get_C_times_qdot
        ############################################################################
        assert isinstance(C, np.ndarray), "C must be a NumPy array"
        assert C.shape == (7,), "C has the wrong shape; expected (7,)"
        assert np.issubdtype(C.dtype, np.number) and np.isrealobj(C), "C must be real numeric data"
        assert np.all(np.isfinite(C)), "C must contain only finite values"
        return C

    def get_G(self, joint_readings):
        """Input: seven joint readings (rad). Output: G (7,), gravity torques, N m."""
        assert isinstance(joint_readings, list)
        assert len(joint_readings) == 7
        ############################################################################
        # BEGIN STUDENT CODE: get_G



        raise NotImplementedError("CW2 Q4: implement get_G")



        # END STUDENT CODE: get_G
        ############################################################################
        assert isinstance(G, np.ndarray), "G must be a NumPy array"
        assert G.shape == (7,), "G has the wrong shape; expected (7,)"
        assert np.issubdtype(G.dtype, np.number) and np.isrealobj(G), "G must be real numeric data"
        assert np.all(np.isfinite(G)), "G must contain only finite values"
        return G

############################################################################
# BEGIN STUDENT CODE: helpers






# END STUDENT CODE: helpers
############################################################################
