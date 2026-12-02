#!/usr/bin/env python3

import math
import numpy as np
import rclpy

from cw2q4.iiwa14DynKDL import Iiwa14DynamicKDL
from cw2q4.iiwa14DynStudent import Iiwa14DynamicStudent


def _rms(a):
    return math.sqrt(np.mean(np.square(a)))


def _compare(label, actual, expected):
    actual, expected = np.asarray(actual), np.asarray(expected)
    if actual.shape != expected.shape or not np.all(np.isfinite(actual)):
        raise AssertionError(f'{label}: expected finite output with shape {expected.shape}, got {actual.shape}')
    np.testing.assert_allclose(actual, expected, rtol=1e-4, atol=1e-5, err_msg=label)
    return _rms(actual - expected)


def _run_case(student, reference, q, qdot):
    results = {}

    results['fk_rms'] = max(
        _compare(f'FK frame {frame}', student.forward_kinematics(q, frame),
                 reference.forward_kinematics(q, frame))
        for frame in range(8))

    results['jac_rms'] = max(
        _compare(f'COM Jacobian {link}', student.get_jacobian_centre_of_mass(q, link),
                 reference.get_jacobian_centre_of_mass(q, link))
        for link in range(1, 8))

    b_student = student.get_B(q)
    b_ref = reference.get_B(q)
    results['B_rms'] = _compare('B', b_student, b_ref)

    c_student = student.get_C_times_qdot(q, qdot)
    c_ref = reference.get_C_times_qdot(q, qdot)
    results['C_rms'] = _compare('C times qdot', c_student, c_ref)

    g_student = student.get_G(q)
    g_ref = reference.get_G(q)
    results['G_rms'] = _compare('G', g_student, g_ref)

    return results


def main():
    rclpy.init()

    student = Iiwa14DynamicStudent()
    reference = Iiwa14DynamicKDL(tf_suffix='ref')

    test_cases = [
        {
            'q': [0.0, 0.1, -0.2, 0.3, -0.4, 0.5, -0.1],
            'qdot': [0.0, 0.05, 0.03, -0.02, 0.01, -0.04, 0.02],
        },
        {
            'q': [0.5, -0.6, 0.7, -0.8, 0.2, -0.1, 0.4],
            'qdot': [-0.02, 0.04, -0.01, 0.03, -0.05, 0.02, 0.01],
        },
    ]

    try:
        for idx, case in enumerate(test_cases, start=1):
            results = _run_case(student, reference, case['q'], case['qdot'])
            print(f'Case {idx}:')
            for key, value in results.items():
                print(f'  {key}: {value:.6f}')
        print('PASS: all validation cases match the supplied KDL model.')
    finally:
        student.destroy_node()
        reference.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
