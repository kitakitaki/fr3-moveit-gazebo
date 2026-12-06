#!/usr/bin/env python3
"""Numerical inverse kinematics for the FR3 modified-DH model.

Requires NumPy. Joint angles are in radians; lengths are in meters.
The target is the fixed tool frame {8}, with the 0.107 m tool offset included.
"""

import numpy as np


# Modified-DH rows: (a_(i-1), alpha_(i-1), d_i), angles are q_i.
DH = np.array([
    [0.0000,  0.0,          0.333],
    [0.0000, -np.pi / 2.0, 0.000],
    [0.0000,  np.pi / 2.0, 0.316],
    [0.0825,  np.pi / 2.0, 0.000],
    [-0.0825, -np.pi / 2.0, 0.384],
    [0.0000,  np.pi / 2.0, 0.000],
    [0.0880,  np.pi / 2.0, 0.000],
], dtype=float)
TOOL_D = 0.107

# Franka FR3 joint position limits from fr3/joint_limits.yaml (rad).
Q_MIN = np.array([-2.9007, -1.8361, -2.9007, -3.0770,
                  -2.8763,  0.4398, -3.0508])
Q_MAX = np.array([ 2.9007,  1.8361,  2.9007, -0.1169,
                   2.8763,  4.6216,  3.0508])


def rot_x(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def rot_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def translate(x, y, z):
    T = np.eye(4)
    T[:3, 3] = [x, y, z]
    return T


def homogeneous(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def mdh_transform(a, alpha, d, theta):
    """A_i = Rx(alpha) Tx(a) Rz(theta) Tz(d), matching the PPT convention."""
    return (homogeneous(rot_x(alpha), np.zeros(3))
            @ translate(a, 0, 0)
            @ homogeneous(rot_z(theta), np.zeros(3))
            @ translate(0, 0, d))


def fk_08(q):
    """Return base-to-tool transform T_0^8 for seven joint angles q."""
    T = np.eye(4)
    for (a, alpha, d), theta in zip(DH, q):
        T = T @ mdh_transform(a, alpha, d, theta)
    return T @ translate(0, 0, TOOL_D)


def jacobian_08(q):
    """Geometric 6x7 Jacobian at the tool origin, expressed in the base frame."""
    T = np.eye(4)
    axes = []
    for (a, alpha, d), theta in zip(DH, q):
        # In this modified-DH convention, theta_i rotates about z after Rx Tx.
        pre = T @ homogeneous(rot_x(alpha), np.zeros(3)) @ translate(a, 0, 0)
        axes.append((pre[:3, 3].copy(), pre[:3, 2].copy()))
        T = pre @ homogeneous(rot_z(theta), np.zeros(3)) @ translate(0, 0, d)

    p_tool = fk_08(q)[:3, 3]
    J = np.zeros((6, 7))
    for i, (origin, axis) in enumerate(axes):
        J[:3, i] = np.cross(axis, p_tool - origin)
        J[3:, i] = axis
    return J


def so3_log(R):
    """Rotation-vector logarithm of a 3x3 rotation matrix."""
    cos_angle = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    angle = np.arccos(cos_angle)
    vee = np.array([R[2, 1] - R[1, 2],
                    R[0, 2] - R[2, 0],
                    R[1, 0] - R[0, 1]])
    if angle < 1e-8:
        return 0.5 * vee
    if np.pi - angle < 1e-5:
        # The skew part vanishes near pi; recover the axis from the symmetric part.
        values, vectors = np.linalg.eigh((R + np.eye(3)) / 2.0)
        axis = vectors[:, np.argmax(values)]
        return angle * axis
    return angle / (2.0 * np.sin(angle)) * vee


def pose_error(T_goal, T_current):
    """Six-dimensional base-frame error [position (m); orientation (rad)]."""
    position_error = T_goal[:3, 3] - T_current[:3, 3]
    orientation_error = so3_log(T_goal[:3, :3] @ T_current[:3, :3].T)
    return np.r_[position_error, orientation_error]


def rotation_to_quaternion_xyzw(R):
    """Convert a rotation matrix to a normalized (x, y, z, w) quaternion."""
    trace = np.trace(R)
    if trace > 0.0:
        s = 2.0 * np.sqrt(trace + 1.0)
        q = np.array([(R[2, 1] - R[1, 2]) / s,
                      (R[0, 2] - R[2, 0]) / s,
                      (R[1, 0] - R[0, 1]) / s,
                      0.25 * s])
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            q = np.array([0.25 * s, (R[0, 1] + R[1, 0]) / s,
                          (R[0, 2] + R[2, 0]) / s,
                          (R[2, 1] - R[1, 2]) / s])
        elif i == 1:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            q = np.array([(R[0, 1] + R[1, 0]) / s, 0.25 * s,
                          (R[1, 2] + R[2, 1]) / s,
                          (R[0, 2] - R[2, 0]) / s])
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            q = np.array([(R[0, 2] + R[2, 0]) / s,
                          (R[1, 2] + R[2, 1]) / s, 0.25 * s,
                          (R[1, 0] - R[0, 1]) / s])
    return q / np.linalg.norm(q)


def inverse_kinematics(T_goal, q_init, damping=0.03, max_iter=100,
                       position_tol=1e-6, orientation_tol=1e-5):
    """Damped-least-squares IK; returns q and per-iteration error history."""
    q = np.clip(np.asarray(q_init, dtype=float), Q_MIN, Q_MAX)
    history = []
    for k in range(max_iter + 1):
        error = pose_error(T_goal, fk_08(q))
        history.append((k, np.linalg.norm(error[:3]),
                        np.linalg.norm(error[3:])))
        if (np.linalg.norm(error[:3]) < position_tol
                and np.linalg.norm(error[3:]) < orientation_tol):
            return q, history

        J = jacobian_08(q)
        dq = J.T @ np.linalg.solve(
            J @ J.T + damping**2 * np.eye(6), error)
        q = np.clip(q + dq, Q_MIN, Q_MAX)

    raise RuntimeError("IK did not converge; try another initial posture or target.")


def main():
    # Make a reachable target from a known reference posture, then solve it
    # from a nearby initial posture. The returned solution may differ because
    # the FR3 has seven joints for a six-dimensional end-effector pose.
    q_reference = np.deg2rad([20, -30, 15, -60, 25, 40, -20])
    q_initial = np.deg2rad([25, -35, 19, -56, 20, 43, -15])
    T_goal = fk_08(q_reference)

    q_solution, history = inverse_kinematics(T_goal, q_initial)
    final_error = pose_error(T_goal, fk_08(q_solution))

    np.set_printoptions(precision=7, suppress=True)
    print("Target position p_d [m]:")
    print(T_goal[:3, 3])
    print("Target rotation R_d:")
    print(T_goal[:3, :3])
    print("Target quaternion (x, y, z, w):")
    print(rotation_to_quaternion_xyzw(T_goal[:3, :3]))
    print("Solution q [deg]:")
    print(np.rad2deg(q_solution))
    print("Iteration | position error [mm] | orientation error [deg]")
    for k, ep, er in history:
        if k in (0, 1, 2, 3, 4, 6) or k == history[-1][0]:
            print(f"{k:9d} | {ep * 1000:19.6f} | {np.rad2deg(er):21.9f}")
    print("Final errors [m, rad]:", np.linalg.norm(final_error[:3]),
          np.linalg.norm(final_error[3:]))


if __name__ == "__main__":
    main()
