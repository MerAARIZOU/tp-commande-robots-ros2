import numpy as np
from robot_3r_diff_kinematics.diff_kinematics_math import (
    compute_determinant,
    compute_jacobian,
    numerical_jacobian,
)


def main():
    configs = [
        ("Posture initiale", np.array([0.2, 0.5, -0.3])),
        ("Autre posture", np.array([-0.5, 0.7, 0.3])),
        ("Proche alignement", np.array([0.2, 0.7, 0.001])),
    ]

    for label, q in configs:
        J_ana = compute_jacobian(q)
        J_num = numerical_jacobian(q)
        det_ana = compute_determinant(q)
        det_num = float(np.linalg.det(J_ana))

        print(f"=== {label} | q = {np.round(q, 3)} ===")
        print(f"||J_ana - J_num|| = {np.linalg.norm(J_ana - J_num):.2e}")
        print(f"det(J) ana        = {det_ana:.6e}")
        print(f"det(J) np         = {det_num:.6e}")
        print(f"|det_ana - det_num|= {abs(det_ana - det_num):.2e}\n")


if __name__ == '__main__':
    main()