import numpy as np

L0 = 0.1
L1 = 0.3
L2 = 0.4
L3 = 0.3


def dh_matrix(theta, d, a, alpha):
    """Matrice de transformation homogène standard de Denavit-Hartenberg."""
    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)

    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ], dtype=float)


def forward_kinematics(q):
    """Retourne la position [x, y, z] de l'effecteur pour q = [q1, q2, q3]."""
    q1, q2, q3 = float(q[0]), float(q[1]), float(q[2])

    T0_1 = dh_matrix(0.0, L0, 0.0, 0.0)
    T1_2 = dh_matrix(q1, L1, 0.0, -np.pi / 2.0) 
    T2_3 = dh_matrix(q2, 0.0, L2, 0.0)
    T3_EE = dh_matrix(q3, 0.0, L3, 0.0)

    T0_EE = T0_1 @ T1_2 @ T2_3 @ T3_EE
    return T0_EE[:3, 3]


def compute_jacobian(q):
    """Corrigé enseignant : jacobienne analytique 3x3 de position."""
    q1, q2, q3 = float(q[0]), float(q[1]), float(q[2])

    c1, s1 = np.cos(q1), np.sin(q1)
    c2, s2 = np.cos(q2), np.sin(q2)
    c23, s23 = np.cos(q2 + q3), np.sin(q2 + q3)

    #return np.array([], dtype=float)

    return np.array([
        [-s1 * (L1 * c23 + L2 * c2), -c1 * (L1 * s23 + L2 * s2), -c1 * L1 * s23],
        [ c1 * (L3 * c23 + L2 * c2), -s1 * (L3 * s23 + L2 * s2), -s1 * L3 * s23],
        [ 0.0,                       -(L3 * c23 + L2 * c2),       -L3 * c23],
    ], dtype=float)


def compute_determinant(q):
    """Corrigé enseignant : déterminant analytique de J(q)."""
    q1, q2, q3 = float(q[0]), float(q[1]), float(q[2])

    c1, s1 = np.cos(q1), np.sin(q1)
    c2, s2 = np.cos(q2), np.sin(q2)
    c23, s23 = np.cos(q2 + q3), np.sin(q2 + q3)

    j00 = -s1 * (L1 * c23 + L2 * c2)
    j01 = -c1 * (L1 * s23 + L2 * s2)
    j02 = -c1 * L1 * s23

    j10 =  c1 * (L3 * c23 + L2 * c2)
    j11 = -s1 * (L3 * s23 + L2 * s2)
    j12 = -s1 * L3 * s23

    j21 = -(L3 * c23 + L2 * c2)
    j22 = -L3 * c23

    minor_13 = j00 * j12 - j02 * j10
    minor_12 = j00 * j11 - j01 * j10

    #return None
    return float(-j21 * minor_13 + j22 * minor_12)


def numerical_jacobian(q, eps=1e-6):
    """Jacobienne numérique par différences finies pour validation."""
    q = np.asarray(q, dtype=float)
    J_num = np.zeros((3, 3), dtype=float)
    x0 = forward_kinematics(q)

    for i in range(3):
        q_plus = q.copy()
        q_plus[i] += eps
        J_num[:, i] = (forward_kinematics(q_plus) - x0) / eps

    return J_num