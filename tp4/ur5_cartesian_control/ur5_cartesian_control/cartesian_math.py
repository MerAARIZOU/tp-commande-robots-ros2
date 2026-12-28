import numpy as np


def skew_symmetric(r):
    """Retourne la matrice antisymetrique 3x3 associee au vecteur r = [x, y, z]."""
    x, y, z = np.asarray(r, dtype=float).reshape(3)
    #return np.array([], dtype=float) #À COMPLÉTER PAR LES ÉTUDIANTS 
    return np.array(
        [
            [0.0, -z, y],
            [z, 0.0, -x],
            [-y, x, 0.0],
        ],
        dtype=float,
    )


def velocity_transport_matrix(T_ab):
    """
    Construit la matrice de transport de vitesse 6x6 permettant de passer
    d'une vitesse spatiale [vx, vy, vz, wx, wy, wz] exprimee dans {A}
    vers une vitesse spatiale exprimee dans {B}, connaissant T_ab (4x4).
    """

    T_ab = np.asarray(T_ab, dtype=float).reshape(4, 4)
    #À COMPLÉTER PAR LES ÉTUDIANTS
    #DÉFINIR LES MATRICE R_ab, t_ab et R_ba À PARTIR DE T_ab
    #POUR CONSTRUIRE LA MATRICE DE TRANSPORT DE VITESSE DE TYPE Numpy.block
    #R_ab = 
    #t_ab = 
    #R_ba = 

    R_ab = T_ab[:3, :3]
    t_ab = T_ab[:3, 3]
    R_ba = R_ab.T

    top_left = R_ba
    top_right = -R_ba @ skew_symmetric(t_ab)
    bottom_left = np.zeros((3, 3), dtype=float)
    bottom_right = R_ba

    #CONSULTER LA DOCUMENTATION DE Numpy.block
    #return np.block([])
    return np.block(
        [
            [top_left, top_right],
            [bottom_left, bottom_right],
        ]
    )


def joint_velocity_column(T_j_to_ee, axis="z"):
    """
    Retourne la colonne de jacobienne (6,) associee a une articulation rotoide
    d'axe local ('x', 'y' ou 'z'), a partir de la transformation T_j_to_ee.
    """

    transport = velocity_transport_matrix(T_j_to_ee)
    #À COMPLÉTER PAR LES ÉTUDIANTS
    #SÉLECTIONNER SEULEMENT LA COLONNE DE transport ASSOCIÉE À L'AXE DE ROTATION LOCAL axis
    axis_to_idx = {"x": 3, "y": 4, "z": 5}
    if axis not in axis_to_idx:
        raise ValueError(f"Axe de rotation invalide : {axis}. Utiliser 'x', 'y' ou 'z'.")

    #return np.block([])
    return transport[:, axis_to_idx[axis]]


def compute_numerical_jacobian(transforms_j_to_ee, axes=None, position_only=False):
    """
    Assemble la jacobienne numerique par transport de vitesses depuis chaque
    articulation j vers l'effecteur.
    Dimensions : (3, n) si position_only=True, (6, n) sinon.
    """
    n_joints = len(transforms_j_to_ee)
    if axes is None:
        axes = ["z"] * n_joints
    if len(axes) != n_joints:
        raise ValueError("La liste 'axes' doit avoir la meme longueur que 'transforms_j_to_ee'.")

    columns = [
        joint_velocity_column(T_j_ee, axis=ax)
        for T_j_ee, ax in zip(transforms_j_to_ee, axes)
    ]
    J_full = np.column_stack(columns)

    if position_only:
        return J_full[:3, :]
    return J_full


def compute_safe_joint_velocities(J, v_ee_target, rcond=1e-3, max_joint_vel=1.5):
    """
    Calcule q_dot via la pseudo-inverse tronquee (np.linalg.pinv) et securise
    les vitesses articulaires par mise a l'echelle uniforme si max(|q_dot|) > max_joint_vel.
    Retourne (q_dot_safe, singular_values).
    """
    J = np.asarray(J, dtype=float)
    v_ee_target = np.asarray(v_ee_target, dtype=float).reshape(-1)

    singular_values = np.linalg.svd(J, compute_uv=False)
    J_pinv = np.linalg.pinv(J, rcond=rcond)
    q_dot = J_pinv @ v_ee_target

    if max_joint_vel is not None and max_joint_vel > 0.0:
        peak = np.max(np.abs(q_dot)) if q_dot.size > 0 else 0.0
        if peak > max_joint_vel:
            q_dot = q_dot * (max_joint_vel / peak)

    return q_dot, singular_values