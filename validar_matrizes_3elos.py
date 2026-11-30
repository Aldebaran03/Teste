import numpy as np
from initialize_simulation import initialize_simulation
from robotFrames_updating import robotFrames_updating
from linkPositionStruct_computing import linkPositionStruct_computing
from inertiaTensorInertial_computing import inertiaTensorInertial_computing
from jointSpaceJacobians_computing import jointSpaceJacobians_computing
from generalizedInertiaMat_build import generalizedInertiaMat_build

# Carrega parâmetros e postura inicial definidos nos dataEntry
(n_arm, n_link, inertiaTensor_struct, mass_struct, J2CM_linkLength, CM2J_linkLength,
 joint1_angle, b_0, basePos_init, baseAngle_init, jointAngle_init, jointDeriv_init,
 Tati, t_sm, n_itr, flgDisp_struct, flgControl_struct, torque_sat, fixedRB_jointRot_1,
 timeInit_strg, timeDurat_strg, timeRise_strg, amplitude_strg, flg_internalTask,
 controlledVar_TS, Kp, Kd, joint_mission) = initialize_simulation(0)

base_pos = basePos_init.flatten()
base_angle = baseAngle_init.flatten()

# 1. Cinemática e posições dos centros de massa
inertialRB_joint, inertialRB_link, _, _ = robotFrames_updating(
    jointAngle_init, base_pos, base_angle, J2CM_linkLength, CM2J_linkLength,
    fixedRB_jointRot_1, b_0, n_link, n_arm)

CMPos_inert, CMPos_wrtBase, linkPosInert_wrtBase, jointPosInert_wrtBase, linkPosInert, jointPosInert, linAng_EE_chain = (
    linkPositionStruct_computing(n_link, base_pos, inertialRB_link, inertialRB_joint, mass_struct, n_arm))

# 2. Tensores de inércia e Jacobianas no espaço das juntas
inertiaTensor_inertial = inertiaTensorInertial_computing(inertialRB_link, inertiaTensor_struct, n_link, n_arm)

jointAxis_struct, jacobianLinearManip_struct, jacobianAngularManip_struct, jacobianLinear_coupling, jacobianAngular_coupling = (
    jointSpaceJacobians_computing(linkPosInert_wrtBase, inertialRB_link, inertialRB_joint,
                                  inertiaTensor_inertial, mass_struct, n_link, n_arm))

# 3. Matrizes Dinâmicas H0, H0m, Hm e H*
(H_genInert, H0_inertiaBase, H0_inv, H0m_inertiaCoupling_blocks, H0m_inertiaCoupling,
 H0m_inv, Hm_inertManip, Hs_inertiaMatrix_aboutBase, H_genInert_blocks, Hm_inertManip_augm) = (
    generalizedInertiaMat_build(n_arm, n_link, linkPosInert_wrtBase, CMPos_wrtBase,
                                inertiaTensor_inertial, mass_struct, jacobianLinearManip_struct,
                                jacobianAngularManip_struct, jacobianLinear_coupling, jacobianAngular_coupling))

# Projeção para o plano XY: [x, y, yaw_z] -> índices [0, 1, 5]
idx = [0, 1, 5]
H0_py  = H0_inertiaBase[np.ix_(idx, idx)]
H0m_py = H0m_inertiaCoupling[idx, :]
Hm_py  = Hm_inertManip_augm
Hs_py  = H_genInert
J0_py  = -np.linalg.solve(H0_py, H0m_py)

def print_matlab(name, M):
    print(f"{name} = [")
    for row in M:
        print("  " + " ".join(f"{val: .10f}" for val in row) + ";")
    print("];\n")

print("% === POSIÇÃO DOS EFETUADORES (x, y) ===")
print("EE_D_py =", linAng_EE_chain[0:2, 0])
print("EE_E_py =", linAng_EE_chain[0:2, 1], "\n")

print_matlab("H0_py", H0_py)
print_matlab("H0m_py", H0m_py)
print_matlab("Hm_py", Hm_py)
print_matlab("Hstar_py", Hs_py)
print_matlab("J0_py", J0_py)