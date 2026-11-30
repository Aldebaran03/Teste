import numpy as np
from initialize_simulation import initialize_simulation
from robotFrames_updating import robotFrames_updating
from linkPositionStruct_computing import linkPositionStruct_computing
from inertiaTensorInertial_computing import inertiaTensorInertial_computing
from jointSpaceJacobians_computing import jointSpaceJacobians_computing
from generalizedInertiaMat_build import generalizedInertiaMat_build

# 1. Carrega parâmetros geométricos e inerciais (3 elos/braço)
(n_arm, n_link, inertiaTensor_struct, mass_struct, J2CM_linkLength, CM2J_linkLength,
 joint1_angle, b_0, basePos_init, baseAngle_init, jointAngle_init, jointDeriv_init,
 Tati, t_sm, n_itr, flgDisp_struct, flgControl_struct, torque_sat, fixedRB_jointRot_1,
 timeInit_strg, timeDurat_strg, timeRise_strg, amplitude_strg, flg_internalTask,
 controlledVar_TS, Kp, Kd, joint_mission) = initialize_simulation(0)

# 2. Configuração da trajetória polinomial de 5ª ordem (assimétrica)
T_sim = 5.0
dt = 0.001
N = int(round(T_sim / dt)) + 1
t = np.linspace(0.0, T_sim, N)

# Postura inicial e final [graus] -> coluna 0: Braço Dir, coluna 1: Braço Esq
q_ini = np.deg2rad(np.array([[ 15.0, -25.0],
                             [ 30.0, -40.0],
                             [-20.0,  10.0]]))

q_fim = np.deg2rad(np.array([[ 45.0, -10.0],
                             [-15.0,  20.0],
                             [ 25.0, -30.0]]))

tau = t / T_sim
s = 10*(tau**3) - 15*(tau**4) + 6*(tau**5)

q_traj = np.zeros((3, 2, N))
for k in range(N):
    q_traj[:, :, k] = q_ini + (q_fim - q_ini) * s[k]

# 3. Inicialização da base no repouso (M = 0)
base_pos = np.array([0.0, 0.0, 0.0])
base_angle = np.array([0.0, 0.0, 0.0])

# Colunas: [t, x0, y0, theta0, eeD_x, eeD_y, eeE_x, eeE_y, cm_x, cm_y]
historico = np.zeros((N, 10))

print("Executando Trajectory Replay em Python (5001 passos)...")
for k in range(N):
    q_k = q_traj[:, :, k]

    # Cinemática e centros de massa
    inertialRB_joint, inertialRB_link, _, _ = robotFrames_updating(
        q_k, base_pos, base_angle, J2CM_linkLength, CM2J_linkLength,
        fixedRB_jointRot_1, b_0, n_link, n_arm)

    CMPos_inert, CMPos_wrtBase, linkPosInert_wrtBase, _, _, _, linAng_EE_chain = (
        linkPositionStruct_computing(n_link, base_pos, inertialRB_link,
                                     inertialRB_joint, mass_struct, n_arm))

    # Tensores de inércia, Jacobianas e Matrizes Dinâmicas
    inertiaTensor_inertial = inertiaTensorInertial_computing(
        inertialRB_link, inertiaTensor_struct, n_link, n_arm)

    _, jacobianLinearManip_struct, jacobianAngularManip_struct, jacobianLinear_coupling, jacobianAngular_coupling = (
        jointSpaceJacobians_computing(linkPosInert_wrtBase, inertialRB_link, inertialRB_joint,
                                      inertiaTensor_inertial, mass_struct, n_link, n_arm))

    (_, _, H0_inv, _, H0m_inertiaCoupling, _, _, _, _, _) = (
        generalizedInertiaMat_build(n_arm, n_link, linkPosInert_wrtBase, CMPos_wrtBase,
                                    inertiaTensor_inertial, mass_struct, jacobianLinearManip_struct,
                                    jacobianAngularManip_struct, jacobianLinear_coupling,
                                    jacobianAngular_coupling))

    # Registra telemetria do passo k
    cm_xy = np.asarray(CMPos_inert).flatten()[0:2]
    historico[k, :] = [
        t[k],
        base_pos[0], base_pos[1], base_angle[2],
        linAng_EE_chain[0, 0], linAng_EE_chain[1, 0],
        linAng_EE_chain[0, 1], linAng_EE_chain[1, 1],
        cm_xy[0], cm_xy[1]
    ]

    # Atualiza a base via vínculo de momento (idêntico ao block_controlLoop.py)
    if k < N - 1:
        dq_lexic = (q_traj[:, :, k + 1] - q_k).flatten('F')
        dx0 = -H0_inv @ (H0m_inertiaCoupling @ dq_lexic)
        base_pos = base_pos + dx0[0:3]
        base_angle = base_angle + dx0[3:6]

np.savetxt("dados_validacao_py.csv", historico, delimiter=",", fmt="%.15e")
print("Concluído! Arquivo 'dados_validacao_py.csv' salvo com sucesso.")
