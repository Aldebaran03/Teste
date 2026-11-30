def dataEntry_kinematics(jointAngle_init, jointDeriv_init):
    basePos_init = [0, 0, 0]
    baseAng_init = [0, 0, 0]  # [phi, theta, yaw] em graus

    jointAngle_init[:, 0] = [ 15,  30, -20]  # Braço 1 (Direito) [graus]
    jointAngle_init[:, 1] = [-25, -40,  10]  # Braço 2 (Esquerdo) [graus]

    jointDeriv_init[:, 0] = [0, 0, 0]
    jointDeriv_init[:, 1] = [0, 0, 0]

    return basePos_init, baseAng_init, jointAngle_init, jointDeriv_init