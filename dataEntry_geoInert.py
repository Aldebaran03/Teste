def dataEntry_geoInert(inertiaMoments_struct, mass_struct, b_0, link_length):
    # INERTIA [Ix, Iy, Iz] -> Iz corresponde à inércia planar do MATLAB
    # Ix e Iy são mantidos positivos para garantir H0 invertível em 6D
    inertiaMoments_struct[:, 0, 0] = [0.0404, 0.0404, 0.0404]  # Base (I0)

    # Braço 1 (Direito)
    inertiaMoments_struct[:, 0, 1] = [0.0182, 0.0182, 0.0182]  # Elo 1 (I11)
    inertiaMoments_struct[:, 1, 1] = [0.0115, 0.0115, 0.0115]  # Elo 2 (I12)
    inertiaMoments_struct[:, 2, 1] = [0.0062, 0.0062, 0.0062]  # Elo 3 (I13)

    # Braço 2 (Esquerdo)
    inertiaMoments_struct[:, 0, 2] = [0.0182, 0.0182, 0.0182]  # Elo 1 (I21)
    inertiaMoments_struct[:, 1, 2] = [0.0115, 0.0115, 0.0115]  # Elo 2 (I22)
    inertiaMoments_struct[:, 2, 2] = [0.0062, 0.0062, 0.0062]  # Elo 3 (I23)

    # MASSAS (kg)
    mass_struct[0, 0] = 4.780  # Base (m0)

    mass_struct[0, 1] = 1.380  # m11
    mass_struct[1, 1] = 1.011  # m12
    mass_struct[2, 1] = 0.720  # m13

    mass_struct[0, 2] = 1.380  # m21
    mass_struct[1, 2] = 1.011  # m22
    mass_struct[2, 2] = 0.720  # m23

    # ORIENTAÇÃO DA JUNTA 1 EM RELAÇÃO À BASE (graus)
    # yaw = 90° alinha os braços com +y quando q = 0 (igual ao MATLAB)
    phi_roll_joint1   = [0, 0]
    theta_pitch_joint1 = [0, 0]
    yaw_psi_joint1    = [90, -90]

    # POSIÇÃO DAS JUNTAS-PIVÔ (b_0 = [±L0/2, 0, 0], com L0 = 0.150 m)
    b_0[:, 0] = [ 0.075, 0, 0]  # Braço 1 (Direito)
    b_0[:, 1] = [-0.075, 0, 0]  # Braço 2 (Esquerdo)

    # COMPRIMENTOS DOS ELOS (m)
    link_length[:, 0] = [0.255, 0.215, 0.165]  # Braço 1
    link_length[:, 1] = [0.255, 0.215, 0.165]  # Braço 2

    return (inertiaMoments_struct, mass_struct, b_0, link_length,
            phi_roll_joint1, theta_pitch_joint1, yaw_psi_joint1)
