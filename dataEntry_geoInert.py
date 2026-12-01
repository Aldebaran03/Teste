def dataEntry_geoInert(inertiaMoments_struct, mass_struct, b_0, link_length):
    # INERTIA [Ix, Iy, Iz] -> Iz corresponde à inércia planar (I_CM)
    inertiaMoments_struct[:, 0, 0] = [0.0404, 0.0404, 0.0404]  # Base (Corpo 1)

    # Braço 1 (Direito)
    inertiaMoments_struct[:, 0, 1] = [0.0182, 0.0182, 0.0182]  # Elo 1 (Corpo 2)
    inertiaMoments_struct[:, 1, 1] = [0.0182, 0.0182, 0.0182]  # Elo 2 (Corpo 2)
    inertiaMoments_struct[:, 2, 1] = [0.0115, 0.0115, 0.0115]  # Elo 3 (Corpo 3)

    # Braço 2 (Esquerdo)
    inertiaMoments_struct[:, 0, 2] = [0.0182, 0.0182, 0.0182]  # Elo 1 (Corpo 2)
    inertiaMoments_struct[:, 1, 2] = [0.0182, 0.0182, 0.0182]  # Elo 2 (Corpo 2)
    inertiaMoments_struct[:, 2, 2] = [0.0115, 0.0115, 0.0115]  # Elo 3 (Corpo 3)

    # MASSAS (kg)
    mass_struct[0, 0] = 4.780  # Base

    mass_struct[0, 1] = 1.380  # m11
    mass_struct[1, 1] = 1.380  # m12
    mass_struct[2, 1] = 1.011  # m13

    mass_struct[0, 2] = 1.380  # m21
    mass_struct[1, 2] = 1.380  # m22
    mass_struct[2, 2] = 1.011  # m23

    # ORIENTAÇÃO DA JUNTA 1 EM RELAÇÃO À BASE (graus)
    phi_roll_joint1    = [0, 0]
    theta_pitch_joint1 = [0, 0]
    yaw_psi_joint1     = [90, -90]

    # POSIÇÃO DAS JUNTAS-PIVÔ (b_0 = [±L0/2, 0, 0])
    b_0[:, 0] = [ 0.075, 0, 0]  # Braço 1 (Direito)
    b_0[:, 1] = [-0.075, 0, 0]  # Braço 2 (Esquerdo)

    # COMPRIMENTOS DOS ELOS (m): L + R da Tabela 5
    link_length[:, 0] = [0.255, 0.255, 0.215]  # Braço 1
    link_length[:, 1] = [0.255, 0.255, 0.215]  # Braço 2

    return (inertiaMoments_struct, mass_struct, b_0, link_length,
            phi_roll_joint1, theta_pitch_joint1, yaw_psi_joint1)
