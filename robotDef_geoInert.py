def robotDef_geoInert(): 

    import numpy as np; import math
    
    from dataEntry_arms import dataEntry_arms
    from dataEntry_geoInert import dataEntry_geoInert
    
    
    # SYSTEM ENTRIES
    n_arm, n_link = dataEntry_arms()
    
    n_link = np.array(n_link)
    inertiaMoments_struct = np.zeros((3,n_link.max(),n_arm + 1)); mass_struct = np.zeros((n_link.max(),n_arm + 1))
    b_0 = np.zeros((3,n_arm)); link_length = np.zeros((n_link.max(),n_arm))
    
    # SYSTEM ENTRIES
    (inertiaMoments_struct,mass_struct,b_0,link_length,
     phi_roll_joint1,theta_pitch_joint1,yaw_psi_joint1) = dataEntry_geoInert(
                                                         inertiaMoments_struct,mass_struct,b_0,link_length)
# ..................................................................................

    J2CM_linkLength = np.zeros((n_link.max(),n_arm)); CM2J_linkLength = np.zeros((n_link.max(),n_arm))
    joint1_angle = np.zeros((3,n_arm))
    inertiaTensor_struct = np.zeros((3,3,n_link.max(),n_arm + 1))

    ## PRE-PROCESSING

   # positions of link's CM (alinhado com c11, c12, c13 da Tabela 5 - Robô 1)
    c_links = np.array([[0.144, 0.144],
                        [0.144, 0.144],
                        [0.103, 0.103]])
    for i_arm in range(n_arm):
        for i in range(n_link[i_arm]):
            J2CM_linkLength[i, i_arm] = c_links[i, i_arm]
            CM2J_linkLength[i, i_arm] = link_length[i, i_arm] - c_links[i, i_arm]
      
    # 1st joint attitude
    for i_arm in range(n_arm): 
        joint1_angle[:,i_arm] = [phi_roll_joint1[i_arm], theta_pitch_joint1[i_arm], yaw_psi_joint1[i_arm]] # arm 1
    
    joint1_angle = joint1_angle*math.pi/180; # conversion to rad
    
    
    # inertia tensors
    inertiaTensor_struct[:,:,0,0] = np.diag(inertiaMoments_struct[:,0,0])

    for i_arm in range(n_arm): 
        
            for i_inert in range(n_link[i_arm]):
        
                inertiaTensor_struct[:,:,i_inert,i_arm+1] = np.diag(inertiaMoments_struct[:,i_inert,i_arm+1])
        
    
    
    
    return n_link,inertiaTensor_struct,mass_struct,J2CM_linkLength,CM2J_linkLength,joint1_angle,b_0,n_arm
    
