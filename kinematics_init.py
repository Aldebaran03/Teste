def kinematics_init(n_link,n_arm): 
    
    import numpy as np; import math
    
    from dataEntry_kinematics import dataEntry_kinematics
    ## kinematics initilization
   
    jointAngle_init = np.zeros((n_link.max(),n_arm)); jointDeriv_init = np.zeros((n_link.max(),n_arm)) 
    
    ## SYSTEM ENTRIES 
    basePos_init, baseAng_init, jointAngle_init, jointDeriv_init = (
                                                                    dataEntry_kinematics(
                                                                            jointAngle_init, jointDeriv_init))
    
    
    phi_roll_base = baseAng_init[0]
    theta_pitch_base = baseAng_init[1] 
    yaw_psi_base = baseAng_init[2]
    
    
# ..........................................................
    
    ## PRE-PROCESSING
    basePos_init = (np.array(basePos_init)).reshape(-1,1); jointAngle_init = (np.array(jointAngle_init)); jointDeriv_init = (np.array(jointDeriv_init))
    
    '''
    if(flg_extJointInit): 
        jointAngle_init = jointAngle_init_ext
    '''
    baseAngle_init = np.array([phi_roll_base,theta_pitch_base,yaw_psi_base]).reshape(-1,1)
    
    # radian conversion 
    baseAngle_init = baseAngle_init * math.pi/180 
    
    jointAngle_init = jointAngle_init * math.pi/180 
    jointDeriv_init = jointDeriv_init * math.pi/180
    
    
    return baseAngle_init,jointAngle_init,jointDeriv_init,basePos_init
    
        