def spaceTaskTrajectory_get(t_sm,Tati,n_link,posInit_EE,angInit_EE,posFinal_EE,angFinal_EE,n_arm): 
    
    import numpy as np; import math
    
    from taskSpaceTrajectory_linear_def import taskSpaceTrajectory_linear_def
    from taskSpaceTrajectory_angular_def import taskSpaceTrajectory_angular_def
    from jointTrajectoryRef_get import jointTrajectoryRef_get
    
    ## MANUAL ENTRIES
    
    # end-effector's desired linear velocity
    linPos_data,linVel_data,linAccel_data,final_time = taskSpaceTrajectory_linear_def(posInit_EE,posFinal_EE,n_arm) 

    # end-effector's desired angular velocity
    angPos_data,angVel_data,angAccel_data,final_time = taskSpaceTrajectory_angular_def(angInit_EE,angFinal_EE,n_arm) 
    
    
    ## DATA BUILD
    
    # position
    linTrajectRefPos_joint = np.zeros((3,int(np.ceil(t_sm/Tati)),n_arm))
    angTrajectRefPos_joint = np.zeros((3,int(np.ceil(t_sm/Tati)),n_arm))
    
    # velocity
    linTrajectRefVel_joint = np.zeros((3,int(np.ceil(t_sm/Tati)),n_arm)) 
    angTrajectRefVel_joint = np.zeros((3,int(np.ceil(t_sm/Tati)),n_arm)) 
    
    
    # acceleration
    linTrajectRefAccel_joint = np.zeros((3,int(np.ceil(t_sm/Tati)),n_arm)) 
    angTrajectRefAccel_joint = np.zeros((3,int(np.ceil(t_sm/Tati)),n_arm)) 


    for i_arm in range(n_arm):
        
        for i_trj in range(3): 
    
            # linear position
            linTrajectRef_get = jointTrajectoryRef_get(linPos_data[i_trj,:,i_arm],linVel_data[i_trj,:,i_arm],linAccel_data[i_trj,:,i_arm],t_sm,Tati,final_time)
            linTrajectRefPos_joint[i_trj,:,i_arm] = linTrajectRef_get 
       
        for i_trj in range(3): 
            # angular position
            angTrajectRef_get = jointTrajectoryRef_get(angPos_data[i_trj,:,i_arm],angVel_data[i_trj,:,i_arm],angAccel_data[i_trj,:,i_arm],t_sm,Tati,final_time)
            angTrajectRefPos_joint[i_trj,:,i_arm] = (math.pi/180)*angTrajectRef_get; 
        
        #  HIGHER ORDER DERIVATIVES

        # velocity
        for i_trj in range(1,int(np.ceil(t_sm/Tati))): 
            linTrajectRefVel_joint[:,i_trj,i_arm] = (1/Tati)*(linTrajectRefPos_joint[:,i_trj,i_arm] - linTrajectRefPos_joint[:,i_trj-1,i_arm])
        
        
        for i_trj in range(1,int(np.ceil(t_sm/Tati))):
           angTrajectRefVel_joint[:,i_trj,i_arm] = (1/Tati)*(angTrajectRefPos_joint[:,i_trj,i_arm] - angTrajectRefPos_joint[:,i_trj-1,i_arm])
        
        # acceleration
        for i_trj in range(2,int(np.ceil(t_sm/Tati))):
            linTrajectRefAccel_joint[:,i_trj,i_arm] = (1/Tati**2)*(linTrajectRefPos_joint[:,i_trj,i_arm] - 2*linTrajectRefPos_joint[:,i_trj-1,i_arm] + linTrajectRefPos_joint[:,i_trj-2,i_arm])
        
        for i_trj in range(2,int(np.ceil(t_sm/Tati))):
           angTrajectRefAccel_joint[:,i_trj,i_arm] = (1/Tati**2)*(angTrajectRefPos_joint[:,i_trj,i_arm] - 2*angTrajectRefPos_joint[:,i_trj-1,i_arm] + angTrajectRefPos_joint[:,i_trj-2,i_arm])
        

    return linTrajectRefPos_joint,angTrajectRefPos_joint,linTrajectRefAccel_joint,angTrajectRefAccel_joint