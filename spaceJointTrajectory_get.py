def spaceJointTrajectory_get(initial_point,final_point,t_sm,Tati,n_link,n_arm): 

    import numpy as np; import math
    
    from jointTraject_def import jointTraject_def
    from jointTrajectoryRef_get import jointTrajectoryRef_get
    
    ## manual input
    
    pos_data,vel_data,accel_data,final_time = jointTraject_def(initial_point,final_point,n_link,n_arm)

    
    ## data build
    n_itr = int(np.ceil(t_sm/Tati)) 
    
    trajectRef_joint = np.zeros((n_link.max(),n_itr,n_arm))
    trajectRefVel_joint = np.zeros((n_link.max(),n_itr,n_arm))
    trajectRefAccel_joint = np.zeros((n_link.max(),n_itr,n_arm)) 

    for i_arm in range(n_arm): 
        
        for i_trj in range(n_link[i_arm]):
    
            trajectRef_get = jointTrajectoryRef_get(pos_data[i_trj,:,i_arm],vel_data[i_trj,:,i_arm],accel_data[i_trj,:,i_arm],t_sm,Tati,final_time)
            trajectRef_joint[i_trj,:,i_arm] = trajectRef_get

        trajectRef_joint[:,:,i_arm] = trajectRef_joint[:,:,i_arm] * math.pi/180 # conversion to radians

    # upper telemetry computing
    

    for i_trj in range(1,n_itr):
        trajectRefVel_joint[:,i_trj,i_arm] = (1/Tati)* (trajectRef_joint[:,i_trj,i_arm] - trajectRef_joint[:,i_trj-1,i_arm]) 
    

    for i_trj in range(2,n_itr):
        trajectRefAccel_joint[:,i_trj,i_arm] = (1/Tati**2)* (trajectRef_joint[:,i_trj,i_arm] - 2*trajectRef_joint[:,i_trj-1,i_arm] + trajectRef_joint[:,i_trj-2,i_arm]) 
    
        
    
    return trajectRef_joint,trajectRefAccel_joint