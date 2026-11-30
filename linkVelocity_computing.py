def linkVelocity_computing(mass_struct,base_pos,base_linVel,base_angVel,jointPosInert,linkPosInert,joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,jointAxis_struct,n_link,n_arm,Tati):
    
    import numpy as np
    
    from skewSymmetricMat_build import skewSymmetricMat_build
    
    linVel_joint = np.zeros((len(base_linVel),n_link.max()+1,n_arm))
    linVel_link = np.zeros((len(base_linVel),n_link.max(),n_arm))
    
    angVel_link = np.zeros((len(base_angVel),n_link.max(),n_arm))
    
    
    ## link's telemetry
    lin_moment = np.zeros(3)
    for i_arm in range(n_arm): 
        
        
        for i_link in range(n_link[i_arm]):
     
            jointEffectLin_joint_sum = np.zeros(3)
            jointEffectLin_link_sum = np.zeros(3)
            jointEffectAng_sum = np.zeros(3)
            
            for i_joint in range(i_link+1):
            
                
                jointEffectLin_joint_sum += np.matmul(skewSymmetricMat_build(jointAxis_struct[:,i_joint,i_arm]),(jointPosInert[:,i_link,i_arm] - jointPosInert[:,i_joint,i_arm])) * joint_telemetry_vel[i_joint,i_arm] 
                jointEffectLin_link_sum += np.matmul(skewSymmetricMat_build(jointAxis_struct[:,i_joint,i_arm]),(linkPosInert[:,i_link,i_arm] - jointPosInert[:,i_joint,i_arm])) * joint_telemetry_vel[i_joint,i_arm] 
        
                jointEffectAng_sum += jointAxis_struct[:,i_joint,i_arm] * joint_telemetry_vel[i_joint,i_arm] 
                
                
            
            linVel_joint[:,i_link,i_arm] = base_linVel + np.matmul(skewSymmetricMat_build(base_angVel), (jointPosInert[:,i_link,i_arm] - base_pos)) + jointEffectLin_joint_sum
            linVel_link[:,i_link,i_arm] = base_linVel + np.matmul(skewSymmetricMat_build(base_angVel), (linkPosInert[:,i_link,i_arm] - base_pos)) + jointEffectLin_link_sum
            
            angVel_link[:,i_link,i_arm] = base_angVel + jointEffectAng_sum
            
            
            lin_moment = lin_moment + linVel_link[:,i_link,i_arm] * mass_struct[i_link,i_arm+1]
        
        # end-effector
        
        i_link = n_link[i_arm]
        jointEffectLin_joint_sum = np.zeros(3)
       
        for i_joint in range(i_link):
            
                jointEffectLin_joint_sum += np.matmul(skewSymmetricMat_build(jointAxis_struct[:,i_joint,i_arm]),(jointPosInert[:,i_link,i_arm] - jointPosInert[:,i_joint,i_arm])) * joint_telemetry_vel[i_joint,i_arm] 
                
        
        linVel_joint[:,n_link[i_arm],i_arm] = base_linVel + np.matmul(skewSymmetricMat_build(base_angVel), (jointPosInert[:,n_link[i_arm],i_arm] - base_pos)) + jointEffectLin_joint_sum
    
    lin_moment = lin_moment + base_linVel * mass_struct[0,0]
    
    
    return linVel_link,linVel_joint,angVel_link


