def detumbling_solve(controlledVar_TS, generalized_jacobian,jacobTask_base, H0_inv, robot_momentum, joint_telemetry_lexic,joint_mission):

    import numpy as np
    
     # select variables to be controlled
    controlledVar_TS_lexic = controlledVar_TS.flatten('F')
     
    dtb_count = -1
    for i_dtb in range(len(controlledVar_TS_lexic)):
         
         if controlledVar_TS_lexic[i_dtb] == 1 :
             
             dtb_count += 1
             
             if dtb_count == 0:
                 jacobGJM_indexed = generalized_jacobian[i_dtb,:]
             
             else:
                 jacobGJM_indexed = np.vstack((jacobGJM_indexed, generalized_jacobian[i_dtb,:]))
                 
             
    
    count_dtb = -1
    for i_arm in range(np.size(controlledVar_TS,1)):
        
        for i_axis in range(np.size(controlledVar_TS,0)):
            
            if controlledVar_TS[i_axis,i_arm] == 1:
                
                count_dtb += 1
                
                if count_dtb == 0:
                    
                    jacobTask_base_indexed = (-np.matmul(jacobTask_base[:,:,i_arm],np.matmul(H0_inv,robot_momentum)))[i_axis]
                else:
                    jacobTask_base_indexed = np.vstack(( jacobTask_base_indexed,(-np.matmul(jacobTask_base[:,:,i_arm],np.matmul(H0_inv,robot_momentum)))[i_axis]))
                    
        
    b_0 = jacobTask_base_indexed.copy()
    a_0 = jacobGJM_indexed.copy()
    
    
    if np.sum(controlledVar_TS) > 1:
            
        q_r = np.squeeze((np.matmul(np.linalg.pinv(a_0),b_0)))
        jointRef_fromTask_vel_lexic = q_r.copy()
        
    else:
        
        q_r = b_0 / a_0[joint_mission]
        
        jointRef_fromTask_vel_lexic = np.zeros(len(joint_telemetry_lexic))
        jointRef_fromTask_vel_lexic[joint_mission] = q_r
        
    
    
    return jointRef_fromTask_vel_lexic