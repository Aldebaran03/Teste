def taskSpaceJacobians_computing(joint_telemetry_vel,jointAxis_struct,inertialRB_link,inertialRB_joint,jacobianAngularManip_struct,jointPosInert_wrtBase,jointPosInert,n_link,n_arm): 
    
    import numpy as np
    
    from jacobianLinear_build import jacobianLinear_build    
    from skewSymmetricMat_build import skewSymmetricMat_build    
    
    jacobianLinearManipTask_struct = np.zeros((3,n_link.max(),n_link.max()+1,n_arm))
    jacobTask_joint = np.zeros((6,n_link.max(),n_arm))
    jacobTask_base = np.zeros((6,6,n_arm))
    
    
    for i_arm in range(n_arm): 
    
    ## contribution of joint rate
    
        jacobianLinearManipTask_struct[:,:,:,i_arm] = jacobianLinear_build(jointAxis_struct[:,:,i_arm],inertialRB_link[:,:,:,i_arm+1],inertialRB_joint[:,:,:,i_arm+1],n_link[i_arm],1)  # space-task jacobian
        
        
        jacobTask_joint[:,:,i_arm] = np.vstack((jacobianLinearManipTask_struct[:,:,n_link[i_arm],i_arm], jacobianAngularManip_struct[:,:,n_link[i_arm]-1,i_arm])) 
        
    ## contribution of base-spacecraft
        
      
        jacobTask_base[:,:,i_arm] = np.vstack((np.hstack((np.eye((3)), -skewSymmetricMat_build(jointPosInert_wrtBase[:,n_link[i_arm],i_arm]))), 
                          np.hstack((np.zeros((3,3)),np.eye((3))))))   
    
        
    return jacobTask_joint,jacobTask_base