def jacobianLinear_build_timeDerivative(jointAxis_struct,inertialRB_link,inertialRB_joint,jointAxis_struct_dt,n_link,flg_refComput,jointPosInert_dt,linkPosInert_dt):
    
    import numpy as np
    
    from skewSymmetricMat_build import skewSymmetricMat_build
    
    ## PRE-ALLOCATION
    jacobianLinear_struct = np.zeros((3,n_link,n_link)) 

 
    for i_jacobLin_struct in range(n_link):
    
        ##  initialization
    
        # arguments
        jointPos_inert = inertialRB_joint[0:3,3,0]; jointPos_inert_dt = jointPosInert_dt[:,0]
        axis_skew = skewSymmetricMat_build(jointAxis_struct[:,0]); axis_skew_dt = skewSymmetricMat_build(jointAxis_struct_dt[:,0]) 
    
        
        # sequential jacobian 
        if(flg_refComput == 0): # link-based
            bodyPos_inert = inertialRB_link[0:3,3,i_jacobLin_struct]
            bodyPos_inert_dt = linkPosInert_dt[:,i_jacobLin_struct]
            
        else: # joint_based
            bodyPos_inert = inertialRB_joint[0:3,3,i_jacobLin_struct] 
            bodyPos_inert_dt = jointPosInert_dt[:,i_jacobLin_struct]
            
        
       
        
        jacobianLinear_matrix = np.matmul(axis_skew_dt, (bodyPos_inert - jointPos_inert).reshape(-1,1)) 
        jacobianLinear_matrix += np.matmul(axis_skew, (bodyPos_inert_dt - jointPos_inert_dt).reshape(-1,1)) 
        

    ## local jacobian
    
        for i_jacobLin in range(1,i_jacobLin_struct+1):
    
            # arguments
            jointPos_inert = inertialRB_joint[0:3,3,i_jacobLin]; jointPos_inert_dt = jointPosInert_dt[:,i_jacobLin]
            axis_skew = skewSymmetricMat_build(jointAxis_struct[:,i_jacobLin]); axis_skew_dt = skewSymmetricMat_build(jointAxis_struct_dt[:,i_jacobLin]) 
        
            jacobianLinear_matrix_loc = np.matmul(axis_skew_dt, (bodyPos_inert - jointPos_inert).reshape(-1,1))
            jacobianLinear_matrix_loc += np.matmul(axis_skew, (bodyPos_inert_dt - jointPos_inert_dt).reshape(-1,1))
            
            
            jacobianLinear_matrix = np.hstack((jacobianLinear_matrix, jacobianLinear_matrix_loc)) 
        
        jacobianLinear_matrix = np.hstack((jacobianLinear_matrix,np.zeros((3,n_link.max() - (i_jacobLin_struct+1))))) 
        
        jacobianLinear_struct[:,:,i_jacobLin_struct] = jacobianLinear_matrix
                                           
    
    return jacobianLinear_struct