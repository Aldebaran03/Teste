def jacobianLinear_build(jointAxis_struct,inertialRB_link,inertialRB_joint,n_link,flg_refComput):
    
    import numpy as np
    
    from skewSymmetricMat_build import skewSymmetricMat_build
    
    
    ## PRE-ALLOCATION
    if(flg_refComput == 0): 
        
        jacobianLinear_struct = np.zeros((3,n_link,n_link)) 
    else:
        jacobianLinear_struct = np.zeros((3,n_link,n_link+1)) 
    for i_jacobLin_struct in range(np.size(jacobianLinear_struct,2)):
        
        ##  initialization
    
        # arguments
        jointPos_inert = inertialRB_joint[0:3,3,0] 
        axis_skew = skewSymmetricMat_build(jointAxis_struct[:,0]) 
      
        # sequential jacobian 
        if(flg_refComput == 0): # link-based
            bodyPos_inert = inertialRB_link[0:3,3,i_jacobLin_struct]
        else: # joint_based
            bodyPos_inert = inertialRB_joint[0:3,3,i_jacobLin_struct] 
          
        jacobianLinear_matrix = np.matmul(axis_skew, (bodyPos_inert - jointPos_inert).reshape(-1,1)) 
        
        
        
    ## local jacobian
   
        for i_jacobLin in range(1,min(i_jacobLin_struct+1,n_link)):
    
            # arguments
            jointPos_inert = inertialRB_joint[0:3,3,i_jacobLin] 
            axis_skew = skewSymmetricMat_build(jointAxis_struct[:,i_jacobLin])
            
            """     
                  % sequential jacobian
                 if(flg_refComput == 0) % link-based
                     bodyPos_inert = inertialRB_link(1:3,4,i_jacobLin_struct); 
                 else % joint-based
                     bodyPos_inert = inertialRB_joint(1:3,4,i_jacobLin_struct); 
                 end
            """
           
            jacobianLinear_matrix = np.hstack((jacobianLinear_matrix, np.matmul(axis_skew, (bodyPos_inert - jointPos_inert).reshape(-1,1)))) 
        
        jacobianLinear_matrix = np.hstack((jacobianLinear_matrix,np.zeros((3,n_link - min((i_jacobLin_struct+1,n_link)))))) 
         
        jacobianLinear_struct[:,:,i_jacobLin_struct] = jacobianLinear_matrix
                                          
    return jacobianLinear_struct