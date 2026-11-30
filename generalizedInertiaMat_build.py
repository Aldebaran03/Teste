def generalizedInertiaMat_build(n_arm,n_link,linkPosInert_wrtBase,CMPos_wrtBase,inertiaTensor_inertial,mass_struct,jacobianLinearManip_struct,jacobianAngularManip_struct,jacobianLinear_coupling,jacobianAngular_coupling):
                               
    import numpy as np
    
    from skewSymmetricMat_build import skewSymmetricMat_build
    from multiply_matrices import multiply_matrices
    from generalizedInertiaMatrix_nArm_blocksBuild import generalizedInertiaMatrix_nArm_blocksBuild
    
    H0m_inertiaCoupling_blocks = np.zeros((6,n_link.max(),n_arm))
    Hm_inertManip = np.zeros((n_link.max(),n_link.max(),n_arm))
    Hm_inertManip_augm = np.zeros((n_link.max()*n_arm,n_link.max() * n_arm))
    
    H_genInert_blocks = np.zeros((n_link.max(),n_link.max(),n_arm,n_arm))
    
    sum_inertiaMatrix_aboutBase = np.zeros((3,3)); H0_inv = []
    
    
    
    for i_arm in range(n_arm): 
    
        ## PARTIAL EFFECTS (base, coupling, manipulator)
    
        # # base-spacecraft inertia matrix (H0)
    
    
        for i_joint in range(n_link[i_arm]): 
    
            skewMat_linkPos_wrtBase = skewSymmetricMat_build(linkPosInert_wrtBase[:,i_joint,i_arm])
            
            sum_inertiaMatrix_aboutBase = sum_inertiaMatrix_aboutBase + (inertiaTensor_inertial[:,:,i_joint,i_arm+1] - mass_struct[i_joint,i_arm+1] * np.matmul(skewMat_linkPos_wrtBase, skewMat_linkPos_wrtBase)) 
     
    
        if(i_arm == (n_arm - 1)): 
            Hs_inertiaMatrix_aboutBase = sum_inertiaMatrix_aboutBase + inertiaTensor_inertial[:,:,0,0] # Hs
     
            
            H0_inertiaBase = np.vstack(( np.hstack((sum(sum(mass_struct)) * np.eye(3) , sum(sum(mass_struct)) * skewSymmetricMat_build(CMPos_wrtBase))), 
                            np.hstack((sum(sum(mass_struct)) * skewSymmetricMat_build(CMPos_wrtBase) , Hs_inertiaMatrix_aboutBase)))) 
            
     
        
            H0_inv = np.linalg.inv(H0_inertiaBase)
            
            
    ##  dynamic-coupling inertia matrix (H0m)

        H0m_inertiaCoupling_blocks[:,:,i_arm] = np.array([np.vstack((jacobianLinear_coupling[:,:,i_arm], jacobianAngular_coupling[:,:,i_arm]))]) 
        
        
    # #  manipulator inertia matrix (Hm)

        sum_Hm = np.zeros((n_link.max(),n_link.max()))  
        
        for i_m in range(n_link[i_arm]): 
            angular_term = np.matmul(np.matmul(np.transpose(jacobianAngularManip_struct[:,:,i_m,i_arm]), inertiaTensor_inertial[:,:,i_m,i_arm+1]), jacobianAngularManip_struct[:,:,i_m,i_arm])
            linear_term = mass_struct[i_m,i_arm+1]*np.matmul(np.transpose(jacobianLinearManip_struct[:,:,i_m,i_arm]),jacobianLinearManip_struct[:,:,i_m,i_arm])
            
           
            sum_Hm = sum_Hm + (angular_term + linear_term) 
           
            
        
     
        Hm_inertManip[:,:,i_arm] = sum_Hm

    # put inertia matrix in block structure
            
    for i_arm in range(n_arm): 
        Hm_inertManip_augm[sum(n_link[0:i_arm]):sum(n_link[0:i_arm+1]),sum(n_link[0:i_arm]):sum(n_link[0:i_arm+1])] = Hm_inertManip[:,:,i_arm]
        
        
    """
    for i_line in range(n_arm): 
        for i_column in range(n_arm): 
            
            if(i_line == i_column): 
                H_genInert_blocks[:,:,i_line,i_column] = Hm_inertManip[:,:,i_line] - np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_line])
    
   """
    
    H0m_inertiaCoupling = np.transpose(H0m_inertiaCoupling_blocks[:,:,0])
    for i_arm in range(1,n_arm): 
       H0m_inertiaCoupling = np.vstack((H0m_inertiaCoupling, np.transpose(H0m_inertiaCoupling_blocks[:,:,i_arm])))
    
    H0m_inertiaCoupling = np.transpose(H0m_inertiaCoupling)
    H0m_inv = np.linalg.pinv(H0m_inertiaCoupling)
    
    ## GENERALIZED INERTIA MATRIX (H)
    
    
    for i_line in range(n_arm): 
        for i_column in range(n_arm): 
            
            if(i_line == i_column): 
                H_genInert_blocks[:,:,i_line,i_column] = Hm_inertManip[:,:,i_line] - np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_line])
            else:
                H_genInert_blocks[:,:,i_line,i_column] = - np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]), H0_inv), H0m_inertiaCoupling_blocks[:,:,i_column])
              
    
    # generalized inertia matrix
    
    H_genInert = generalizedInertiaMatrix_nArm_blocksBuild(H_genInert_blocks,n_arm)

    """
    for i_column in range(n_arm): 
        for i_line in range(n_arm): 
            
                if(i_line == 0): 
                    H_genInert_line = H_genInert_blocks[:,:,i_column,i_line]
                else:
                    H_genInert_line = np.hstack((H_genInert_line,H_genInert_blocks[:,:,i_column,i_line]))
                
        if(i_column == 0): 
            H_genInert = H_genInert_line
            
        else:
            H_genInert = np.vstack((H_genInert,H_genInert_line))
    """
    
    return H_genInert,H0_inertiaBase,H0_inv,H0m_inertiaCoupling_blocks,H0m_inertiaCoupling,H0m_inv,Hm_inertManip,Hs_inertiaMatrix_aboutBase,H_genInert_blocks,Hm_inertManip_augm