def inertiaCouplingMatrix_timeDerivative(n_arm,n_link,jacobianLinearManip_struct_dt,jacobianLinearManip_struct,mass_struct,inertiaTensor_inertial,jacobianAngularManip_struct,linkPosInert_wrtBase,inertiaTensor_inertial_dt,jacobianAngularManip_struct_dt,linkPosInert_wrtBase_dt): 
    
    import numpy as np
    from jacobianLinearCoupling_build import jacobianLinearCoupling_build; from skewSymmetricMat_build import skewSymmetricMat_build
    
    H0m_inertiaCoupling_blocks_dt = np.zeros((6,n_link.max(),n_arm))
    jacobianLinear_coupling_dt = np.zeros((3,n_link.max(),n_arm))
    jacobianAngular_coupling_dt = np.zeros((3,n_link.max(),n_arm))
    
    
    # coupling linear jacobian 
    for i_arm in range(n_arm): 
        
        jacobianLinear_coupling_dt[:,:,i_arm] = jacobianLinearCoupling_build(n_link[i_arm],jacobianLinearManip_struct_dt[:,:,:,i_arm],mass_struct[:,i_arm+1]) 

    # coupling angular jacobian        
    
    for i_arm in range(n_arm): 
        
        count_loc = np.zeros((3,n_link.max()))
        
        for i_link in range(n_link[i_arm]): 
            
            count_loc += np.matmul(inertiaTensor_inertial_dt[:,:,i_link,i_arm+1],jacobianAngularManip_struct[:,:,i_link,i_arm])
            count_loc += np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],jacobianAngularManip_struct_dt[:,:,i_link,i_arm])
            count_loc += mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_wrtBase_dt[:,i_link,i_arm]),jacobianLinearManip_struct[:,:,i_link,i_arm])
            count_loc += mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]),jacobianLinearManip_struct_dt[:,:,i_link,i_arm])
            
        jacobianAngular_coupling_dt[:,:,i_arm] = count_loc
        
        H0m_inertiaCoupling_blocks_dt[:,:,i_arm] = np.array([np.vstack((jacobianLinear_coupling_dt[:,:,i_arm], jacobianAngular_coupling_dt[:,:,i_arm]))]) 


    H0m_inertiaCoupling_dt = np.transpose(H0m_inertiaCoupling_blocks_dt[:,:,0])
    for i_arm in range(1,n_arm): 
       H0m_inertiaCoupling_dt = np.vstack((H0m_inertiaCoupling_dt, np.transpose(H0m_inertiaCoupling_blocks_dt[:,:,i_arm])))
    
    H0m_inertiaCoupling_dt = np.transpose(H0m_inertiaCoupling_dt)
    
    return H0m_inertiaCoupling_dt,H0m_inertiaCoupling_blocks_dt