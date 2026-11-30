def jacobianAngularCoupling_build(n_link,linkPosInert_wrtBase,jacobianAngularManip_struct,jacobianLinearManip_struct,mass_struct,inertiaTensor_inertial): 
    
    import numpy as np
    
    from skewSymmetricMat_build import skewSymmetricMat_build    

    sum_jacobCoupAng = np.zeros((3,n_link.max()));
    
    ##
    
    for i_link in range(n_link): 
    
        linkPosInert_mat = skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link]) 
       
        sum_jacobCoupAng = sum_jacobCoupAng + (np.matmul(inertiaTensor_inertial[:,:,i_link], jacobianAngularManip_struct[:,:,i_link]) + mass_struct[i_link] * np.matmul(linkPosInert_mat, jacobianLinearManip_struct[:,:,i_link])) 
        
    
    jacobianAngular_coupling = sum_jacobCoupAng; 


    return jacobianAngular_coupling