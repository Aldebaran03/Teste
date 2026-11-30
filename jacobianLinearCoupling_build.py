def jacobianLinearCoupling_build(n_link,jacobianLinearManip_struct,mass_struct): 
    
    import numpy as np
    
    sum_jacobCoupLin = np.zeros((3,n_link.max()))
    
    #
    
    for i_link in range(n_link): 
    
        sum_jacobCoupLin = sum_jacobCoupLin + mass_struct[i_link] * jacobianLinearManip_struct[:,:,i_link] 
        
    
    jacobianLinear_coupling = sum_jacobCoupLin


    return jacobianLinear_coupling