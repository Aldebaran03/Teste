def jacobianAngular_build(jointAxis_struct,n_link):
    
    import numpy as np

    ## PRE-ALLOCATION
    jacobianAngular_struct = np.zeros((3,n_link,n_link)); 
    
    ## 
    
    for i_jacobAng_struct in range(n_link): 
       
        jacobianAngular_matrix = jointAxis_struct[:,0].reshape(-1,1)
       
        ## local jacobian
        for i_jacobAng in range(1,i_jacobAng_struct+1): 
            
            
               jacobianAngular_matrix = np.hstack((jacobianAngular_matrix,jointAxis_struct[:,i_jacobAng].reshape(-1,1))) 
            
        jacobianAngular_matrix = np.hstack((jacobianAngular_matrix, np.zeros((3,n_link - (i_jacobAng_struct+1)))))
        
        jacobianAngular_struct[:,:,i_jacobAng_struct] = jacobianAngular_matrix.copy()
    
    
    return jacobianAngular_struct
    
