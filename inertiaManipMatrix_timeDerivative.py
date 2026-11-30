def inertiaManipMatrix_timeDerivative(mass_struct,n_link,n_arm,jacobianAngularManip_struct,inertiaTensor_inertial,jacobianLinearManip_struct,jacobianAngularManip_struct_dt,inertiaTensor_inertial_dt,jacobianLinearManip_struct_dt): 
    
    import numpy as np
    
    # MANIPULATOR MATRIX
    Hm_inertManip_dt = np.zeros((n_link.max(),n_link.max(),n_arm))
    
    
    for i_arm in range(n_arm):
        count_loc = np.zeros((n_link.max(),n_link.max()))
        
        for i_link in range(n_link[i_arm]):
            
            
            # angular
            count_loc += np.matmul(np.transpose(jacobianAngularManip_struct_dt[:,:,i_link,i_arm]),np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],jacobianAngularManip_struct[:,:,i_link,i_arm]))
            count_loc += np.matmul(np.transpose(jacobianAngularManip_struct[:,:,i_link,i_arm]),np.matmul(inertiaTensor_inertial_dt[:,:,i_link,i_arm+1],jacobianAngularManip_struct[:,:,i_link,i_arm]))
            count_loc += np.matmul(np.transpose(jacobianAngularManip_struct[:,:,i_link,i_arm]),np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],jacobianAngularManip_struct_dt[:,:,i_link,i_arm]))

            # linear
            count_loc += mass_struct[i_link,i_arm+1] * np.matmul(np.transpose(jacobianLinearManip_struct_dt[:,:,i_link,i_arm]),jacobianLinearManip_struct[:,:,i_link,i_arm])
            count_loc += mass_struct[i_link,i_arm+1] * np.matmul(np.transpose(jacobianLinearManip_struct[:,:,i_link,i_arm]),jacobianLinearManip_struct_dt[:,:,i_link,i_arm])
    
        Hm_inertManip_dt[:,:,i_arm] = count_loc
    
    return Hm_inertManip_dt