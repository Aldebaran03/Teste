def inertiaTensorInertial_computing(inertialRB_link,inertiaTensor_struct,n_link,n_arm): 
    
    import numpy as np    
    
    inertiaTensor_inertial = np.zeros((3,3,n_link.max(),n_arm+1))
    ## base 
    inertiaTensor_inertial[:,:,0,0] = np.matmul(np.matmul((inertialRB_link[0:3,0:3,0,0]), inertiaTensor_struct[:,:,0,0]), np.transpose(inertialRB_link[0:3,0:3,0,0]))
    
    
    ## manipulator
    for i_arm in range(n_arm):
        
        for i_link in range(n_link[i_arm]):
    
           inertiaTensor_inertial[:,:,i_link,i_arm+1] = np.matmul(np.matmul((inertialRB_link[0:3,0:3,i_link,i_arm+1]), inertiaTensor_struct[:,:,i_link,i_arm+1]), np.transpose(inertialRB_link[0:3,0:3,i_link,i_arm+1]))  
           
        
    return inertiaTensor_inertial 