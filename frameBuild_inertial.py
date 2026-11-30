def frameBuild_inertial(n_link,fixedRB_joint,fixedRB_link,inertialRB_joint,inertialRB_link):
    
    import numpy as np
    
    ## joint 
    
    for i_joint in range(1,n_link+1): 
        inertialRB_joint[:,:,i_joint] = np.matmul(inertialRB_joint[:,:,i_joint-1], fixedRB_joint[:,:,i_joint])
        
    
    ## link
    
    for i_link in range(n_link):
        inertialRB_link[:,:,i_link] = np.matmul(inertialRB_joint[:,:,i_link], fixedRB_link[:,:,i_link])
        
        
    return inertialRB_joint,inertialRB_link