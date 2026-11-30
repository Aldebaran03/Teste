def jointAxis_computing(n_link,inertialRB_joint):
        
    import numpy as np
    
    jointAxis_struct = np.zeros((3,n_link)) 
    
    for i_joint in range(n_link):
        
       jointAxis_struct[:,i_joint] = np.matmul(inertialRB_joint[0:3,0:3,i_joint], np.array([0,0,1]))
                                              
    return jointAxis_struct
                
        
    
    
    