def openLoop_torqueInput(): 
    
    import numpy as np    

    n_link = np.array([4,4])
    torqueJoint_OL = np.zeros(n_link.max(),np.shape(n_link)[0])

    # joint torque input in open-loop condition
    # 
    # arm 1
    
    torqueJoint_OL[:,0] = [0,0,0,0] # N.m
    
    # arm 2
    torqueJoint_OL[:,1] = [1,0,0,0] # N.m
    
    ## 
    
    return torqueJoint_OL
