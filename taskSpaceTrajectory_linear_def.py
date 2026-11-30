def taskSpaceTrajectory_linear_def(linPos_init,linPos_final,n_arm): 
    
    import numpy as np
        
    # parametrization of desired task trajectory [linear velocity]
    
    linPos_i = np.zeros((np.shape(linPos_init)[0],n_arm)); linPos_f = np.zeros((np.shape(linPos_init)[0],n_arm))
    linVel_i = np.zeros((3,n_arm)); linVel_f = np.zeros((3,n_arm))
    linAccel_i = np.zeros((3,n_arm)); linAccel_f = np.zeros((3,n_arm))
    
    
    
    
    ## MANUAL ENTRIES
    
    final_time = 80; # end time of trajectory (percentual over simulation time) 
    
    # type: 5-order polynomial
    
    
    # position [m]
    
    # arm-1
    linPos_i[:,0] = np.hstack((linPos_init[0:2,0], 0))
    linPos_f[:,0] = np.hstack((linPos_final[0:2,0], 0))

    # arm-2
    linPos_i[:,1] = np.hstack((linPos_init[0:2,1],0))  
    linPos_f[:,1] = np.hstack((linPos_final[0:2,1],0)) 
    
    # arm-3
    #linPos_i[:,2] = np.hstack((linPos_init[0:2,2],0))  
    #linPos_f[:,2] = np.hstack((linPos_final[0:2,2],0)) 
    
    # arm-4
    #linPos_i[:,3] = np.hstack((linPos_init[0:2,3],0))  
    #linPos_f[:,3] = np.hstack((linPos_final[0:2,3],0)) 
        
    

    # velocity [m/s]
    
    # arm-1
    linVel_i[:,0] = [0,0,0] 
    linVel_f[:,0] = [0,0,0]

    # arm-2
    linVel_i[:,1] = [0,0,0] 
    linVel_f[:,1] = [0,0,0]

    # arm-3
    #linVel_i[:,2] = [0,0,0] 
    #linVel_f[:,2] = [0,0,0]

    # arm-4
    #linVel_i[:,3] = [0,0,0] 
    #linVel_f[:,3] = [0,0,0]
 
    # acceleration [m/s2]
    
    # arm-1
    linAccel_i[:,0] = [0,0,0] 
    linAccel_f[:,0] = [0,0,0]

    # arm-2
    linAccel_i[:,1] = [0,0,0] 
    linAccel_f[:,1] = [0,0,0]
    
    # arm-3
    #linAccel_i[:,2] = [0,0,0] 
    #linAccel_f[:,2] = [0,0,0]
    
    # arm-4
    #linAccel_i[:,3] = [0,0,0] 
    #linAccel_f[:,3] = [0,0,0]
    
    
#........................................................................................  
    

    ## DATA PACKING
    linPos_data = np.zeros((np.shape(linPos_init)[0],2,n_arm)); linVel_data = np.zeros((3,2,n_arm)); linAccel_data = np.zeros((3,2,n_arm))
    
    for i_arm in range(n_arm): 
        linPos_data[:,:,i_arm] = np.hstack((linPos_i[:,i_arm].reshape(-1,1), linPos_f[:,i_arm].reshape(-1,1))) # position
        linVel_data[:,:,i_arm] = np.hstack((linVel_i[:,i_arm].reshape(-1,1), linVel_f[:,i_arm].reshape(-1,1))) # velocity
        linAccel_data[:,:,i_arm] = np.hstack((linAccel_i[:,i_arm].reshape(-1,1),linAccel_f[:,i_arm].reshape(-1,1))) # acceleration



    return linPos_data,linVel_data,linAccel_data,final_time