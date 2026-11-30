def taskSpaceTrajectory_angular_def(angPos_init,angPos_final,n_arm): 
    
    import numpy as np
        
    # parametrization of desired task trajectory [linear velocity]
    
    angPos_i = np.zeros((np.shape(angPos_init)[0],n_arm)); angPos_f = np.zeros((np.shape(angPos_init)[0],n_arm))
    angVel_i = np.zeros((3,n_arm)); angVel_f = np.zeros((3,n_arm))
    angAccel_i = np.zeros((3,n_arm)); angAccel_f = np.zeros((3,n_arm))
    
    
    
    
    ## MANUAL ENTRIES
    
    final_time = 80; # end time of trajectory (percentual over simulation time) 
    
    # type: 5-order polynomial
    
    
    # position [m]
    
    # arm-1
    angPos_i[:,0] = np.hstack((np.zeros(2),angPos_init[2,0]))
    angPos_f[:,0] = np.hstack((np.zeros(2),angPos_final[2,0]))

    # arm-2
    angPos_i[:,1] = np.hstack((np.zeros(2),angPos_init[2,1]))  
    angPos_f[:,1] = np.hstack((np.zeros(2),angPos_final[2,1])) 

    # arm-3
    #angPos_i[:,2] = np.hstack((np.zeros(2),angPos_init[2,2]))  
    #angPos_f[:,2] = np.hstack((np.zeros(2),angPos_final[2,2])) 

    # arm-4
    #angPos_i[:,3] = np.hstack((np.zeros(2),angPos_init[2,3]))  
    #angPos_f[:,3] = np.hstack((np.zeros(2),angPos_final[2,3])) 

    

    # velocity [m/s]
    
    # arm-1
    angVel_i[:,0] = [0,0,0] 
    angVel_f[:,0] = [0,0,0]

    # arm-2
    angVel_i[:,1] = [0,0,0] 
    angVel_f[:,1] = [0,0,0]
    
    # arm-3
    #angVel_i[:,2] = [0,0,0] 
    #angVel_f[:,2] = [0,0,0]
    
    # arm-4
    #angVel_i[:,3] = [0,0,0] 
    #angVel_f[:,3] = [0,0,0]
    

    
    # acceleration [m/s2]
    
    # arm-1
    angAccel_i[:,0] = [0,0,0] 
    angAccel_f[:,0] = [0,0,0]

    # arm-2
    angAccel_i[:,1] = [0,0,0] 
    angAccel_f[:,1] = [0,0,0]
    
    # arm-3
    #angAccel_i[:,2] = [0,0,0] 
    #angAccel_f[:,2] = [0,0,0]
    
    # arm-4
    #angAccel_i[:,3] = [0,0,0] 
    #angAccel_f[:,3] = [0,0,0]
    

#........................................................................................  
    

    ## DATA PACKING
    angPos_data = np.zeros((np.shape(angPos_init)[0],2,n_arm)); angVel_data = np.zeros((3,2,n_arm)); angAccel_data = np.zeros((3,2,n_arm))
    
    for i_arm in range(n_arm): 
        angPos_data[:,:,i_arm] = np.hstack((angPos_i[:,i_arm].reshape(-1,1), angPos_f[:,i_arm].reshape(-1,1))) # position
        angVel_data[:,:,i_arm] = np.hstack((angVel_i[:,i_arm].reshape(-1,1), angVel_f[:,i_arm].reshape(-1,1))) # velocity
        angAccel_data[:,:,i_arm] = np.hstack((angAccel_i[:,i_arm].reshape(-1,1),angAccel_f[:,i_arm].reshape(-1,1))) # acceleration



    return angPos_data,angVel_data,angAccel_data,final_time