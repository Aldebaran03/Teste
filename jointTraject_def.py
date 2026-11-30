def jointTraject_def(initial_point,final_point,n_link,n_arm): 
    
    import numpy as np
    
    # parametrization of desired joint trajectory 
    
    theta_i = np.zeros((np.shape(initial_point)[0],n_arm)); theta_f = np.zeros((np.shape(final_point)[0],n_arm))
    dtheta_i = np.zeros((n_link.max(),n_arm)); dtheta_f = np.zeros((n_link.max(),n_arm))
    ddtheta_i = np.zeros((n_link.max(),n_arm)); ddtheta_f = np.zeros((n_link.max(),n_arm))
    
    ## MANUAL ENTRIES
    
    final_time = 80 # end time of trajectory (percentual over simulation time) 
    
    # type: 5-order polynomial
    
    
    # position [deg]
        
    # arm-1
    theta_i[:,0] = initial_point[:,0]
    theta_f[:,0] = final_point[:,0] 


    # arm-2
    theta_i[:,1] = initial_point[:,1]
    theta_f[:,1] = final_point[:,1]
    
    # arm-3
    
    #theta_i[:,2] = initial_point[:,2]
    #theta_f[:,2] = final_point[:,2]
    
    # arm-4
    #theta_i[:,3] = initial_point[:,3]
    #theta_f[:,3] = final_point[:,3]
    
    

    # velocity [deg/s]
    
    # arm-1
    dtheta_i[:,0] = [0,0,0,0] 
    dtheta_f[:,0] = [0,0,0,0] 

    # arm-2
    dtheta_i[:,1] = [0,0,0,0] 
    dtheta_f[:,1] = [0,0,0,0] 

    # arm-3
    
    #dtheta_i[:,2] = [0,0,0,0] 
    #dtheta_f[:,2] = [0,0,0,0] 

    # arm-4
    #dtheta_i[:,3] = [0,0,0,0] 
    #dtheta_f[:,3] = [0,0,0,0] 
    

    
    # acceleration [deg/s²]
    
    # arm-1
    ddtheta_i[:,0] = [0,0,0,0] 
    ddtheta_f[:,0] = [0,0,0,0] 

    # arm-2
    ddtheta_i[:,1] = [0,0,0,0] 
    ddtheta_f[:,1] = [0,0,0,0] 

    # arm-3
    
    #ddtheta_i[:,2] = [0,0,0,0] 
    #ddtheta_f[:,2] = [0,0,0,0] 

    # arm-4
    #ddtheta_i[:,3] = [0,0,0,0] 
    #ddtheta_f[:,3] = [0,0,0,0] 
    
# ..................................................................................

    ## DATA PACKING
    pos_data = np.zeros((n_link.max(),2,n_arm)); vel_data = np.zeros((n_link.max(),2,n_arm)); accel_data = np.zeros((n_link.max(),2,n_arm))
    
    for i_arm in range(n_arm):
        
        pos_data[:,:,i_arm] = np.hstack((theta_i[:,i_arm].reshape(-1,1),theta_f[:,i_arm].reshape(-1,1))) # position
        vel_data[:,:,i_arm] = np.hstack((dtheta_i[:,i_arm].reshape(-1,1),dtheta_f[:,i_arm].reshape(-1,1))) # velocity
        accel_data[:,:,i_arm] = np.hstack((ddtheta_i[:,i_arm].reshape(-1,1),ddtheta_f[:,i_arm].reshape(-1,1))) # acceleration
        
        
        
    return pos_data,vel_data,accel_data,final_time