def jointTrajectoryRef_get(pos_data,vel_data,accel_data,t_sm,Tati,t_f): 

    import numpy as np
    
    ## DATA UNPACKING
    
    pos_init = pos_data[0]; pos_final = pos_data[1] 
    vel_init = vel_data[0]; vel_final = vel_data[1]; 
    accel_init = accel_data[0]; accel_final = accel_data[1];
    
    
    # 5-ORDER POLYNOMIAL

     ## coefficient computing
    
    t_f = t_f*t_sm/100 

    a_0 = pos_init
    a_1 = vel_init
    a_2 = accel_init/2
    a_3 = (20*pos_final - 20*pos_init - (8*vel_final + 12*vel_init)*t_f - 3*(accel_init - accel_final)*t_f**2)/(2*t_f**3)
    a_4 = (30*pos_init - 30*pos_final + (14*vel_final + 16*vel_init)*t_f + (3*accel_init - 2*accel_final)*t_f**2)/(2*t_f**4)   
    a_5 = (12*pos_final - 12*pos_init - (6*vel_final + 6*vel_init)*t_f - (accel_init - accel_final)*t_f**2)/(2*t_f**5) 
   
     
    coef_vec = [a_5,a_4,a_3,a_2,a_1,a_0]


    ## trajectory assembling 

    n_itr = int(np.ceil(t_sm/Tati))
    
    t_vec = np.linspace(0,t_sm,n_itr) 
    trajectRef_joint = np.zeros(n_itr)
    
    
    for i in range(int(np.ceil(t_f/Tati))): 
    
        trajectRef_joint[i] = coef_vec[0]*(t_vec[i])**5 + coef_vec[1]*(t_vec[i])**4 + coef_vec[2]*(t_vec[i])**3 + coef_vec[3]*(t_vec[i])**2  + coef_vec[4]*(t_vec[i]) + coef_vec[5]  
    
    
    # complete steady-state
    for i in range(int(np.ceil(t_f/Tati)),n_itr): 
        trajectRef_joint[i] = trajectRef_joint[int(np.ceil(t_f/Tati))-1]   



    return trajectRef_joint    
