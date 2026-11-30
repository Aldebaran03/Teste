def pos_processing(error_telemetry_strg,error_telemetry_diff_strg,n_arm,n_link,flgControl_struct,
                   controlSignal_torque_strg,jacob_kinematError_strg,controlledVar_TS,error_task_strg): 

    import numpy as np
    from maxStruct_comput import maxStruct_comput    
    

## ANALYSIS
 # (cv: controlled variable)
    errorL2_cv = []; overallcv_L2_perArm = np.zeros(n_arm) 
    for i_arm in range(n_arm): 
        errorL2_cv_perArm = []
        for i_joint in range(len(error_task_strg[:,i_arm,0])): 
            
            if controlledVar_TS[i_joint,i_arm] == 1 or flgControl_struct[2] == 3:
                err_loc = np.sqrt(sum(error_task_strg[i_joint,i_arm,:]**2) / np.size(error_task_strg,2))
                errorL2_cv_perArm.append(err_loc)  
        
        if len(errorL2_cv_perArm) > 0:
            
            errorL2_cv.append(errorL2_cv_perArm)
        
            overallcv_L2_perArm[i_arm] = np.sqrt(sum(np.array(errorL2_cv_perArm)**2) / np.size(np.array(errorL2_cv),0)) 

    
    overallcv_L2 = np.sqrt(sum(overallcv_L2_perArm**2) / len(overallcv_L2_perArm))
    
    
    # jacobian kinematic consistency
    kjc_perAxis = np.zeros((3,n_arm)); kjc_perArm = np.zeros(n_arm)
    
    for i_arm in range(n_arm):
        for i_axis in range(3): 
            
            kjc_perAxis[i_axis,i_arm] = np.sqrt(sum(jacob_kinematError_strg[i_axis,i_arm,:] ** 2) / np.size(jacob_kinematError_strg,2))
        
        kjc_perArm[i_arm] = np.sqrt(sum(kjc_perAxis[:,i_arm]**2) / np.size(kjc_perAxis,0))
    
    kjc_overall = np.sqrt(sum(kjc_perArm ** 2) / len(kjc_perArm))
    
    # inversion number
    
    
    '''
    cond_deriv = np.zeros((len(cond_data_it[:,0]),len(cond_data_it[0,:]))) 
    
    for i_deriv in range(3,len(cond_data_it[:,0])-1): 
    
        cond_deriv[i_deriv,:] = cond_data_it[i_deriv,:] - cond_data_it[i_deriv-1,:] 
   '''     
    

    #for i_deriv in range(3,len(cond_data_it[:,0]) - 1): 
     #   cond_deriv[i_deriv,:] = cond_data_it[i_deriv,]


    # controller feasibility
    
    
    # derivative
    
    controlSignalDeriv_torque_strg = np.zeros((n_link.max(),n_arm,len(controlSignal_torque_strg[0,0,:])))
    for i_arm in range(n_arm): 
       
        for i_joint in range(n_link[i_arm]): 
            
            for i_data in range(1,len(controlSignal_torque_strg[0,0,:])): 
                
              controlSignalDeriv_torque_strg[i_joint,i_arm,i_data] = controlSignal_torque_strg[i_joint,i_arm,i_data] - controlSignal_torque_strg[i_joint,i_arm,i_data-1] 
                


    # max values
    max_control = maxStruct_comput(controlSignal_torque_strg,n_arm,n_link); 
    max_control_deriv = maxStruct_comput(controlSignalDeriv_torque_strg,n_arm,n_link); 

    
    return errorL2_cv,overallcv_L2_perArm,overallcv_L2,max_control,max_control_deriv, kjc_perAxis, kjc_perArm, kjc_overall