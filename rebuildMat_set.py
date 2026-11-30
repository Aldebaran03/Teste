def rebuildMat_set(n_link,n_arm,joint_telemetry_lexic,joint_telemetry_lexic_vel,joint_telemetry_lexic_accel,
                   linAng_EE_lexic,error_telemetry_lexic,error_telemetry_diff_lexic,controlSignal_torque_lexic,
                   flg_c_controlStruct,jointRef_fromTask_pos_lexic,jointRef_fromTask_vel_lexic,error_task_lexic,flg_c_detumbling): 
    
    import numpy as np
    from rebuild_matData import rebuild_matData
    
    ## process variables
    
    # joint space
    
    joint_telemetry = rebuild_matData(joint_telemetry_lexic,n_link,n_arm) 
    joint_telemetry_vel = rebuild_matData(joint_telemetry_lexic_vel,n_link,n_arm) 
    joint_telemetry_accel = rebuild_matData(joint_telemetry_lexic_accel,n_link,n_arm) 
     
    
    if(np.size(jointRef_fromTask_pos_lexic) > 0):
        jointRef_fromTask_pos = rebuild_matData(jointRef_fromTask_pos_lexic,n_link,n_arm) 
        jointRef_fromTask_vel = rebuild_matData(jointRef_fromTask_vel_lexic,n_link,n_arm) 
        
    else:
        jointRef_fromTask_pos = []; jointRef_fromTask_vel = []
    
    controlSignal_torque = rebuild_matData(controlSignal_torque_lexic,n_link,n_arm) 
    
    # task space
    linAng_EE = rebuild_matData(linAng_EE_lexic, 6*np.ones(n_arm,dtype=int),n_arm) 
    
    
    if(flg_c_controlStruct == 1): # task space
        n_data =  6*np.ones(n_arm,dtype=int)
    else:
        n_data = n_link
    
    error_telemetry = rebuild_matData(error_telemetry_lexic,n_data,n_arm); 
    error_telemetry_diff = rebuild_matData(error_telemetry_diff_lexic,n_data,n_arm); 
    
    if flg_c_controlStruct == 2 and flg_c_detumbling == 1:
        error_task = rebuild_matData(error_task_lexic,6*np.ones(n_arm,dtype=int),n_arm); 
    else:
        error_task = rebuild_matData(error_task_lexic,n_data,n_arm); 
        

    return (joint_telemetry,joint_telemetry_vel,joint_telemetry_accel,error_telemetry,
            error_telemetry_diff,linAng_EE,controlSignal_torque,jointRef_fromTask_pos,
            jointRef_fromTask_vel,error_task)