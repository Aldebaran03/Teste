def lexicOrder_set(linAngTrajectRefPos_TS,linAngTrajectRefVel_TS,linAngTrajectRefAccel_TS,trajectRefPos_JS,trajectRefAccel_JS,n_link,n_arm,joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,error_telemetry_ant,linAng_EE,linAng_EE_ant,flg_c_controlStruct,jointRef_fromTask_pos_ant,jointRef_fromTask_vel_ant):
    
    import numpy as np
    
    from lexicOrder_data import lexicOrder_data
    
    ## process variables
    
    
    
    # joint space
    
    
    joint_telemetry_lexic = lexicOrder_data(joint_telemetry,n_link,n_arm)
    joint_telemetry_ant_lexic = lexicOrder_data(joint_telemetry_ant,n_link,n_arm) 
    joint_telemetry_vel_lexic = lexicOrder_data(joint_telemetry_vel,n_link,n_arm)
    
    if(np.size(jointRef_fromTask_pos_ant) > 0):
        jointRef_fromTask_pos_ant_lexic = lexicOrder_data(jointRef_fromTask_pos_ant,n_link,n_arm) 
        jointRef_fromTask_vel_ant_lexic = lexicOrder_data(jointRef_fromTask_vel_ant,n_link,n_arm) 
    else: 
       jointRef_fromTask_pos_ant_lexic = []; jointRef_fromTask_vel_ant_lexic = []
    
    jointTrajectRefPos_JS_lexic = lexicOrder_data(np.transpose(trajectRefPos_JS),n_link,n_arm)
    jointTrajectRefAccel_JS_lexic = lexicOrder_data(np.transpose(trajectRefAccel_JS),n_link,n_arm)
    
    taskTrajectRefPos_TS_lexic = lexicOrder_data(np.transpose(linAngTrajectRefPos_TS),6*np.ones(n_arm,dtype=int),n_arm)
    taskTrajectRefVel_TS_lexic = lexicOrder_data(np.transpose(linAngTrajectRefVel_TS),6*np.ones(n_arm,dtype=int),n_arm)
    taskTrajectRefAccel_TS_lexic = lexicOrder_data(np.transpose(linAngTrajectRefAccel_TS),6*np.ones(n_arm,dtype=int),n_arm)
    
    
    # task space
    
    linAng_EE_lexic = lexicOrder_data(linAng_EE,6*np.ones(n_arm,dtype=int),n_arm)
    linAng_EE_ant_lexic = lexicOrder_data(linAng_EE_ant,6*np.ones(n_arm,dtype=int),n_arm)
    
    
    if(flg_c_controlStruct == 1): # task space
        n_data = 6*np.ones(n_arm,dtype=int)
    else:
        n_data = n_link 
    
    
    
    error_telemetry_ant_lexic = lexicOrder_data(error_telemetry_ant,n_data,n_arm)


    return error_telemetry_ant_lexic,joint_telemetry_lexic,joint_telemetry_ant_lexic,joint_telemetry_vel_lexic,linAng_EE_lexic,linAng_EE_ant_lexic,jointTrajectRefPos_JS_lexic,jointTrajectRefAccel_JS_lexic,taskTrajectRefPos_TS_lexic,taskTrajectRefVel_TS_lexic,taskTrajectRefAccel_TS_lexic,jointRef_fromTask_pos_ant_lexic,jointRef_fromTask_vel_ant_lexic