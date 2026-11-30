def error_controlLoop(i_closedLoop,linAngTrajectRefPos_TS,linAngTrajectRefVel_TS,linAng_EE,linAng_EE_ant,trajectRefPos_JS,
                      trajectRefAccel_JS,joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,error_telemetry_ant,Tati,linAngTrajectRefAccel_TS,
                      generalized_jacobian,flg_c_controlSpace,n_link,n_arm,jointRef_fromTask_pos_ant,jointRef_fromTask_vel_ant,jacobTask_base,H0_inv, 
                      robot_momentum, controlledVar_TS,flg_c_detumbling,joint_mission): 
    
    import numpy as np
    
    from lexicOrder_set import lexicOrder_set
    from effectiveGJM_comput import effectiveGJM_comput
    from detumbling_solve import detumbling_solve
    from controlError_onlineComput import controlError_onlineComput
    
    
    
    # LEXIC. ORDERING
    
    
    (error_telemetry_ant_lexic,joint_telemetry_lexic,joint_telemetry_ant_lexic,joint_telemetry_vel_lexic,linAng_EE_lexic,linAng_EE_ant_lexic,
     jointTrajectRefPos_JS_lexic,jointTrajectRefAccel_JS_lexic,taskTrajectRefPos_TS_lexic,taskTrajectRefVel_TS_lexic,taskTrajectRefAccel_TS_lexic,
     jointRef_fromTask_pos_ant_lexic,jointRef_fromTask_vel_ant_lexic) = lexicOrder_set(linAngTrajectRefPos_TS,linAngTrajectRefVel_TS,linAngTrajectRefAccel_TS,
                                                                                      trajectRefPos_JS,trajectRefAccel_JS,n_link,n_arm,joint_telemetry,
                                                                                      joint_telemetry_ant,joint_telemetry_vel,error_telemetry_ant,linAng_EE,linAng_EE_ant,
                                                                                      flg_c_controlSpace,jointRef_fromTask_pos_ant,jointRef_fromTask_vel_ant); 
    
    # 

    # definition of reference joint telemetry
    
    if(flg_c_controlSpace == 1): # task space (direct)
            
        controlled_var = linAng_EE_lexic
        controlled_var_ant = linAng_EE_ant_lexic
    
        controlled_var_vel = (controlled_var - controlled_var_ant) / Tati
    
        trajectRef_SM_lexic = taskTrajectRefPos_TS_lexic
        trajectRefAccel_SM_lexic = taskTrajectRefAccel_TS_lexic
        
        jointRef_fromTask_vel_lexic = []; jointRef_fromTask_pos_lexic = []
        
        
    else:
        
        if(flg_c_controlSpace == 2): # task space (indirect)
            
            
            if flg_c_detumbling == 0:
                
                # POSITION TASK
                
                # get non-singular E-GJM axis
                generalized_jacobian_eff, taskTrajectRefVel_TS_lexic_eff = effectiveGJM_comput(controlledVar_TS, generalized_jacobian, taskTrajectRefVel_TS_lexic)        
                
                jointRef_fromTask_vel_lexic = np.matmul(np.linalg.pinv(generalized_jacobian_eff),taskTrajectRefVel_TS_lexic_eff)
                
            else:
                
                # VELOCITY TASK (DETUMBLING)
            
                jointRef_fromTask_vel_lexic = (
                                            detumbling_solve(controlledVar_TS, generalized_jacobian,jacobTask_base, 
                                                             H0_inv, robot_momentum, joint_telemetry_lexic,joint_mission))
                
            # higher derivatives
            
            jointRef_fromTask_pos_lexic = jointRef_fromTask_pos_ant_lexic + jointRef_fromTask_vel_lexic * Tati
            jointRef_fromTask_accel_lexic = (jointRef_fromTask_vel_lexic - jointRef_fromTask_vel_ant_lexic) / Tati
            
            jointRef_fromTask_pos_lexic = jointRef_fromTask_pos_ant_lexic + jointRef_fromTask_vel_lexic * Tati
            
            
            # system variables
            controlled_var = joint_telemetry_lexic.copy()
            controlled_var_ant = joint_telemetry_ant_lexic.copy()
            controlled_var_vel = joint_telemetry_vel_lexic.copy()
            
            trajectRef_SM_lexic = jointRef_fromTask_pos_lexic.copy()
            trajectRefAccel_SM_lexic = jointRef_fromTask_accel_lexic.copy()
            
            
            
        else: # joint setpoint trajectory (from joint) 
    
            controlled_var = joint_telemetry_lexic # controlled variable by default
            controlled_var_ant = joint_telemetry_ant_lexic
            controlled_var_vel = joint_telemetry_vel_lexic
                
            
            trajectRef_SM_lexic = jointTrajectRefPos_JS_lexic
            trajectRefAccel_SM_lexic = jointTrajectRefAccel_JS_lexic  
            
            jointRef_fromTask_vel_lexic = []; jointRef_fromTask_pos_lexic = []
           
            
    # telemetry error
    error_telemetry_lexic = trajectRef_SM_lexic - controlled_var
    
    # telemetry error derivatives
    error_telemetry_diff_lexic = (1/Tati)*(error_telemetry_lexic - error_telemetry_ant_lexic) 
   
    
    # compute error RMS (display purposes)
    rms_error,error_task = controlError_onlineComput(flg_c_controlSpace, error_telemetry_lexic,
                                          linAng_EE_lexic,linAng_EE_ant_lexic,Tati,flg_c_detumbling, 
                                          controlledVar_TS,n_link,n_arm)
    
    return (controlled_var,controlled_var_ant,controlled_var_vel,joint_telemetry_lexic,joint_telemetry_ant_lexic,joint_telemetry_vel_lexic,
            linAng_EE_lexic,linAng_EE_ant_lexic,error_telemetry_lexic,error_telemetry_diff_lexic,trajectRefAccel_SM_lexic,jointRef_fromTask_pos_lexic,
            jointRef_fromTask_vel_lexic, rms_error,error_task)
    