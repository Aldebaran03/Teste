def controlLaw_jointSpace(H_genInert_dt,controlled_var,controlled_var_ant,controlled_var_vel,generalized_jacobian_ant,
                          i_closedLoop,Kp,Kd,H_genInert,trajectRefAccel_SM_lexic,error_telemetry_lexic,error_telemetry_diff_lexic,
                          n_link,torque_sat,flgControl_struct,generalized_jacobian,Tati,H_genInert_coriollis,H_genInert_coriollis_tc, 
                          momentum_coriollis, momentum_coriollis_tc,controlledVar_TS,n_arm):
    
    import numpy as np        
    from openLoop_torqueInput import openLoop_torqueInput
    from lexicOrder_data import lexicOrder_data 
    from saturate_data import saturate_data
    from controlledVarTS_get import controlledVarTS_get
    from dynMat_TS_compute import dynMat_TS_compute
    from effectiveGJM_comput import effectiveGJM_comput


    # UNPACKING
    flg_c_controlLoop = flgControl_struct[3] 
    flg_c_actSat = flgControl_struct[0]
    flg_c_controlTopology = flgControl_struct[1]
    
    axis_robot = [0,1,5]
    
    '''
    if i_closedLoop > 300:
        if i_closedLoop < 650:
            Kp = Kp + 1250 * (i_closedLoop - 300)
        else:
            Kp = Kp + 1250 * (650 - 300) + 1250 * (i_closedLoop - 650)
    '''
    
    
    if(flg_c_controlLoop == 1): # closed-loop control enabled

        if(i_closedLoop < 2):
            error_telemetry_diff_lexic = 0
            generalized_jacobian_diff = np.zeros((np.shape(generalized_jacobian)))
        else:
            
            generalized_jacobian_diff = (1/Tati) * (generalized_jacobian - generalized_jacobian_ant)
            
        
        
        ## control signal
        
        if(flg_c_controlTopology == 1): # computed torque
             control_signal_lexic = trajectRefAccel_SM_lexic + (Kd*error_telemetry_diff_lexic + Kp*error_telemetry_lexic) 
            
          
        if(flg_c_controlTopology == 2): # PD
            control_signal_lexic = Kd*error_telemetry_diff_lexic + Kp*error_telemetry_lexic
                
          ## joint torque  
    
        if(flgControl_struct[2] == 1): # task space
             
             (generalized_jacobian_red,generalized_jacobian_diff_red,control_signal_lexic_red,controlled_var_vel_red,
              error_telemetry_lexic_red) = (controlledVarTS_get(controlledVar_TS,generalized_jacobian,generalized_jacobian_diff,
                                                                control_signal_lexic,controlled_var_vel,error_telemetry_lexic))
                                                    
            
             generalized_jacobian_red_inv = np.linalg.pinv(generalized_jacobian_red)
             generalized_jacobian_inv = np.linalg.pinv(generalized_jacobian)
             
            
             # dynamic matrices
             H_genInert_plant, C_nonInert_plant = (dynMat_TS_compute(
                     H_genInert, H_genInert_dt,generalized_jacobian_inv,generalized_jacobian_diff))
    
             H_genInert_control, C_nonInert_control = (dynMat_TS_compute(
                     H_genInert, H_genInert_dt,generalized_jacobian_red_inv,generalized_jacobian_diff_red))
             
             jacob_singAnalysis = generalized_jacobian_red.copy()
             
             controlled_var_vel_control = controlled_var_vel_red.copy()
             control_signal_lexic_control = control_signal_lexic_red.copy()
            
            
             
        else:
            
             H_genInert_plant = H_genInert.copy() # joint space
             C_nonInert_plant = H_genInert_dt.copy()
             
             H_genInert_control = H_genInert_plant.copy()
             C_nonInert_control = C_nonInert_plant.copy()
             
             controlled_var_vel_control = controlled_var_vel.copy()
             control_signal_lexic_control = control_signal_lexic.copy()
             
             if flgControl_struct[2] == 3: # joint space
                 
                 jacob_singAnalysis = []
                 for i_arm in range(n_arm):
                     for i_axis in range(len(axis_robot)):
                         jacob_singAnalysis.append(generalized_jacobian[axis_robot[i_axis] + (i_arm*6),:])
                
                 jacob_singAnalysis = np.array(jacob_singAnalysis)
             
             else: # indirect task space
                 
                # get non-singular E-GJM axis
                jacob_singAnalysis, null_ = effectiveGJM_comput(controlledVar_TS, generalized_jacobian, [])            
                    
                
        # control law
        
        controlSignal_torque_lexic = np.matmul(H_genInert_control,control_signal_lexic_control) + (
                np.matmul(C_nonInert_control, (controlled_var_vel_control)) - (1/2)* H_genInert_coriollis - (1/2) * momentum_coriollis)
        
    else:
        
        controlSignal_torque = openLoop_torqueInput() # open-loop torque input
        
        if(flgControl_struct[3] == 1): # task space
            n_data = [3,3]
        else:
            n_data = n_link 
        
        
        controlSignal_torque_lexic = lexicOrder_data(controlSignal_torque,n_data,2) # lexicographical ordering 



    # # actuator saturation
    
    if(flg_c_actSat):
       controlSignal_torque_lexic = saturate_data(controlSignal_torque_lexic,sum(n_link),torque_sat)
    


    return controlSignal_torque_lexic,H_genInert_plant,C_nonInert_plant,generalized_jacobian_diff,jacob_singAnalysis

      

  


    
