def SMnA_levelZero(i_it,linAng_EE_setpoint,linAng_EE_trj): 
    
    import numpy as np
    
    from initialize_simulation import initialize_simulation
    from initialize_model import initialize_model
    from extendedTrajectory_get import extendedTrajectory_get
    from controlLoop_spaceManipulator import controlLoop_spaceManipulator
    from derivative_comput import derivative_comput
    from robotMomentum_build import robotMomentum_build
    
    ## DATA ACQUISITION
    (n_arm,n_link,inertiaTensor_struct,mass_struct,J2CM_linkLength,CM2J_linkLength,joint1_angle,b_0,basePos_init,baseAngle_init,
    jointAngle_init,jointDeriv_init,Tati,t_sm,n_itr,flgDisp_struct,flgControl_struct,torque_sat,fixedRB_jointRot_1, timeInit_strg,
    timeDurat_strg,timeRise_strg, amplitude_strg,flg_internalTask,controlledVar_TS, Kp, Kd,joint_mission) = initialize_simulation(i_it) 
    
    ## INITIALIZATION
    base_telemetry,joint_telemetry,joint_telemetry_vel,joint_telemetry_accel,linAng_EE_strg,CMPos_inert_strg = initialize_model(
            jointAngle_init,jointDeriv_init,baseAngle_init,basePos_init,J2CM_linkLength,CM2J_linkLength,mass_struct,fixedRB_jointRot_1,
            b_0,Tati,n_link,n_arm,n_itr) 

    ## REFERENCE TRAJECTORY

    # EXTENDED TRAJECTORY (X-Y task)
    (trajectRefPos_JS,trajectRefAccel_JS,linTrajectRefPos_TS,angTrajectRefPos_TS,linTrajectRefVel_TS,angTrajectRefVel_TS,linTrajectRefAccel_TS,
     angTrajectRefAccel_TS,n_itr) = extendedTrajectory_get(
             joint_telemetry[:,:,1],linAng_EE_strg[:,:,1],linAng_EE_setpoint,linAng_EE_trj,n_link,n_arm,t_sm,Tati,n_itr,flg_internalTask,i_it,
             flgControl_struct)  
    
    
    # EXTERNAL FORCES
    
    # force
    linMomentum_sys,force_apply,t_vec_m = robotMomentum_build(Tati,t_sm,amplitude_strg[0],timeInit_strg[0],timeRise_strg[0],timeDurat_strg[0]) 
    
    # torque
    angMomentum_sys,force_apply,t_vec_m = robotMomentum_build(Tati,t_sm,amplitude_strg[1],timeInit_strg[1],timeRise_strg[1],timeDurat_strg[1]) 
    
    robot_momentum = np.zeros((6,len(t_vec_m)))
    robot_momentum[0:3,:] = linMomentum_sys
    robot_momentum[3:6,:] = angMomentum_sys
    
    
    
    ## CLOSED-LOOP INTERNAL DYNAMICS

    (jointPosInert_strg,cond_data_strg,CMPos_inert_strg,linAng_EE_strg,linAng_EE_chain_strg,base_telemetry_strg,joint_telemetry_strg,
     joint_telemetry_vel_strg,joint_telemetry_accel_strg,controlSignal_torque_strg,error_telemetry_strg,error_telemetry_diff_strg,linVel_joint_strg,
     linVel_link_strg,angVel_joint_strg,generalized_jacobian_strg,jacob_kinematError_strg,angVel_EE_diff,error_task_strg) = controlLoop_spaceManipulator(
                         controlledVar_TS,robot_momentum,linTrajectRefPos_TS,angTrajectRefPos_TS,linTrajectRefVel_TS,
                         angTrajectRefVel_TS,linTrajectRefAccel_TS,angTrajectRefAccel_TS,trajectRefPos_JS,trajectRefAccel_JS,
                         n_link,torque_sat,inertiaTensor_struct,mass_struct,Kp,Kd,Tati,n_itr,J2CM_linkLength,CM2J_linkLength,
                         flgControl_struct,fixedRB_jointRot_1,b_0,base_telemetry,joint_telemetry,joint_telemetry_vel,joint_telemetry_accel,
                         linAng_EE_strg,CMPos_inert_strg,n_arm,joint_mission) 
    
    # L-0 ANALYSIS
    
    # CSL computing (control smooothness loss)
    normL2_sum = 0
    for i_arm in range(n_arm): 
        for i_link in range(n_link[i_arm]): 
                
            control_signal_link = controlSignal_torque_strg[i_link,i_arm,:] 
            
            derivative_control_link = derivative_comput(control_signal_link,Tati) 

            normL2_sum = normL2_sum + max(derivative_control_link)**2 
        
    
    CSL_value = np.sqrt(normL2_sum / (sum(n_link))) 
    
    
    return (CSL_value,trajectRefPos_JS,trajectRefAccel_JS,linTrajectRefPos_TS,angTrajectRefPos_TS,linTrajectRefAccel_TS,angTrajectRefAccel_TS,
            jointPosInert_strg,cond_data_strg,CMPos_inert_strg,linAng_EE_strg,linAng_EE_chain_strg,base_telemetry_strg,joint_telemetry_strg,
            joint_telemetry_vel_strg,joint_telemetry_accel_strg,controlSignal_torque_strg,error_telemetry_strg,error_telemetry_diff_strg,linVel_joint_strg,
            linVel_link_strg,angVel_joint_strg,flgDisp_struct,t_sm,n_itr,n_link,flgControl_struct,n_arm,generalized_jacobian_strg,jacob_kinematError_strg,
            robot_momentum,angVel_EE_diff,error_task_strg)