def block_controlLoop(controlledVar_TS,robot_momentum,generalized_jacobian_ant,i_closedLoop,linAngTrajectRefPos_TS,linAngTrajectRefVel_TS,linAng_EE,
                      linAng_EE_ant,linAngTrajectRefAccel_TS,trajectRefPos_JS,trajectRefAccel_JS,joint_telemetry,joint_telemetry_ant,error_telemetry_ant,
                      Tati,inertiaTensor_struct,mass_struct,torque_sat,J2CM_linkLength,CM2J_linkLength,base_angle,base_angle_ant,base_pos,base_pos_ant,
                      Kp,Kd,n_link,flgControl_struct,fixedRB_jointRot_1,b_0,n_arm,jointPosInert_ant,linkPosInert_ant,joint_telemetry_vel,x0_dq,
                      jointRef_fromTask_pos_ant,jointRef_fromTask_vel_ant,linAng_EE_chain_ant,joint_mission): 
    
    import numpy as np
    
    from dynamicMatrices_build import dynamicMatrices_build
    from linkVelocity_computing import linkVelocity_computing
    from error_controlLoop import error_controlLoop
    from controlLaw_jointSpace import controlLaw_jointSpace
    from rebuildMat_set import rebuildMat_set
    from effectiveTS_compute import effectiveTS_compute
    
    # BASE VELOCITIES
    
    base_linVel = (base_pos - base_pos_ant)/Tati
    base_angVel_v = (base_angle - base_angle_ant)/Tati
    
    eulerAngle_mat = np.array([[1,0,-np.sin(base_angle[1])],[0,np.cos(base_angle[0]), 
                                np.cos(base_angle[1]) * np.sin(base_angle[0])],[0,-np.sin(base_angle[0]), np.cos(base_angle[0]) * np.cos(base_angle[1])]])
   
    
    base_angVel = np.matmul(eulerAngle_mat,base_angVel_v) 
 
    
    ## DYNAMIC MODEL
    (inertialRB_joint,jacobTask_joint,jacobTask_base,CMPos_inert,H_genInert,H0_inertBase,H0_inv,H0m_inertiaCoupling,
     H0m_inertiaCoupling_blocks,Hm_inertManip,generalized_jacobian,jointAxis_struct,linkPosInert_wrtBase,jointPosInert_wrtBase,
     linkPosInert,jointPosInert,linAng_EE_chain,Hm_inertManip_dt,H0_inertiaBase_dt,linkPosInert_wrtBase_dt,inertiaTensor_inertial_dt,
     inertiaTensor_inertial,Hs_m,Hs_dt,H0m_inertiaCoupling_dt,H0m_inertiaCoupling_blocks_dt,H_genInert_blocks_dt,H_genInert_blocks,
     H_genInert_dt,H_genInert_dq,H_genInert_coriollis,H_genInert_coriollis_tc,baseJacobian_J0_dq,inertialRB_joint_dq,
     inertialRB_joint_dq_numeric, momentum_coriollis, momentum_coriollis_tc, kinematTransf_momentumTerm) = dynamicMatrices_build(Tati,joint_telemetry,n_link,J2CM_linkLength,
                                                                                                                                 CM2J_linkLength,base_angle,base_angle_ant,base_pos,
                                                                                                                                 base_pos_ant,inertiaTensor_struct,mass_struct,
                                                                                                                                 joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,
                                                                                                                                 fixedRB_jointRot_1,b_0,n_arm,base_linVel,base_angVel,
                                                                                                                                 jointPosInert_ant,linkPosInert_ant,x0_dq,robot_momentum)
    
    
    
    ## LINK'S VELOCITIES
    linVel_link,linVel_joint,angVel_link = linkVelocity_computing(mass_struct,base_pos,base_linVel,base_angVel,jointPosInert,
                                                                  linkPosInert,joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,
                                                                  jointAxis_struct,n_link,n_arm,Tati)
    
    
    ## TELEMETRY ERROR
    (controlled_var,controlled_var_ant,controlled_var_vel,joint_telemetry_lexic,joint_telemetry_ant_lexic,joint_telemetry_vel_lexic,
    linAng_EE_lexic,linAng_EE_ant_lexic,error_telemetry_lexic,error_telemetry_diff_lexic,trajectRefAccel_SM_lexic,
    jointRef_fromTask_pos_lexic,jointRef_fromTask_vel_lexic, rms_error, error_task) = error_controlLoop(i_closedLoop,linAngTrajectRefPos_TS,linAngTrajectRefVel_TS,linAng_EE_chain,
                                                                                                           linAng_EE_chain_ant,trajectRefPos_JS,trajectRefAccel_JS,joint_telemetry,
                                                                                                           joint_telemetry_ant,joint_telemetry_vel,error_telemetry_ant,Tati,
                                                                                                           linAngTrajectRefAccel_TS,generalized_jacobian,flgControl_struct[2],n_link,n_arm,
                                                                                                           jointRef_fromTask_pos_ant,jointRef_fromTask_vel_ant,jacobTask_base,H0_inv, 
                                                                                                           robot_momentum, controlledVar_TS,flgControl_struct[5],joint_mission) 
   
    
    ##  CONTROL LAW
    controlSignal_torque_lexic,H_genInert_c,C_nonInert_c,generalized_jacobian_diff,jacob_singAnalysis = controlLaw_jointSpace(H_genInert_dt,controlled_var,controlled_var_ant,controlled_var_vel,
                                                                                                                              generalized_jacobian_ant,i_closedLoop,Kp,Kd,H_genInert,trajectRefAccel_SM_lexic,
                                                                                                                              error_telemetry_lexic,error_telemetry_diff_lexic,n_link,torque_sat,
                                                                                                                              flgControl_struct,generalized_jacobian,Tati,H_genInert_coriollis,
                                                                                                                              H_genInert_coriollis_tc,momentum_coriollis, momentum_coriollis_tc,
                                                                                                                              controlledVar_TS,n_arm) 
    
    ## TELEMETRY UPDATE
    base_telemetry_lexic = np.hstack((base_pos, base_angle))
   
    
    # manipulator

    if(flgControl_struct[2] == 1): # task space
        
         linAng_EE_pos_lexic_accel = np.matmul(np.linalg.pinv(H_genInert_c), controlSignal_torque_lexic
                                    - np.matmul(C_nonInert_c,(linAng_EE_lexic - linAng_EE_ant_lexic)/Tati)
                                    + (1/2) * H_genInert_coriollis + (1/2) * momentum_coriollis)
        
        
         linAng_EE_pos_lexic = linAng_EE_chain.flatten('F') + ((linAng_EE_chain.flatten('F') - 
                                linAng_EE_chain_ant.flatten('F'))/Tati) * Tati + (1/2) * linAng_EE_pos_lexic_accel*Tati**2
         
               
         # domain transfer
        
         #  effective velocity, TS
         jointVel_eff = effectiveTS_compute(linAng_EE_pos_lexic,linAng_EE_chain,generalized_jacobian)
         
         joint_telemetry_pos_lexic = joint_telemetry_lexic + jointVel_eff 
         
         
         joint_telemetry_lexic_vel_pos = (joint_telemetry_pos_lexic - joint_telemetry_lexic)/Tati
         joint_telemetry_pos_lexic_accel = (joint_telemetry_lexic_vel_pos - joint_telemetry_vel_lexic)/Tati
         
         
    else: # joint space
       
        # dynamic model
         joint_telemetry_pos_lexic_accel = np.matmul(np.linalg.inv(H_genInert), controlSignal_torque_lexic
                                         - np.matmul(H_genInert_dt,joint_telemetry_vel_lexic)
                                         + (1/2)* H_genInert_coriollis + (1/2) * momentum_coriollis)
         
        
         joint_telemetry_lexic_vel_pos = joint_telemetry_vel_lexic + joint_telemetry_pos_lexic_accel * Tati
         joint_telemetry_pos_lexic = joint_telemetry_lexic + joint_telemetry_vel_lexic * Tati + (1/2) * joint_telemetry_pos_lexic_accel*Tati**2
         
         
         # domain transfer
         linAng_EE_pos_lexic = linAng_EE_lexic + np.matmul(generalized_jacobian,(joint_telemetry_lexic - joint_telemetry_ant_lexic)) + (
                                                 Tati*kinematTransf_momentumTerm)
         
    momentum_term = np.matmul(H0_inv,robot_momentum)
    base_telemetry_pos = base_telemetry_lexic + np.matmul(np.matmul(-H0_inv, H0m_inertiaCoupling),  (joint_telemetry_pos_lexic - joint_telemetry_lexic)) + Tati * momentum_term
    
    
    # momentum
    
    # dynamic coupling vector
    
    x0_dq_loc = np.zeros((6,n_link.max(),n_arm))
    for i_arm_dq in range(n_arm): 
        for i_joint_dq in range(n_link[i_arm_dq]): 
            x0_dq_loc[:,i_joint_dq,i_arm_dq] = np.matmul(baseJacobian_J0_dq[:,:,i_joint_dq,i_arm_dq],joint_telemetry_lexic_vel_pos)
    
    
    x0_dq = x0_dq + x0_dq_loc * Tati
    
    
    ## REBUILD MATRIX DATA

    (joint_telemetry_pos,joint_telemetry_pos_vel,joint_telemetry_pos_accel,error_telemetry,error_telemetry_diff,linAng_EE_pos,
     controlSignal_torque,jointRef_fromTask_pos,jointRef_fromTask_vel,error_task_mat) = rebuildMat_set(n_link,n_arm,joint_telemetry_pos_lexic,joint_telemetry_lexic_vel_pos,
                                                                                        joint_telemetry_pos_lexic_accel,linAng_EE_pos_lexic,error_telemetry_lexic,
                                                                                        error_telemetry_diff_lexic,controlSignal_torque_lexic,flgControl_struct[2],
                                                                                        jointRef_fromTask_pos_lexic,jointRef_fromTask_vel_lexic,error_task,flgControl_struct[5]) 
    
    
    
    ## SINGULARITY METRIC
    
    cond_data = np.linalg.cond(jacob_singAnalysis)
    
    
    return (generalized_jacobian,cond_data,CMPos_inert,linAng_EE_pos,base_telemetry_pos,joint_telemetry_pos,joint_telemetry_pos_vel,
           joint_telemetry_pos_accel,error_telemetry,error_telemetry_diff,controlSignal_torque,linVel_link,linVel_joint,angVel_link,jointPosInert,linkPosInert,linAng_EE_chain,
           Hm_inertManip,Hm_inertManip_dt,H0_inertBase,H0_inertiaBase_dt,linkPosInert_wrtBase_dt,linkPosInert_wrtBase,inertiaTensor_inertial_dt,inertiaTensor_inertial,
           Hs_m,Hs_dt,H0m_inertiaCoupling_blocks_dt,H0m_inertiaCoupling_blocks,H_genInert_blocks_dt,H_genInert_blocks,H_genInert,H_genInert_dt,x0_dq,inertialRB_joint_dq,
           inertialRB_joint_dq_numeric,jointRef_fromTask_pos,jointRef_fromTask_vel, rms_error, error_task_mat)