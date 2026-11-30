def controlLoop_spaceManipulator(controlledVar_TS,robot_momentum,linTrajectRefPos_TS,angTrajectRefPos_TS,
                                 linTrajectRefVel_TS,angTrajectRefVel_TS,linTrajectRefAccel_TS,angTrajectRefAccel_TS,
                                 trajectRefPos_JS,trajectRefAccel_JS,n_link,torque_sat,inertiaTensor_struct,mass_struct,
                                 Kp,Kd,Tati,n_itr,J2CM_linkLength,CM2J_linkLength,flgControl_struct,fixedRB_jointRot_1,
                                 b_0,base_telemetry,joint_telemetry,joint_telemetry_vel,joint_telemetry_accel,linAng_EE_strg,
                                 CMPos_inert_strg,n_arm,joint_mission):
    
    import numpy as np
    
    from block_controlLoop import block_controlLoop
    from printProgressBar import printProgressBar
    
    ## PRE-ALLOCATION
    
    if(flgControl_struct[2] != 1): # joint space
        size_telemetryData = n_link.max()
    else:
        size_telemetryData = 6
    
    
    generalized_jacobian_strg = np.zeros((6 * n_arm,n_link.sum(),n_itr))
    
    error_telemetry_strg = np.zeros((size_telemetryData,n_arm,n_itr))
    error_telemetry_diff_strg = np.zeros((size_telemetryData,n_arm,n_itr)) 
    controlSignal_torque_strg = np.zeros((n_link.max(),n_arm,n_itr)) 
    
    linVel_joint_strg = np.zeros((3,n_link.max()+1,n_arm,n_itr)) 
    linVel_link_strg = np.zeros((3,n_link.max(),n_arm,n_itr)) 
    
    angVel_link_strg = np.zeros((3,n_link.max(),n_arm,n_itr)) 
    
    cond_data_strg = np.zeros(n_itr) 
    
    jointPosInert_strg = np.zeros((3,n_link.max()+1,n_arm,n_itr))
    linkPosInert_strg = np.zeros((3,n_link.max(),n_arm,n_itr))
    linkPosInert_wrtBase_strg = np.zeros((3,n_link.max(),n_arm,n_itr))

    Hm_strg = np.zeros((n_link.max(),n_link.max(),n_arm,n_itr))
    H0_strg = np.zeros((6,6,n_itr))
    H0m_strg = np.zeros((6,n_link.max(),n_arm,n_itr))
    H_gen_strg = np.zeros((n_link.max(),n_link.max(),n_arm,n_arm,n_itr))
    H_strg = np.zeros((n_link.max() * n_arm,n_link.max() * n_arm,n_itr))

    error_task_strg = []
    
    inertiaTensor_inertial_strg = np.zeros((3,3,n_link.max(),n_arm+1,n_itr))
    
    Hs_strg = np.zeros((3,3,n_itr))
    
    x0_dq = np.zeros((6,n_link.max(),n_arm))
    
    jointRef_fromTask_pos_ant = joint_telemetry[:,:,0]
    jointRef_fromTask_vel_ant = joint_telemetry_vel[:,:,0]
    
    linAng_EE_chain_strg = linAng_EE_strg.copy()
    angVel_EE_diff = 0*linAng_EE_strg
    jacob_kinematError_strg = np.zeros(np.shape(linAng_EE_strg))
    
    
    generalized_jacobian_ant = 0 # initialization    
    cond_data = 0; rms_error = 0
    
    ## CONTROL LOOP 
    
    if flgControl_struct[6] == 1: # verbose
            
        if flgControl_struct[2] == 1:
            control_string = 'task space, direct'
        elif flgControl_struct[2] == 2:
            control_string = 'task space, indirect (joint space reference)'
        else:
            control_string = 'joint space'
        
        print('\n\n')
        print('# MULTI-ARM SPACE MANIPULATOR | COUPLED DYNAMICS SIMULATION')
        print('....\n')
        print('Control domain: ' + str(control_string))
        if flgControl_struct[2] == 2:
            if flgControl_struct[5] == 1:
                print('Detumbling: enabled')
            else:
                print('Detumbling: disabled')
        
        print('  ')
        print('Running space robot simulation...\n')
        
    
    for i_closedLoop in range(1,n_itr-1):
            
        
        if flgControl_struct[6] == 1:
            printProgressBar(i_closedLoop,n_itr,'Progress','Complete | cond: ' +  str(np.round(cond_data,1)) + ', contr. err: ' + str(np.round(rms_error,3)) + ' mdeg      ',length=30)
        
    
         
    # DATA PACKING
        
        for i_arm in range(n_arm): 
            
            if(i_arm == 0): 
       
                # task space                
                linAngTrajectRefPos_TS_packed = np.hstack((linTrajectRefPos_TS[:,i_closedLoop,i_arm], angTrajectRefPos_TS[:,i_closedLoop,i_arm]))   
                linAngTrajectRefVel_TS_packed = np.hstack((linTrajectRefVel_TS[:,i_closedLoop,i_arm], angTrajectRefVel_TS[:,i_closedLoop,i_arm]))   
                linAngTrajectRefAccel_TS_packed = np.hstack((linTrajectRefAccel_TS[:,i_closedLoop,i_arm], angTrajectRefAccel_TS[:,i_closedLoop,i_arm]))   
                
                # joint space
                trajectRefPos_JS_packed = trajectRefPos_JS[:,i_closedLoop,i_arm]
                trajectRefAccel_JS_packed = trajectRefAccel_JS[:,i_closedLoop,i_arm]
                
                
            else:
                
                
                linAngTrajectRefPos_TS_packed = np.vstack((linAngTrajectRefPos_TS_packed,np.hstack((linTrajectRefPos_TS[:,i_closedLoop,i_arm],angTrajectRefPos_TS[:,i_closedLoop,i_arm]))))
                linAngTrajectRefVel_TS_packed = np.vstack((linAngTrajectRefVel_TS_packed,np.hstack((linTrajectRefVel_TS[:,i_closedLoop,i_arm],angTrajectRefVel_TS[:,i_closedLoop,i_arm]))))
                linAngTrajectRefAccel_TS_packed = np.vstack((linAngTrajectRefAccel_TS_packed,np.hstack((linTrajectRefAccel_TS[:,i_closedLoop,i_arm],angTrajectRefAccel_TS[:,i_closedLoop,i_arm]))))
                
                trajectRefPos_JS_packed = np.vstack((trajectRefPos_JS_packed, trajectRefPos_JS[:,i_closedLoop,i_arm]))
                trajectRefAccel_JS_packed = np.vstack((trajectRefAccel_JS_packed, trajectRefAccel_JS[:,i_closedLoop,i_arm]))
                
            
        # CONTROL BLOCK
        (generalized_jacobian,cond_data,CMPos_inert,linAng_EE,base_telemetry_pos,joint_telemetry_pos,joint_telemetry_pos_vel,joint_telemetry_pos_accel,error_telemetry,error_telemetry_diff,controlSignal_torque,
         linVel_link,linVel_joint,angVel_link,jointPosInert,linkPosInert,linAng_EE_chain,Hm_inertManip,Hm_inertManip_dt,H0_inertiaBase,H0_inertiaBase_dt,linkPosInert_wrtBase_dt,
         linkPosInert_wrtBase,inertiaTensor_inertial_dt,inertiaTensor_inertial,Hs_m,Hs_dt,H0m_inertiaCoupling_blocks_dt,H0m_inertiaCoupling_blocks,H_genInert_blocks_dt,H_genInert_blocks,
         H_genInert,H_genInert_dt,x0_dq,inertialRB_joint_dq,inertialRB_joint_dq_numeric,jointRef_fromTask_pos_ant,jointRef_fromTask_vel_ant, rms_error, error_task) = block_controlLoop(
                 controlledVar_TS,robot_momentum[:,i_closedLoop],generalized_jacobian_ant,i_closedLoop,linAngTrajectRefPos_TS_packed,linAngTrajectRefVel_TS_packed,
                 linAng_EE_strg[:,:,i_closedLoop],linAng_EE_strg[:,:,i_closedLoop-1],linAngTrajectRefAccel_TS_packed,trajectRefPos_JS_packed,trajectRefAccel_JS_packed,
                 joint_telemetry[:,:,i_closedLoop],joint_telemetry[:,:,i_closedLoop-1],error_telemetry_strg[:,:,i_closedLoop],Tati,inertiaTensor_struct,mass_struct,torque_sat,
                 J2CM_linkLength,CM2J_linkLength,base_telemetry[3:6,i_closedLoop],base_telemetry[3:6,i_closedLoop-1],base_telemetry[0:3,i_closedLoop],base_telemetry[0:3,i_closedLoop-1],
                 Kp,Kd,n_link,flgControl_struct,fixedRB_jointRot_1,b_0,n_arm,jointPosInert_strg[:,:,:,i_closedLoop-1],linkPosInert_strg[:,:,:,i_closedLoop-1],
                 joint_telemetry_vel[:,:,i_closedLoop],x0_dq,jointRef_fromTask_pos_ant,jointRef_fromTask_vel_ant,linAng_EE_chain_strg[:,:,i_closedLoop],joint_mission) 
       
        
        
        # DATA STORAGE
        
        joint_telemetry[:,:,i_closedLoop+1] = joint_telemetry_pos 
        joint_telemetry_vel[:,:,i_closedLoop+1] = joint_telemetry_pos_vel
        joint_telemetry_accel[:,:,i_closedLoop+1] = joint_telemetry_pos_accel
        

        base_telemetry[:,i_closedLoop+1] = base_telemetry_pos
        
        linAng_EE_strg[0:len(linAng_EE),:,i_closedLoop+1] = linAng_EE
        linAng_EE_chain_strg[0:len(linAng_EE),:,i_closedLoop+1] = linAng_EE_chain 
        
        # print((linAng_EE_strg[:,0,i_closedLoop+1] - linAng_EE_strg[:,0,i_closedLoop]) / Tati)
        
        
        for i_arm in range(n_arm):
            angVel_EE_diff[:,i_arm,i_closedLoop+1] = (linAng_EE_strg[:,i_arm,i_closedLoop + 1] - linAng_EE_strg[:,i_arm,i_closedLoop]) / Tati
        
        
        jacob_kinematError_strg[:,:,i_closedLoop +1] = linAng_EE_chain - linAng_EE
        
        linAng_EE_strg[0:len(linAng_EE),:,i_closedLoop+1] = linAng_EE
        
        generalized_jacobian_strg[:,:,i_closedLoop] = generalized_jacobian.copy()
        controlSignal_torque_strg[:,:,i_closedLoop+1] = controlSignal_torque 
      
        error_telemetry_strg[:,:,i_closedLoop+1] = error_telemetry 
        error_telemetry_diff_strg[:,:,i_closedLoop+1] = error_telemetry_diff
        
        
        if i_closedLoop == 1:
            error_task_strg = np.zeros((np.size(error_task,0),np.size(error_task,1),n_itr))
            
        error_task_strg[:,:,i_closedLoop] = error_task
        
        
        linVel_link_strg[:,:,:,i_closedLoop+1] = linVel_link 
        linVel_joint_strg[:,:,:,i_closedLoop+1] = linVel_joint 
        
        angVel_link_strg[:,:,:,i_closedLoop+1] = angVel_link 
        
        
        CMPos_inert_strg[:,i_closedLoop] = CMPos_inert
       
        cond_data_strg[i_closedLoop] = cond_data
        
        jointPosInert_strg[:,:,:,i_closedLoop] = jointPosInert 
        linkPosInert_strg[:,:,:,i_closedLoop] = linkPosInert 
        linkPosInert_wrtBase_strg[:,:,:,i_closedLoop] = linkPosInert_wrtBase 
        
        
        
        Hm_strg[:,:,:,i_closedLoop] = Hm_inertManip
        H0_strg[:,:,i_closedLoop] = H0_inertiaBase
        Hs_strg[:,:,i_closedLoop] = Hs_m
        H0m_strg[:,:,:,i_closedLoop] = H0m_inertiaCoupling_blocks
        H_gen_strg[:,:,:,:,i_closedLoop] = H_genInert_blocks
        H_strg[:,:,i_closedLoop] = H_genInert
        
        inertiaTensor_inertial_strg[:,:,:,:,i_closedLoop] = inertiaTensor_inertial
        
        # RECURSIVITY
        generalized_jacobian_ant = generalized_jacobian.copy()
    
    
    
    return (jointPosInert_strg,cond_data_strg,CMPos_inert_strg,linAng_EE_strg,linAng_EE_chain_strg,base_telemetry,joint_telemetry,
            joint_telemetry_vel,joint_telemetry_accel,controlSignal_torque_strg,error_telemetry_strg,error_telemetry_diff_strg,linVel_joint_strg,
            linVel_link_strg,angVel_link_strg,generalized_jacobian_strg,jacob_kinematError_strg,angVel_EE_diff,error_task_strg)
        
       
        