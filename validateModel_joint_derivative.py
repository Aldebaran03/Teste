def validateModel_joint_derivative(n_link,n_arm,joint_telemetry,base_pos,base_angle,H0_inv,H0m_inertiaCoupling,fixedRB_jointRot_1,b_0,J2CM_linkLength,CM2J_linkLength,inertialRB_joint,inertialRB_link): 
    
    import numpy as np
    from lexicOrder_data import lexicOrder_data
    from robotFrames_updating import robotFrames_updating
    #from validateModel_joint_derivative import validateModel_joint_derivative
    
    # numeric
    joint_telemetry_dq = np.zeros((n_link.max(),n_arm,n_link.max(),n_arm))
    joint_dq_fact = 1e-6
    
    for i_arm in range(n_arm) :
        for i_joint in range(n_link[i_arm]):
            joint_telemetry_dq[:,:,i_joint,i_arm] = joint_telemetry
            
    
    for i_arm in range(n_arm): 
        for i_joint in range(n_link[i_arm]): 
                
                joint_telemetry_dq[i_joint,i_arm,i_joint,i_arm] = joint_telemetry_dq[i_joint,i_arm,i_joint,i_arm] + joint_dq_fact  
        
    inertialRB_joint_dq_numeric = np.zeros((4,4,n_link.max()+1,n_arm+1,n_link.max()+1,n_arm+1))    
    inertialRB_link_dq_numeric = np.zeros((4,4,n_link.max(),n_arm+1,n_link.max(),n_arm+1))    
    
    inertialRB_joint_dq_eval = np.zeros((4,4,n_link.max()+1,n_arm+1,n_link.max()+1,n_arm+1))
    inertialRB_link_dq_eval = np.zeros((4,4,n_link.max(),n_arm+1,n_link.max(),n_arm+1))
    
    
    
    
    for i_arm in range(n_arm): 
        for i_q in range(n_link[i_arm]): 
            
            # update base position 
            joint_telemetry_lexic_pos = lexicOrder_data(joint_telemetry_dq[:,:,i_q,i_arm],n_link,n_arm); joint_telemetry_lexic = lexicOrder_data(joint_telemetry,n_link,n_arm) 
            base_dq = np.hstack((base_pos, base_angle)) + np.matmul(np.matmul(-H0_inv, H0m_inertiaCoupling),  (joint_telemetry_lexic_pos - joint_telemetry_lexic)) 
            
            base_pos_dq = 0*base_dq[0:3]; base_angle_dq = 0*base_dq[3:6]
            
            
            inertialRB_joint_loc_dq,inertialRB_link_loc_dq,fixedRB_wrtBase_joint_loc_dq,fixedRB_wrtBase_link_loc_dq = robotFrames_updating(joint_telemetry_dq[:,:,i_q,i_arm],base_pos_dq,base_angle_dq,J2CM_linkLength,CM2J_linkLength,fixedRB_jointRot_1,b_0,n_link,n_arm); 
        
            inertialRB_joint_dq_eval[:,:,:,:,i_q,i_arm+1] = inertialRB_joint_loc_dq
            inertialRB_link_dq_eval[:,:,:,:,i_q,i_arm+1] = inertialRB_link_loc_dq
        
        
        
    for i_arm in range(n_arm): 
            for i_q in range(n_link[i_arm]): 
                
                for i_arm_data in range(n_arm): 
                  for i_joint in range(n_link[i_arm]):   
                    
                
                    inertialRB_joint_dq_numeric[:,:,i_joint,i_arm_data+1,i_q,i_arm+1] = (inertialRB_joint_dq_eval[:,:,i_joint,i_arm_data+1,i_q,i_arm+1] - inertialRB_joint[:,:,i_joint,i_arm_data+1])/joint_dq_fact
                    inertialRB_link_dq_numeric[:,:,i_joint,i_arm_data+1,i_q,i_arm+1] = (inertialRB_link_dq_eval[:,:,i_joint,i_arm_data+1,i_q,i_arm+1] - inertialRB_link[:,:,i_joint,i_arm_data+1])/joint_dq_fact
        
                 
    # numeric validation
    
   #  inertialRB_joint_dq_numeric, inertialRB_link_dq_numeric = validateModel_joint_derivative(n_link,n_arm,joint_telemetry,base_pos,base_angle,H0_inv,H0m_inertiaCoupling,fixedRB_jointRot_1,b_0,J2CM_linkLength,CM2J_linkLength,inertialRB_joint,inertialRB_link)
            
        
    return inertialRB_joint_dq_numeric, inertialRB_link_dq_numeric