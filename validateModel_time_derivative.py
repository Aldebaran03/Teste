def validateModel_time_derivative(joint_telemetry,joint_telemetry_ant,Tati,J2CM_linkLength,CM2J_linkLength,inertialRB_joint): 


    from linkDH_computing import linkDH_computing; from linkDH_computing_dt import linkDH_computing_dt
    import numpy as np

    i_ref_joint = 1; i_arm_ref = 0
    
    q_1 = joint_telemetry[i_ref_joint-1,i_arm_ref]; q_1_dt = (joint_telemetry[i_ref_joint-1,i_arm_ref] - joint_telemetry_ant[i_ref_joint-1,i_arm_ref])/Tati
    q_2 = joint_telemetry[i_ref_joint,i_arm_ref]; q_2_dt = (joint_telemetry[i_ref_joint,i_arm_ref] - joint_telemetry_ant[i_ref_joint,i_arm_ref])/Tati
    
    w_1 = J2CM_linkLength[i_ref_joint-1,i_arm_ref] + CM2J_linkLength[i_ref_joint-1,i_arm_ref]
    w_2 = J2CM_linkLength[i_ref_joint,i_arm_ref] + CM2J_linkLength[i_ref_joint,i_arm_ref]
    
    
    T_1 = linkDH_computing(q_1,0,0,w_1); R_1 = T_1[0:3,0:3]
    T_2 = linkDH_computing(q_2,0,0,w_2); R_2 = T_2[0:3,0:3]
    
    T_1_dt = linkDH_computing_dt(q_1,0,0,w_1,q_1_dt,0,0,0) ; R_1_dt = T_1_dt[0:3,0:3]
    
    R_2 = inertialRB_joint[0:3,0:3,i_ref_joint,i_arm_ref]
    T_2_dt = linkDH_computing_dt(q_2,0,0,w_2,q_2_dt,0,0,0) ; R_2_dt = T_2_dt[0:3,0:3]
    
    
    p_2 = np.array([w_2 * np.cos(q_2),w_2*np.sin(q_2),0]); p_2_dt = np.array([-w_2*np.sin(q_2) * q_2_dt, w_2*np.cos(q_2) * q_2_dt,0])
    p_1 = np.array([w_1 * np.cos(q_1),w_1*np.sin(q_1),0]); p_1_dt = np.array([-w_1*np.sin(q_1) * q_1_dt, w_1*np.cos(q_1) * q_1_dt,0])
    
    ref_joint = np.matmul(R_1_dt,p_2) + np.matmul(R_1,p_2_dt) + p_1_dt
    
    return ref_joint
    