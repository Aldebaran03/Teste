def jointSpaceJacobians_jointDerivative(n_link,n_arm,fixedRB_wrtBase_joint,fixedRB_wrtBase_link,inertialRB_joint,inertialRB_link,joint_telemetry,J2CM_linkLength,CM2J_linkLength,inertiaTensor_struct,jointAxis_struct,base_pos,base_angle,H0_inv,H0m_inertiaCoupling,fixedRB_jointRot_1,b_0,x0_dq): 
    
    
    import numpy as np
    from DH_jointDerivative import DH_jointDerivative; from linkDH_computing import linkDH_computing
    from jointAxis_computing import jointAxis_computing
    from jacobianAngular_build import jacobianAngular_build
    from jacobianLinear_build_jointDerivative import jacobianLinear_build_jointDerivative
    from baseInertialFrame_jointDerivative import baseInertialFrame_jointDerivative
    from validateModel_joint_derivative import validateModel_joint_derivative
    
    
    inertialRB_joint_dq = np.zeros((4,4,n_link.max()+1,n_arm+1,n_link.max()+1,n_arm+1))
    
    # BASE FRAME (w.r.t inertial)
    
    for i_arm_dq in range(n_arm): 
        for i_link_dq in range(n_link[i_arm_dq]): 
                        
            base_pos_dq = x0_dq[0:3,i_link_dq,i_arm_dq]
            base_angle_dq = x0_dq[3:6,i_link_dq,i_arm_dq]
            
            inertialBase_joint_dq = baseInertialFrame_jointDerivative(base_angle,base_angle_dq,base_pos_dq)
    
            inertialRB_joint_dq[:,:,0,0,i_link_dq,i_arm_dq] = inertialBase_joint_dq 
    
    # JOINT FRAME (w.r.t base) 
    sign_arm = [1,1,-1,-1]
    
    for i_arm in range(n_arm): 
        for i_joint in range(n_link[i_arm]+1):
        
            for i_q in range(n_link[i_arm]): 
                
                
            
                # symbolic
    
                if(i_q <( i_joint-1)): 
    
    
                    inertialRB_joint_dq[:,:,i_joint,i_arm+1,i_q,i_arm+1] = np.matmul(fixedRB_wrtBase_joint[:,:,i_q,i_arm+1],DH_jointDerivative(joint_telemetry[i_q,i_arm],0,sign_arm[i_arm] * (J2CM_linkLength[i_q,i_arm] + CM2J_linkLength[i_q,i_arm])))
                    
                    for i_l in range(i_q+1,i_joint): 
                        inertialRB_joint_dq[:,:,i_joint,i_arm+1,i_q,i_arm+1] = np.matmul(inertialRB_joint_dq[:,:,i_joint,i_arm+1,i_q,i_arm+1],linkDH_computing(joint_telemetry[i_l,i_arm],0,0,sign_arm[i_arm] * (J2CM_linkLength[i_l,i_arm] + CM2J_linkLength[i_l,i_arm])) )    
        
                else:
                    if(i_q == (i_joint-1)): 
                        inertialRB_joint_dq[:,:,i_joint,i_arm+1,i_q,i_arm+1] = np.matmul(fixedRB_wrtBase_joint[:,:,i_q,i_arm+1],DH_jointDerivative(joint_telemetry[i_q,i_arm],0,sign_arm[i_arm] * (J2CM_linkLength[i_q,i_arm] + CM2J_linkLength[i_q,i_arm])))
                            
    
    # LINK FRAME (w.r.t base)

    inertialRB_link_dq = np.zeros((4,4,n_link.max(),n_arm+1,n_link.max(),n_arm+1))
    
    for i_arm in range(n_arm): 
        for i_link in range(n_link[i_arm]):
        
            for i_q in range(n_link[i_arm]): 
    
            
                # symbolic
    
                if(i_q <( i_link)): 
    
                    inertialRB_link_dq[:,:,i_link,i_arm+1,i_q,i_arm+1] = np.matmul(inertialRB_joint_dq[:,:,i_link,i_arm+1,i_q,i_arm+1],linkDH_computing(joint_telemetry[i_link,i_arm],0,0,sign_arm[i_arm] * J2CM_linkLength[i_link,i_arm]))
    
                  
                else:
                    if(i_q == (i_link)): 
                        inertialRB_link_dq[:,:,i_link,i_arm+1,i_q,i_arm+1] = np.matmul(fixedRB_wrtBase_joint[:,:,i_q,i_arm+1],DH_jointDerivative(joint_telemetry[i_q,i_arm],0,sign_arm[i_arm] * J2CM_linkLength[i_q,i_arm]))
                  
    
    
    
    # CORRECT TO INERTIAL FRAME
    
    for i_arm_dq in range(n_arm): 
        for i_link_dq in range(n_link[i_arm]):
            for i_arm in range(n_arm): 
                for i_link in range(n_link[i_arm]): 
                    
                    inertialRB_joint_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq+1] = np.matmul(inertialRB_joint_dq[:,:,0,0,i_link_dq,i_arm_dq+1],fixedRB_wrtBase_joint[:,:,i_link,i_arm+1])
                    + np.matmul(inertialRB_joint[:,:,0,0],inertialRB_joint_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq+1])           
            
                    inertialRB_link_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq+1] = np.matmul(inertialRB_joint_dq[:,:,0,0,i_link_dq,i_arm_dq+1],fixedRB_wrtBase_link[:,:,i_link,i_arm+1])
                    + np.matmul(inertialRB_joint[:,:,0,0],inertialRB_link_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq+1])           
            
    
    
    # joint vector
    jointPosInert_dq = np.zeros((3,n_link.max()+1,n_arm,n_link.max()+1,n_arm))
    
    for i_arm_dq in range(n_arm): 
        for i_joint_q in range(n_link[i_arm]+1):
            for i_arm in range(n_arm): 
                for i_joint in range(n_link[i_arm]+1): 
        
                    jointPosInert_dq[:,i_joint,i_arm,i_joint_q,i_arm_dq] = inertialRB_joint_dq[0:3,3,i_joint,i_arm+1,i_joint_q,i_arm+1]
    
    
    
    # link vector
    linkPosInert_dq = np.zeros((3,n_link.max(),n_arm,n_link.max(),n_arm))
    
    for i_arm_dq in range(n_arm): 
        for i_link_q in range(n_link[i_arm]):
            for i_arm in range(n_arm): 
                for i_link in range(n_link[i_arm]): 
        
                    linkPosInert_dq[:,i_link,i_arm,i_link_q,i_arm_dq] = inertialRB_link_dq[0:3,3,i_link,i_arm+1,i_link_q,i_arm+1]
    
    
    
    # INERTIA TENSOR
    
    inertiaTensor_inertial_dq = np.zeros((3,3,n_link.max(),n_arm+1,n_link.max(),n_arm+1))
    
     
    for i_arm_dq in range(n_arm): 
        for i_link_dq in range(n_link[i_arm_dq]): 
    
            for i_arm in range(n_arm): 
                
                for i_link in range(n_link[i_arm]): 
                    
                    
                    inertiaTensor_inertial_dq[:,:,i_link,i_arm+1,i_link_dq,i_arm_dq+1] = np.matmul((inertialRB_link_dq[0:3,0:3,i_link,i_arm+1,i_link_dq,i_arm_dq+1]),np.matmul(inertiaTensor_struct[:,:,i_link,i_arm+1],np.transpose(inertialRB_link[0:3,0:3,i_link,i_arm+1])))  + np.matmul((inertialRB_link[0:3,0:3,i_link,i_arm+1]),np.matmul(inertiaTensor_struct[:,:,i_link,i_arm+1],np.transpose(inertialRB_link_dq[0:3,0:3,i_link,i_arm+1,i_link_dq,i_arm_dq+1])))
                    
                    # + np.matmul((inertialRB_link[0:3,0:3,i_link,i_arm+1]),np.matmul(inertiaTensor_struct[:,:,i_link,i_arm+1],np.transpose(inertialRB_link_dq[0:3,0:3,i_link,i_arm+1,i_link_dq,i_arm_dq+1])))
                    
                    
                    # inertiaTensor_inertial_dq[:,:,i_link,i_arm+1,i_link_dq,i_arm_dq+1] += np.matmul((inertialRB_link[0:3,0:3,i_link,i_arm+1]),np.matmul(inertiaTensor_struct[:,:,i_link,i_arm+1],np.transpose(inertialRB_link_dq[0:3,0:3,i_link,i_arm+1,i_link_dq,i_arm_dq+1])))
            
                
            inertiaTensor_inertial_dq[:,:,0,0,i_link_dq,i_arm_dq+1] = np.matmul((inertialRB_joint_dq[0:3,0:3,0,0,i_link_dq,i_arm_dq+1]),np.matmul(inertiaTensor_struct[:,:,0,0],np.transpose(inertialRB_joint[0:3,0:3,0,0]))) + np.matmul((inertialRB_joint[0:3,0:3,0,0]),np.matmul(inertiaTensor_struct[:,:,0,0],np.transpose(inertialRB_joint_dq[0:3,0:3,0,0,i_link_dq,i_arm_dq+1])))
           #  inertiaTensor_inertial_dq[:,:,0,0,i_link_dq,i_arm_dq+1] += np.matmul((inertialRB_joint[0:3,0:3,0,0]),np.matmul(inertiaTensor_struct[:,:,0,0],np.transpose(inertialRB_joint_dq[0:3,0:3,0,0,i_link_dq,i_arm_dq+1])))
                
    
        
    
    # JACOBIANS

    # angular
    jointAxis_struct_dq = np.zeros((3,n_link.max(),n_arm,n_link.max(),n_arm))
    jacobianAngularManip_struct_dq = np.zeros((3,n_link.max(),n_link.max(),n_arm,n_link.max(),n_arm)) 
    jacobianLinearManip_struct_dq = np.zeros((3,n_link.max(),n_link.max(),n_arm,n_link.max(),n_arm)) 
    
    
    for i_arm_dq in range(n_arm): 
        for i_joint_dq in range(n_link[i_arm_dq]): 
            
            for i_arm in range(n_arm): 
        
                jointAxis_struct_dq[:,:,i_arm,i_joint_dq,i_arm_dq] = jointAxis_computing(n_link[i_arm],inertialRB_joint_dq[:,:,:,i_arm+1,i_joint_dq,i_arm_dq+1]) # joint axis
        
                jacobianAngularManip_struct_dq[:,:,:,i_arm,i_joint_dq,i_arm_dq] = jacobianAngular_build(jointAxis_struct_dq[:,:,i_arm,i_joint_dq,i_arm_dq],n_link[i_arm]) 
                
                jacobianLinearManip_struct_dq[:,:,:,i_arm,i_joint_dq,i_arm_dq] = jacobianLinear_build_jointDerivative(jointAxis_struct[:,:,i_arm],inertialRB_link[:,:,:,i_arm+1],inertialRB_joint[:,:,:,i_arm+1],jointAxis_struct_dq[:,:,i_arm,i_joint_dq,i_arm_dq],n_link[i_arm],0,jointPosInert_dq[:,:,i_arm,i_joint_dq,i_arm_dq],linkPosInert_dq[:,:,i_arm,i_joint_dq,i_arm_dq])  

    
    inertialRB_joint_dq_numeric, inertialRB_link_dq_numeric = validateModel_joint_derivative(n_link,n_arm,joint_telemetry,base_pos,base_angle,H0_inv,H0m_inertiaCoupling,fixedRB_jointRot_1,b_0,J2CM_linkLength,CM2J_linkLength,inertialRB_joint,inertialRB_link)
        
    return jointAxis_struct_dq,jacobianAngularManip_struct_dq,jacobianLinearManip_struct_dq,inertiaTensor_inertial_dq,linkPosInert_dq,jointPosInert_dq,inertialRB_joint_dq,inertialRB_joint_dq_numeric
                
        