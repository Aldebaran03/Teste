def generalizedInertiaMatrix_jointDerivative(joint_telemetry_vel,H0m_inertiaCoupling_blocks,linkPosInert_wrtBase,inertiaTensor_inertial,jacobianAngularManip_struct,jacobianLinearManip_struct,mass_struct,n_link,n_arm,fixedRB_wrtBase_joint,fixedRB_wrtBase_link,inertialRB_joint,inertialRB_link,joint_telemetry,J2CM_linkLength,CM2J_linkLength,inertiaTensor_struct,jointAxis_struct,base_pos,base_angle,H0_inv,H0m_inertiaCoupling,fixedRB_jointRot_1,b_0,x0_dq,robot_momentum): 
    
    import numpy as np
    from jointSpaceJacobians_jointDerivative import jointSpaceJacobians_jointDerivative
    from skewSymmetricMat_build import skewSymmetricMat_build
    from jacobianLinearCoupling_build import jacobianLinearCoupling_build
    from generalizedInertiaMatrix_nArm_blocksBuild import generalizedInertiaMatrix_nArm_blocksBuild
    from lexicOrder_data import lexicOrder_data
    
    jointAxis_struct_dq,jacobianAngularManip_struct_dq,jacobianLinearManip_struct_dq,inertiaTensor_inertial_dq,linkPosInert_dq,jointPosInert_dq,inertialRB_joint_dq,inertialRB_joint_dq_numeric = jointSpaceJacobians_jointDerivative(n_link,n_arm,fixedRB_wrtBase_joint,fixedRB_wrtBase_link,inertialRB_joint,inertialRB_link,joint_telemetry,J2CM_linkLength,CM2J_linkLength,inertiaTensor_struct,jointAxis_struct,base_pos,base_angle,H0_inv,H0m_inertiaCoupling,fixedRB_jointRot_1,b_0,x0_dq)
            
    
    # MANIPULATOR MATRIX
    Hm_inertManip_dq = np.zeros((n_link.max(),n_link.max(),n_arm,n_link.max(),n_arm))
 
    
    for i_arm_dq in range(n_arm): 
        for i_link_dq in range(n_link[i_arm_dq]):
        
            for i_arm in range(n_arm): 
                
                count_loc = np.zeros((n_link.max(),n_link.max()))
    
                for i_link in range(n_link[i_arm]):
                        
                    # angular
                   
                    count_loc += np.matmul(np.transpose(jacobianAngularManip_struct_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq]),np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],jacobianAngularManip_struct[:,:,i_link,i_arm]))
                    count_loc += np.matmul(np.transpose(jacobianAngularManip_struct[:,:,i_link,i_arm]),np.matmul(inertiaTensor_inertial_dq[:,:,i_link,i_arm+1,i_link_dq,i_arm_dq+1],jacobianAngularManip_struct[:,:,i_link,i_arm]))
                    count_loc += np.matmul(np.transpose(jacobianAngularManip_struct[:,:,i_link,i_arm]),np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],jacobianAngularManip_struct_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq]))
        
                    # linear
                    count_loc += mass_struct[i_link,i_arm+1] * np.matmul(np.transpose(jacobianLinearManip_struct_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq]),jacobianLinearManip_struct[:,:,i_link,i_arm])
                    count_loc += mass_struct[i_link,i_arm+1] * np.matmul(np.transpose(jacobianLinearManip_struct[:,:,i_link,i_arm]),jacobianLinearManip_struct_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq])
                    # Hm_inertManip_dq[:,:,i_arm,i_link_dq,i_arm_dq] = np.eye(4)
                    
                    
                Hm_inertManip_dq[:,:,i_arm,i_link_dq,i_arm_dq] = count_loc 
      
    # BASE MATRIX

    
    H0_inertiaBase_dq = np.zeros((6,6,n_link.max(),n_arm))    
    
    for i_arm_dq in range(n_arm): 
        for i_link_dq in range(n_arm): 
   
                          
           Hs_dq = np.zeros((3,3))
           H0_cm = np.zeros((3,3))
                    
           for i_arm in range(n_arm):
           
               
                 for i_link in range(n_link[i_arm]): 
                   
                     Hs_dq += inertiaTensor_inertial_dq[:,:,i_link,i_arm+1,i_link_dq,i_arm_dq+1]
                     Hs_dq += -mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_dq[:,i_link,i_arm,i_link_dq,i_arm_dq]), skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]))
                     Hs_dq += -mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]), skewSymmetricMat_build(linkPosInert_dq[:,i_link,i_arm,i_link_dq,i_arm_dq]))
                     
                     
                     
                     H0_cm += mass_struct[i_link,i_arm+1] * skewSymmetricMat_build(linkPosInert_dq[:,i_link,i_arm,i_link_dq,i_arm_dq])
                    
                    
                 Hs_dq += inertiaTensor_inertial_dq[:,:,0,0,i_link_dq,i_arm_dq+1]
                 H0_inertiaBase_dq[:,:,i_link_dq,i_arm_dq] = np.vstack((np.hstack((np.zeros((3,3)), -H0_cm)), np.hstack((H0_cm, Hs_dq)) ))                     
                    
     
        
    # COUPLING MATRIX
    
    H0m_inertiaCoupling_blocks_dq = np.zeros((6,n_link.max(),n_arm,n_link.max(),n_arm))
    jacobianLinear_coupling_dq = np.zeros((3,n_link.max(),n_arm,n_link.max(),n_arm))
    jacobianAngular_coupling_dq = np.zeros((3,n_link.max(),n_arm,n_link.max(),n_arm))
    
    
    # coupling linear jacobian 
    for i_arm_dq in range(n_arm):
        for i_link_dq in range(n_link[i_arm_dq]): 
            for i_arm in range(n_arm): 
                
                jacobianLinear_coupling_dq[:,:,i_arm,i_link_dq,i_arm_dq] = jacobianLinearCoupling_build(n_link[i_arm],jacobianLinearManip_struct_dq[:,:,:,i_arm,i_link_dq,i_arm_dq],mass_struct[:,i_arm+1]) 

    # coupling angular jacobian        
    
    for i_arm_dq in range(n_arm): 
        for i_link_dq in range(n_link[i_arm_dq]):     
    
            for i_arm in range(n_arm): 
                count_loc = np.zeros((3,n_link.max()))
                
                for i_link in range(n_link[i_arm]): 
                    
                    #jacobianAngular_coupling_dq[:,:,i_arm,i_link_dq,i_arm_dq] += np.matmul(inertiaTensor_inertial_dq[:,:,i_link,i_arm+1,i_link_dq,i_arm_dq+1],jacobianAngularManip_struct[:,:,i_link,i_arm])
                    #jacobianAngular_coupling_dq[:,:,i_arm,i_link_dq,i_arm_dq] += np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],jacobianAngularManip_struct_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq])
                    #jacobianAngular_coupling_dq[:,:,i_arm,i_link_dq,i_arm_dq] += mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_dq[:,i_link,i_arm,i_link_dq,i_arm_dq]),jacobianLinearManip_struct[:,:,i_link,i_arm])
                    #jacobianAngular_coupling_dq[:,:,i_arm,i_link_dq,i_arm_dq] += mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]),jacobianLinearManip_struct_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq])
                    
                    count_loc += np.matmul(inertiaTensor_inertial_dq[:,:,i_link,i_arm+1,i_link_dq,i_arm_dq+1],jacobianAngularManip_struct[:,:,i_link,i_arm])
                    count_loc += np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],jacobianAngularManip_struct_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq])
                    count_loc += mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_dq[:,i_link,i_arm,i_link_dq,i_arm_dq]),jacobianLinearManip_struct[:,:,i_link,i_arm])
                    count_loc += mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]),jacobianLinearManip_struct_dq[:,:,i_link,i_arm,i_link_dq,i_arm_dq])
                    
                    
                jacobianAngular_coupling_dq[:,:,i_arm,i_link_dq,i_arm_dq] = count_loc
                H0m_inertiaCoupling_blocks_dq[:,:,i_arm,i_link_dq,i_arm_dq] = np.array([np.vstack((jacobianLinear_coupling_dq[:,:,i_arm,i_link_dq,i_arm_dq], jacobianAngular_coupling_dq[:,:,i_arm,i_link_dq,i_arm_dq]))]) 

    
    H0m_inertiaCoupling_dq = np.zeros((6,n_link.max()*n_arm,n_link.max(),n_arm))
    
    for i_arm_dq in range(n_arm): 
        for i_link_dq in range(n_link[i_arm_dq]): 
            H0m_inertiaCoupling_dq_loc = np.transpose(H0m_inertiaCoupling_blocks_dq[:,:,0,i_link_dq,i_arm_dq])
           
            
            for i_arm in range(1,n_arm): 
               H0m_inertiaCoupling_dq_loc = np.vstack((H0m_inertiaCoupling_dq_loc, np.transpose(H0m_inertiaCoupling_blocks_dq[:,:,i_arm,i_link_dq,i_arm_dq])))
            H0m_inertiaCoupling_dq_loc = np.transpose(H0m_inertiaCoupling_dq_loc)

            H0m_inertiaCoupling_dq[:,:,i_link_dq,i_arm_dq] = H0m_inertiaCoupling_dq_loc.copy()
          
    
    # CORIOLIS MATRIX (joint derivative)

    H_genInert_blocks_dq = np.zeros((n_link.max(),n_link.max(),n_arm,n_arm,n_link.max(),n_arm))
    # H_genInert_blocks_dq_loc = np.zeros((n_link.max(),n_link.max(),n_arm,n_arm))
  
    H_genInert_dq = np.zeros((n_link.max()*n_arm,n_link.max()*n_arm,n_link.max(),n_arm))
    
    for i_arm_dq in range(n_arm): 
        for i_link_dq in range(n_link[i_arm_dq]): 
            H_genInert_blocks_dq_loc = np.zeros((n_link.max(),n_link.max(),n_arm,n_arm))
  
            for i_line in range(n_arm): 
                for i_column in range(n_arm): 
                     
                    count_loc = np.zeros((n_link.max(),n_link.max()))
                    
                    """
                    if(i_line == i_column): 
                        H_genInert_blocks_dq_loc[:,:,i_line,i_column] += Hm_inertManip_dq[:,:,i_line,i_link_dq,i_arm_dq]
                        H_genInert_blocks_dq_loc[:,:,i_line,i_column] += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks_dq[:,:,i_line,i_link_dq,i_arm_dq]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_line])
                        H_genInert_blocks_dq_loc[:,:,i_line,i_column] += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks_dq[:,:,i_line,i_link_dq,i_arm_dq])
                        H_genInert_blocks_dq_loc[:,:,i_line,i_column] += np.matmul(np.matmul(np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0_inertiaBase_dq[:,:,i_link_dq,i_arm_dq]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_line])
                 
                    else:
                        H_genInert_blocks_dq_loc[:,:,i_line,i_column] += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks_dq[:,:,i_line,i_link_dq,i_arm_dq]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_column])
                        H_genInert_blocks_dq_loc[:,:,i_line,i_column] += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks_dq[:,:,i_column,i_link_dq,i_arm_dq])
                        H_genInert_blocks_dq_loc[:,:,i_line,i_column] += np.matmul(np.matmul(np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0_inertiaBase_dq[:,:,i_link_dq,i_arm_dq]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_column])
                    """
                    
                    
                    if(i_line == i_column): 
                        count_loc += Hm_inertManip_dq[:,:,i_line,i_link_dq,i_arm_dq]
                        count_loc += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks_dq[:,:,i_line,i_link_dq,i_arm_dq]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_line])
                        count_loc += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks_dq[:,:,i_line,i_link_dq,i_arm_dq])
                        count_loc += np.matmul(np.matmul(np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0_inertiaBase_dq[:,:,i_link_dq,i_arm_dq]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_line])
                 
                    else:
                        count_loc += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks_dq[:,:,i_line,i_link_dq,i_arm_dq]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_column])
                        count_loc += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks_dq[:,:,i_column,i_link_dq,i_arm_dq])
                        count_loc += np.matmul(np.matmul(np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0_inertiaBase_dq[:,:,i_link_dq,i_arm_dq]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_column])
                    
                    H_genInert_blocks_dq_loc[:,:,i_line,i_column] = count_loc
                    
            
            H_genInert_blocks_dq[:,:,:,:,i_link_dq,i_arm_dq] = H_genInert_blocks_dq_loc.copy()
    
            H_genInert_dq[:,:,i_link_dq,i_arm_dq] = generalizedInertiaMatrix_nArm_blocksBuild(H_genInert_blocks_dq[:,:,:,:,i_link_dq,i_arm_dq],n_arm)

    #print(H_genInert_dq[:,:,0,0])
    #print(' ')
    #print(H_genInert_dq[:,:,1,0])
    #import time; time.sleep(1)
    #joint_telemetry_vel = (joint_telemetry - joint_telemetry_ant)/Tati
    joint_telemetry_lexic_vel = lexicOrder_data(joint_telemetry_vel,n_link,n_arm) 
    
    
    H_genInert_coriollis = np.zeros(sum(n_link))
    momentum_coriollis = np.zeros(sum(n_link))
    
    count_link = -1
    for i_arm_dq in range(n_arm): 
         indexJoint_low = n_link[0:i_arm_dq].sum(); indexJoint_up = n_link[0:i_arm_dq+1].sum()
         for i_link_dq in range(n_link[i_arm_dq]): 
             count_link += 1
             
             #H_genInert_coriollis[count_link] = np.matmul(np.transpose(joint_telemetry_lexic_vel[indexJoint_low:indexJoint_up]), np.matmul(H_genInert_dq[:,:,i_link_dq,i_arm_dq],
              #                                                                      joint_telemetry_lexic_vel[indexJoint_low:indexJoint_up]))
           
             H_genInert_coriollis[count_link] = np.matmul(np.transpose(joint_telemetry_lexic_vel), np.matmul(H_genInert_dq[:,:,i_link_dq,i_arm_dq],
                                                                                    joint_telemetry_lexic_vel))
             
             momentum_coriollis[count_link] = - np.matmul(np.transpose(robot_momentum), np.matmul( H0_inv, np.matmul(np.matmul( H0_inertiaBase_dq[:,:,i_link_dq,i_arm_dq],H0_inv),
                                                  robot_momentum)))
    
    
    # BASE JACOBIAN
    baseJacobian_J0_dq = np.zeros((6,n_link.max()*n_arm,n_link.max(),n_arm))
    
    for i_arm_dq in range(n_arm): 
        for i_joint_dq in range(n_link[i_arm_dq]): 
            baseJacobian_J0_dq[:,:,i_joint_dq,i_arm] = np.matmul(H0_inv, np.matmul(H0_inertiaBase_dq[:,:,i_joint_dq,i_arm],
                                                    np.matmul(H0_inv,H0m_inertiaCoupling)) + H0m_inertiaCoupling_dq[:,:,i_joint_dq,i_arm])
    
    

         
    
    
    
    return Hm_inertManip_dq,H0m_inertiaCoupling_blocks_dq,H0m_inertiaCoupling_dq,H0_inertiaBase_dq,H_genInert_blocks_dq_loc,H_genInert_dq,H_genInert_coriollis,baseJacobian_J0_dq,inertialRB_joint_dq,inertialRB_joint_dq_numeric,momentum_coriollis