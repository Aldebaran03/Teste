def dynamicMatrices_build(Tati,joint_angle,n_link,J2CM_linkLength,CM2J_linkLength,base_angle,base_angle_ant,base_pos,base_pos_ant,inertiaTensor_struct,mass_struct,joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,fixedRB_jointRot_1,b_0,n_arm,base_linVel,base_angVel,jointPosInert_ant,linkPosInert_ant,x0_dq,robot_momentum): 

    import numpy as np    

    from robotFrames_updating import robotFrames_updating
    from linkPositionStruct_computing import linkPositionStruct_computing
    from inertiaTensorInertial_computing import inertiaTensorInertial_computing
    from jointSpaceJacobians_computing import jointSpaceJacobians_computing
    from taskSpaceJacobians_computing import taskSpaceJacobians_computing
    from generalizedInertiaMat_build import generalizedInertiaMat_build
    from skewSymmetricMat_build import skewSymmetricMat_build
    from jointAxis_computing import jointAxis_computing
    from jacobianAngular_build import jacobianAngular_build
    from jacobianLinear_build_timeDerivative import jacobianLinear_build_timeDerivative
    from multiply_matrices import multiply_matrices
    from linkVelocity_computing import linkVelocity_computing
    from jointSpace_jacobians_timeDerivative import jointSpace_jacobians_timeDerivative
    from jacobianLinearCoupling_build import jacobianLinearCoupling_build
    from inertiaManipMatrix_timeDerivative import inertiaManipMatrix_timeDerivative
    from inertiaBaseMatrix_timeDerivative import inertiaBaseMatrix_timeDerivative
    from inertiaCouplingMatrix_timeDerivative import inertiaCouplingMatrix_timeDerivative
    from generalizedInertiaMatrix_timeDerivative import generalizedInertiaMatrix_timeDerivative
    
    from DH_jointDerivative import DH_jointDerivative
    from linkDH_computing import linkDH_computing
    from lexicOrder_data import lexicOrder_data
    from jacobianLinear_build_jointDerivative import jacobianLinear_build_jointDerivative
    from jointSpaceJacobians_jointDerivative import jointSpaceJacobians_jointDerivative
    from jacobianLinearCoupling_build import jacobianLinearCoupling_build
    from generalizedInertiaMatrix_nArm_blocksBuild import generalizedInertiaMatrix_nArm_blocksBuild
    from baseFrame_baseDerivative import baseFrame_baseDerivative
    from generalizedInertiaMatrix_jointDerivative import generalizedInertiaMatrix_jointDerivative
    

    
        ## COORDINATE SYSTEMS ASSEMBLING
    inertialRB_joint,inertialRB_link,fixedRB_wrtBase_joint,fixedRB_wrtBase_link = robotFrames_updating(joint_angle,base_pos,base_angle,
                                                                                J2CM_linkLength,CM2J_linkLength,fixedRB_jointRot_1,b_0,n_link,n_arm)
     
        ## RIGIDY BODY POSITIONS
    CMPos_inert,CMPos_wrtBase,linkPosInert_wrtBase,jointPosInert_wrtBase,linkPosInert,jointPosInert,linAng_EE_chain = linkPositionStruct_computing(
                                                                                n_link,base_pos,inertialRB_link,inertialRB_joint,mass_struct,n_arm)  

    
        ## inertia correction for inertia tensors
    
    inertiaTensor_inertial = inertiaTensorInertial_computing(inertialRB_link,inertiaTensor_struct,n_link,n_arm)
    
    
    ## JACOBIANS 
    
    # [joint space]
    jointAxis_struct,jacobianLinearManip_struct,jacobianAngularManip_struct,jacobianLinear_coupling,jacobianAngular_coupling = jointSpaceJacobians_computing(
                                                                                linkPosInert_wrtBase,inertialRB_link,inertialRB_joint,inertiaTensor_inertial,
                                                                                mass_struct,n_link,n_arm)

    # [task space]
    jacobTask_joint,jacobTask_base = taskSpaceJacobians_computing(joint_telemetry_vel,jointAxis_struct,inertialRB_link,inertialRB_joint,
                                                                  jacobianAngularManip_struct,jointPosInert_wrtBase,jointPosInert,n_link,n_arm)

    
    
    ## LINK'S VELOCITIES
    
    linVel_link,linVel_joint,angVel_link = linkVelocity_computing(mass_struct,base_pos,base_linVel,base_angVel,jointPosInert,linkPosInert,joint_telemetry,
                                                                  joint_telemetry_ant,joint_telemetry_vel,jointAxis_struct,n_link,n_arm,Tati)


    ## DYNAMIC MATRICES [joint space]
    
    # GENERALIZED INERTIA MATRIX
    (H_genInert,H0_inertiaBase,H0_inv,H0m_inertiaCoupling_blocks,H0m_inertiaCoupling,H0m_inv,Hm_inertManip,Hs_inertiaMatrix_aboutBase,
     H_genInert_blocks,Hm_inertManip_augm) = generalizedInertiaMat_build(n_arm,n_link,linkPosInert_wrtBase,CMPos_wrtBase,inertiaTensor_inertial,
                                                                    mass_struct,jacobianLinearManip_struct,jacobianAngularManip_struct,
                                                                    jacobianLinear_coupling,jacobianAngular_coupling)
    
    
    
    # NON-INERTIA MATRIX
    
    # CENTRIPETAL MATRIX (time derivative)
    (Hm_inertManip_dt,H0_inertiaBase_dt,H0m_inertiaCoupling_dt,Hs_dt,H0m_inertiaCoupling_blocks_dt,H_genInert_blocks_dt,H_genInert_dt,linkPosInert_wrtBase_dt,
    inertiaTensor_inertial_dt) = generalizedInertiaMatrix_timeDerivative(H0_inv,H0m_inertiaCoupling_blocks,base_linVel,linkPosInert_wrtBase,mass_struct,
                                                                        jacobianAngularManip_struct,jacobianLinearManip_struct,n_link,n_arm,jointAxis_struct,
                                                                        joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,Tati,base_angVel,inertialRB_joint,
                                                                        inertialRB_link,inertiaTensor_inertial,inertiaTensor_struct,linVel_joint,linVel_link)
    

    # CORIOLLIS MATRIX (joint derivative)
    (Hm_inertManip_dq,H0m_inertiaCoupling_blocks_dq,H0m_inertiaCoupling_dq,H0_inertiaBase_dq,H_genInert_blocks_dq_loc,H_genInert_dq,H_genInert_coriollis,
     baseJacobian_J0_dq,inertialRB_joint_dq,inertialRB_joint_dq_numeric,momentum_coriollis) = generalizedInertiaMatrix_jointDerivative(joint_telemetry_vel,
                                                                               H0m_inertiaCoupling_blocks,linkPosInert_wrtBase,inertiaTensor_inertial,
                                                                               jacobianAngularManip_struct,jacobianLinearManip_struct,mass_struct,n_link,n_arm,
                                                                               fixedRB_wrtBase_joint,fixedRB_wrtBase_link,inertialRB_joint,inertialRB_link,
                                                                               joint_telemetry,J2CM_linkLength,CM2J_linkLength,inertiaTensor_struct,jointAxis_struct,
                                                                               base_pos,base_angle,H0_inv,H0m_inertiaCoupling,fixedRB_jointRot_1,b_0,x0_dq,
                                                                               robot_momentum) 
    
    # CORIOLLIS MATRIX (joint derivative) [dq null, to control]
    (Hm_inertManip_dq_tc,H0m_inertiaCoupling_blocks_dq_tc,H0m_inertiaCoupling_dq_tc,H0_inertiaBase_dq_tc,H_genInert_blocks_dq_loc_tc,H_genInert_dq,H_genInert_coriollis_tc,
    baseJacobian_J0_dq_tc,inertialRB_joint_dq_tc,inertialRB_joint_dq_numeric_tc,momentum_coriollis_tc) = generalizedInertiaMatrix_jointDerivative(joint_telemetry_vel,
                                                                                H0m_inertiaCoupling_blocks,linkPosInert_wrtBase,inertiaTensor_inertial,jacobianAngularManip_struct,
                                                                                jacobianLinearManip_struct,mass_struct,n_link,n_arm,fixedRB_wrtBase_joint,fixedRB_wrtBase_link,
                                                                                inertialRB_joint,inertialRB_link,joint_telemetry,J2CM_linkLength,CM2J_linkLength,inertiaTensor_struct,
                                                                                jointAxis_struct,base_pos,base_angle,H0_inv,H0m_inertiaCoupling,fixedRB_jointRot_1,b_0,
                                                                                0*x0_dq,robot_momentum) 
    
    
    # BASE DERIVATIVE
    
    inertialBase_dx0 = baseFrame_baseDerivative(base_angle)
    
    inertialRB_joint_dx0 = np.zeros((4,4,n_link.max()+1,n_arm+1,6))
    inertialRB_link_dx0 = np.zeros((4,4,n_link.max(),n_arm+1,6))
    
    
    for i_x0 in range(6): 
        for i_arm in range(n_arm): 
            for i_joint in range(n_link[i_arm]+1): 
                inertialRB_joint_dx0[:,:,i_joint,i_arm+1,i_x0] = np.matmul(inertialBase_dx0[:,:,i_x0],fixedRB_wrtBase_joint[:,:,i_joint,i_arm+1])
    
    for i_x0 in range(6): 
        for i_arm in range(n_arm): 
            for i_joint in range(n_link[i_arm]): 
                inertialRB_link_dx0[:,:,i_joint,i_arm+1,i_x0] = np.matmul(inertialBase_dx0[:,:,i_x0],fixedRB_wrtBase_link[:,:,i_joint,i_arm+1])
    
    
    
    # joint vector
    jointPosInert_dx0 = np.zeros((3,n_link.max()+1,n_arm,6))
    
   
    for i_x0 in range(6):
            for i_arm in range(n_arm): 
                for i_joint in range(n_link[i_arm]+1): 
        
                    jointPosInert_dx0[:,i_joint,i_arm,i_x0] = inertialRB_joint_dx0[0:3,3,i_joint,i_arm+1,i_x0]
    
    # link vector
    linkPosInert_dx0 = np.zeros((3,n_link.max(),n_arm,6))
    
    for i_x0 in range(6):
        for i_arm in range(n_arm): 
                for i_link in range(n_link[i_arm]): 
        
                    linkPosInert_dx0[:,i_link,i_arm,i_x0] = inertialRB_link_dx0[0:3,3,i_link,i_arm+1,i_x0]
    
        
    # INERTIA TENSOR
    
    inertiaTensor_inertial_dx0 = np.zeros((3,3,n_link.max(),n_arm+1,6))
    
    for i_x0 in range(6): 
            for i_arm in range(n_arm): 
                
                for i_link in range(n_link[i_arm]): 
                        
                    inertiaTensor_inertial_dx0[:,:,i_link,i_arm+1,i_x0] = np.matmul((inertialRB_link_dx0[0:3,0:3,i_link,i_arm+1,i_x0]),np.matmul(inertiaTensor_struct[:,:,i_link,i_arm+1],
                                              np.transpose(inertialRB_link[0:3,0:3,i_link,i_arm+1]))) 
                    
                    
                    inertiaTensor_inertial_dx0[:,:,i_link,i_arm+1,i_x0] += np.matmul((inertialRB_link[0:3,0:3,i_link,i_arm+1]),np.matmul(inertiaTensor_struct[:,:,i_link,i_arm+1],
                                              np.transpose(inertialRB_link_dx0[0:3,0:3,i_link,i_arm+1,i_x0])))
            
        
            inertiaTensor_inertial_dx0[:,:,0,0,i_x0] = np.matmul((inertialRB_joint_dx0[0:3,0:3,0,0,i_x0]),np.matmul(inertiaTensor_struct[:,:,0,0],np.transpose(inertialRB_joint[0:3,0:3,0,0]))) 
            inertiaTensor_inertial_dx0[:,:,0,0,i_x0] += np.matmul((inertialRB_joint[0:3,0:3,0,0]),np.matmul(inertiaTensor_struct[:,:,0,0],np.transpose(inertialRB_joint_dx0[0:3,0:3,0,0,i_x0])))
    
    
    # JACOBIANS

    # angular
    jointAxis_struct_dx0 = np.zeros((3,n_link.max(),n_arm,6))
    jacobianAngularManip_struct_dx0 = np.zeros((3,n_link.max(),n_link.max(),n_arm,6)) 
    jacobianLinearManip_struct_dx0 = np.zeros((3,n_link.max(),n_link.max(),n_arm,6)) 
    
     
    for i_x0 in range(6):         
            for i_arm in range(n_arm): 
        
                jointAxis_struct_dx0[:,:,i_arm,i_x0] = jointAxis_computing(n_link[i_arm],inertialRB_joint_dx0[:,:,:,i_arm+1,i_x0]) # joint axis
                jacobianAngularManip_struct_dx0[:,:,:,i_arm,i_x0] = jacobianAngular_build(jointAxis_struct_dx0[:,:,i_arm,i_x0],n_link[i_arm]) 
                
                jacobianLinearManip_struct_dx0[:,:,:,i_arm,i_x0] = jacobianLinear_build_jointDerivative(jointAxis_struct[:,:,i_arm],inertialRB_link[:,:,:,i_arm+1],
                                              inertialRB_joint[:,:,:,i_arm+1],jointAxis_struct_dx0[:,:,i_arm,i_x0],n_link[i_arm],0,jointPosInert_dx0[:,:,i_arm,i_x0],linkPosInert_dx0[:,:,i_arm,i_x0])  


        
        
     # MANIPULATOR MATRIX
    Hm_inertManip_dx0 = np.zeros((n_link.max(),n_link.max(),n_arm,6))
    Hm_inertManip_augm_dx0 = np.zeros((n_link.max()*n_arm,n_link.max()*n_arm,6))
    
    
    for i_x0 in range(6):      
             for i_arm in range(n_arm): 
                 for i_link in range(n_link[i_arm]):
                 
                     # angular
                     Hm_inertManip_dx0[:,:,i_arm,i_x0] += np.matmul(np.transpose(jacobianAngularManip_struct_dx0[:,:,i_link,i_arm,i_x0]),np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],
                                      jacobianAngularManip_struct[:,:,i_link,i_arm]))
                     
                     
                     Hm_inertManip_dx0[:,:,i_arm,i_x0] += np.matmul(np.transpose(jacobianAngularManip_struct[:,:,i_link,i_arm]),np.matmul(inertiaTensor_inertial_dx0[:,:,i_link,i_arm+1,i_x0],
                                      jacobianAngularManip_struct[:,:,i_link,i_arm]))
                     
                     Hm_inertManip_dx0[:,:,i_arm,i_x0] += np.matmul(np.transpose(jacobianAngularManip_struct[:,:,i_link,i_arm]),np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],
                                      jacobianAngularManip_struct_dx0[:,:,i_link,i_arm,i_x0]))
         
                     # linear
                     Hm_inertManip_dx0[:,:,i_arm,i_x0] += mass_struct[i_link,i_arm+1] * np.matmul(np.transpose(jacobianLinearManip_struct_dx0[:,:,i_link,i_arm,i_x0]),jacobianLinearManip_struct[:,:,i_link,i_arm])
                     Hm_inertManip_dx0[:,:,i_arm,i_x0] += mass_struct[i_link,i_arm+1] * np.matmul(np.transpose(jacobianLinearManip_struct[:,:,i_link,i_arm]),jacobianLinearManip_struct_dx0[:,:,i_link,i_arm,i_x0])
            
    for i_x0 in range(6): 
        for i_arm in range(n_arm): 
            Hm_inertManip_augm_dx0[sum(n_link[0:i_arm]):sum(n_link[0:i_arm+1]),sum(n_link[0:i_arm]):sum(n_link[0:i_arm+1]),i_x0] = Hm_inertManip_dx0[:,:,i_arm,i_x0]
        
    
     # COUPLING MATRIX
     
    H0m_inertiaCoupling_blocks_dx0 = np.zeros((6,n_link.max(),n_arm,6))
    jacobianLinear_coupling_dx0 = np.zeros((3,n_link.max(),n_arm,6))
    jacobianAngular_coupling_dx0 = np.zeros((3,n_link.max(),n_arm,6))
    
     
     # coupling linear jacobian 
    for i_x0 in range(6):
         for i_arm in range(n_arm): 
                 
                 jacobianLinear_coupling_dx0[:,:,i_arm,i_x0] = jacobianLinearCoupling_build(n_link[i_arm],jacobianLinearManip_struct_dx0[:,:,:,i_arm,i_x0],mass_struct[:,i_arm+1]) 
                 
     # coupling angular jacobian        
     
    for i_x0 in range(6):
     
             for i_arm in range(n_arm): 
                 
                 for i_link in range(n_link[i_arm]): 
                     
                     jacobianAngular_coupling_dx0[:,:,i_arm,i_x0] += np.matmul(inertiaTensor_inertial_dx0[:,:,i_link,i_arm+1,i_x0],jacobianAngularManip_struct[:,:,i_link,i_arm])
                     jacobianAngular_coupling_dx0[:,:,i_arm,i_x0] += np.matmul(inertiaTensor_inertial[:,:,i_link,i_arm+1],jacobianAngularManip_struct_dx0[:,:,i_link,i_arm,i_x0])
                     jacobianAngular_coupling_dx0[:,:,i_arm,i_x0] += mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_dx0[:,i_link,i_arm,i_x0]),jacobianLinearManip_struct[:,:,i_link,i_arm])
                     jacobianAngular_coupling_dx0[:,:,i_arm,i_x0] += mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]),jacobianLinearManip_struct_dx0[:,:,i_link,i_arm,i_x0])
                     
                     
                 H0m_inertiaCoupling_blocks_dx0[:,:,i_arm,i_x0] = np.array([np.vstack((jacobianLinear_coupling_dx0[:,:,i_arm,i_x0], jacobianAngular_coupling_dx0[:,:,i_arm,i_x0]))]) 

     
    H0m_inertiaCoupling_dx0 = np.zeros((6,n_link.max()*n_arm,6))
     
    for i_x0 in range(6):
             H0m_inertiaCoupling_dx0_loc = np.transpose(H0m_inertiaCoupling_blocks_dx0[:,:,0,i_x0])
            
             
             for i_arm in range(1,n_arm): 
                H0m_inertiaCoupling_dx0_loc = np.vstack((H0m_inertiaCoupling_dx0_loc, np.transpose(H0m_inertiaCoupling_blocks_dx0[:,:,i_arm,i_x0])))
             H0m_inertiaCoupling_dx0_loc = np.transpose(H0m_inertiaCoupling_dx0_loc)

             H0m_inertiaCoupling_dx0[:,:,i_x0] = H0m_inertiaCoupling_dx0_loc.copy()

    
    
    # BASE MATRIX

    H0_inertiaBase_dx0 = np.zeros((6,6,6)) 
    

    for i_x0 in range(6): 
           Hs_dx0 = np.zeros((3,3))
           H0_cm = np.zeros((3,3))
                    
           for i_arm in range(n_arm):
                 
                 for i_link in range(n_link[i_arm]): 
                   
                     Hs_dx0 += inertiaTensor_inertial_dx0[:,:,i_link,i_arm+1,i_x0]
                     Hs_dx0 += -mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_dx0[:,i_link,i_arm,i_x0]), skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]))
                     Hs_dx0 += -mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]), skewSymmetricMat_build(linkPosInert_dx0[:,i_link,i_arm,i_x0]))
                     
                     
                     H0_cm += mass_struct[i_link,i_arm+1] * skewSymmetricMat_build(linkPosInert_dx0[:,i_link,i_arm,i_x0])
                  
           H0_inertiaBase_dx0[:,:,i_x0] = np.vstack((np.hstack((np.zeros((3,3)), -H0_cm)), np.hstack((H0_cm, Hs_dx0)) ))                     
                    
           
           
    # BASE CONTROL MODEL
    J0_jacobBase = -np.matmul(H0_inv,H0m_inertiaCoupling); J0_inv = np.linalg.pinv(J0_jacobBase)
    
    J0_x0_star = np.zeros((n_link.max()*n_arm,n_link.max()*n_arm,6))
    for i_x0 in range(6):
        J0_x0_star[:,:,i_x0] = np.matmul(H0m_inv,(np.matmul(H0_inv,H0m_inertiaCoupling_dx0[:,:,i_x0]) - np.matmul(H0_inertiaBase_dx0[:,:,i_x0],J0_jacobBase)))
    
    # 
    H_0_m_star = np.zeros((6,6,6))
    for i_x0 in range(6):
        H_0_m_star[:,:,i_x0] = np.matmul(np.matmul(np.transpose(J0_inv), Hm_inertManip_augm_dx0[:,:,i_x0] - (np.matmul(np.transpose(J0_x0_star[:,:,i_x0]),Hm_inertManip_augm) + 
                               np.matmul(Hm_inertManip_augm,np.transpose(J0_x0_star[:,:,i_x0])))), J0_inv) - H0_inertiaBase_dx0[:,:,i_x0]                                                            
    
    
    ## GENERALIZED JACOBIAN [task space]
    generalized_jacobian_blocks = np.zeros((6,n_link.max(),n_arm,n_arm))
    
    
    for i_line in range(n_arm): 
        for i_column in range(n_arm): 
            
            if(i_line == i_column): 
                        
                generalized_jacobian_blocks[:,:,i_line,i_line] = jacobTask_joint[:,:,i_line] - np.matmul(np.matmul(jacobTask_base[:,:,i_line], (H0_inv)), H0m_inertiaCoupling_blocks[:,:,i_line]) 
            else:
                    
                generalized_jacobian_blocks[:,:,i_line,i_column] = -np.matmul(np.matmul(jacobTask_base[:,:,i_line], H0_inv), H0m_inertiaCoupling_blocks[:,:,i_column]) 
                
    
    
    for i_line in range(n_arm): 
        for i_column in range(n_arm): 
            
                if(i_column == 0): 
                    generalized_jacobian_line = generalized_jacobian_blocks[:,:,i_line,i_column].copy()
                    
                else:
                   
                    generalized_jacobian_line = np.hstack((generalized_jacobian_line,generalized_jacobian_blocks[:,:,i_line,i_column]))
                
                
                
                
        if(i_line == 0): 
            generalized_jacobian = generalized_jacobian_line.copy()
        else:
            generalized_jacobian = np.vstack((generalized_jacobian,generalized_jacobian_line))
    
    
    # momentum component
    
    for i_lines in range(np.size(jacobTask_base,2)):
        if(i_lines == 0): 
            kinematTransf_momentumTerm = np.matmul(jacobTask_base[:,:,i_lines],np.matmul(H0_inv,robot_momentum)).reshape(-1,1)
            
        else:
            kinematTransf_momentumTerm = np.vstack((kinematTransf_momentumTerm,np.matmul(jacobTask_base[:,:,i_lines],np.matmul(H0_inv,robot_momentum)).reshape(-1,1)))
    
    
    kinematTransf_momentumTerm = kinematTransf_momentumTerm.reshape(-1) 
    
    
    return (inertialRB_joint,jacobTask_joint,jacobTask_base,CMPos_inert,H_genInert,H0_inertiaBase,H0_inv,H0m_inertiaCoupling,H0m_inertiaCoupling_blocks,Hm_inertManip,generalized_jacobian,
            jointAxis_struct,linkPosInert_wrtBase,jointPosInert_wrtBase,linkPosInert,jointPosInert,linAng_EE_chain,Hm_inertManip_dt,H0_inertiaBase_dt,linkPosInert_wrtBase_dt,
            inertiaTensor_inertial_dt,inertiaTensor_inertial,Hs_inertiaMatrix_aboutBase,Hs_dt,H0m_inertiaCoupling_dt,H0m_inertiaCoupling_blocks_dt,H_genInert_blocks_dt,
            H_genInert_blocks,H_genInert_dt,H_genInert_dq,H_genInert_coriollis,H_genInert_coriollis_tc,baseJacobian_J0_dq,inertialRB_joint_dq,inertialRB_joint_dq_numeric, momentum_coriollis, 
            momentum_coriollis_tc, kinematTransf_momentumTerm)
    