def generalizedInertiaMatrix_timeDerivative(H0_inv,H0m_inertiaCoupling_blocks,base_linVel,linkPosInert_wrtBase,mass_struct,jacobianAngularManip_struct,jacobianLinearManip_struct,n_link,n_arm,jointAxis_struct,joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,Tati,base_angVel,inertialRB_joint,inertialRB_link,inertiaTensor_inertial,inertiaTensor_struct,linVel_joint,linVel_link): 
    
    import numpy as np
    
    from jointSpace_jacobians_timeDerivative import jointSpace_jacobians_timeDerivative
    from inertiaManipMatrix_timeDerivative import inertiaManipMatrix_timeDerivative
    from inertiaBaseMatrix_timeDerivative import inertiaBaseMatrix_timeDerivative
    from inertiaCouplingMatrix_timeDerivative import inertiaCouplingMatrix_timeDerivative
    from generalizedInertiaMatrix_nArm_blocksBuild import generalizedInertiaMatrix_nArm_blocksBuild
    # jacobians
    
    inertialRB_rot_link_dt,inertialRB_rot_joint_dt,jointAxis_struct_dt,jacobianAngularManip_struct_dt,jacobianLinearManip_struct_dt,inertiaTensor_inertial_dt,linkPosInert_wrtBase_dt = jointSpace_jacobians_timeDerivative(base_linVel,n_link,n_arm,jointAxis_struct,joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,Tati,base_angVel,inertialRB_joint,inertialRB_link,inertiaTensor_inertial,inertiaTensor_struct,linVel_joint,linVel_link)
    
    # manipulator inertia matrix
    Hm_inertManip_dt = inertiaManipMatrix_timeDerivative(mass_struct,n_link,n_arm,jacobianAngularManip_struct,inertiaTensor_inertial,jacobianLinearManip_struct,jacobianAngularManip_struct_dt,inertiaTensor_inertial_dt,jacobianLinearManip_struct_dt)
        
    # base matrix
    H0_inertiaBase_dt,Hs_dt = inertiaBaseMatrix_timeDerivative(linVel_link,n_arm,n_link,base_linVel,linkPosInert_wrtBase,linkPosInert_wrtBase_dt,inertiaTensor_inertial_dt,mass_struct)
    

    # coupling matrix
    H0m_inertiaCoupling_dt,H0m_inertiaCoupling_blocks_dt = inertiaCouplingMatrix_timeDerivative(n_arm,n_link,jacobianLinearManip_struct_dt,jacobianLinearManip_struct,mass_struct,inertiaTensor_inertial,jacobianAngularManip_struct,linkPosInert_wrtBase,inertiaTensor_inertial_dt,jacobianAngularManip_struct_dt,linkPosInert_wrtBase_dt) 
                
    
    
    # generalized inertia matrix
    H_genInert_blocks_dt = np.zeros((n_link.max(),n_link.max(),n_arm,n_arm))
   
    for i_line in range(n_arm): 
        for i_column in range(n_arm): 
            
            count_loc = np.zeros((n_link.max(),n_link.max()))
            
            if(i_line == i_column): 
                count_loc += Hm_inertManip_dt[:,:,i_line]
                count_loc += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks_dt[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_line])
                count_loc += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks_dt[:,:,i_line])
                count_loc += np.matmul(np.matmul(np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0_inertiaBase_dt),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_line])
         
            else:
                count_loc += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks_dt[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_column])
                count_loc += -np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0m_inertiaCoupling_blocks_dt[:,:,i_column])
                count_loc += np.matmul(np.matmul(np.matmul(np.matmul(np.transpose(H0m_inertiaCoupling_blocks[:,:,i_line]),H0_inv),H0_inertiaBase_dt),H0_inv),H0m_inertiaCoupling_blocks[:,:,i_column])
         
            H_genInert_blocks_dt[:,:,i_line,i_column] = count_loc
    
    H_genInert_dt = generalizedInertiaMatrix_nArm_blocksBuild(H_genInert_blocks_dt,n_arm)




    return Hm_inertManip_dt,H0_inertiaBase_dt,H0m_inertiaCoupling_dt,Hs_dt,H0m_inertiaCoupling_blocks_dt,H_genInert_blocks_dt,H_genInert_dt,linkPosInert_wrtBase_dt,inertiaTensor_inertial_dt