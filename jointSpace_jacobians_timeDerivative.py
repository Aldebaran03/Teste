def jointSpace_jacobians_timeDerivative(base_linVel,n_link,n_arm,jointAxis_struct,joint_telemetry,joint_telemetry_ant,joint_telemetry_vel,Tati,base_angVel,inertialRB_joint,inertialRB_link,inertiaTensor_inertial,inertiaTensor_struct,linVel_joint,linVel_link):
    
    import numpy as np
    from skewSymmetricMat_build import skewSymmetricMat_build
    from jointAxis_computing import jointAxis_computing
    from jacobianAngular_build import jacobianAngular_build
    from jacobianLinear_build_timeDerivative import jacobianLinear_build_timeDerivative
    from validateModel_joint_derivative import validateModel_joint_derivative
    
    # LINK DERIVATIVE
    
    
    linkPosInert_wrtBase_dt = np.zeros(np.shape(linVel_link))
    for i_arm in range(n_arm): 
        for i_link in range(n_link[i_arm]): 
            linkPosInert_wrtBase_dt[:,i_link,i_arm] = linVel_link[:,i_link,i_arm] - base_linVel
    
    
    
    
    wVel_jointFrame = np.zeros((3,n_link.max()+1,n_arm))
    inertialRB_rot_joint_dt = np.zeros((3,3,n_link.max()+1,n_arm+1)); inertialRB_rot_link_dt = np.zeros((3,3,n_link.max(),n_arm+1))
    
    # rotation matrices
    
    # joint
    for i_arm in range(n_arm): 
        
        for i_joint in range(n_link[i_arm]+1): 
            
            sum_jointAnt = np.zeros(3)
            
            for i_loc in range(i_joint): 
                #sum_jointAnt += jointAxis_struct[:,i_loc,i_arm] * (joint_telemetry[i_loc,i_arm] - joint_telemetry_ant[i_loc,i_arm])/Tati
                sum_jointAnt += jointAxis_struct[:,i_loc,i_arm] * (joint_telemetry_vel[i_loc,i_arm])/Tati
                
            wVel_jointFrame[:,i_joint,i_arm] = base_angVel + sum_jointAnt
        
        
            inertialRB_rot_joint_dt[:,:,i_joint,i_arm+1] = np.matmul(skewSymmetricMat_build(wVel_jointFrame[:,i_joint,i_arm]),inertialRB_joint[0:3,0:3,i_joint,i_arm+1])
          
    inertialRB_rot_joint_dt[0:3,0:3,0,0] = np.matmul(skewSymmetricMat_build(base_angVel),inertialRB_joint[0:3,0:3,0,0]) 
    
    # link
    for i_arm in range(n_arm): 
        
        for i_joint in range(n_link[i_arm]): 
            inertialRB_rot_link_dt[:,:,i_joint,i_arm+1] = inertialRB_rot_joint_dt[:,:,i_joint+1,i_arm+1]

    
    # inertia tensor
    
    inertiaTensor_inertial_dt = np.zeros(np.shape(inertiaTensor_inertial))
    for i_arm in range(n_arm): 
        
        for i_link in range(n_link[i_arm]): 
                
            inertiaTensor_inertial_dt[:,:,i_link,i_arm+1] = np.matmul((inertialRB_rot_link_dt[:,:,i_link,i_arm+1]),np.matmul(inertiaTensor_struct[:,:,i_link,i_arm+1],np.transpose(inertialRB_link[0:3,0:3,i_link,i_arm+1]))) + np.matmul((inertialRB_link[0:3,0:3,i_link,i_arm+1]),np.matmul(inertiaTensor_struct[:,:,i_link,i_arm+1],np.transpose(inertialRB_rot_link_dt[:,:,i_link,i_arm+1])))
            # inertiaTensor_inertial_dt[:,:,i_link,i_arm+1] += np.matmul((inertialRB_link[0:3,0:3,i_link,i_arm+1]),np.matmul(inertiaTensor_struct[:,:,i_link,i_arm+1],np.transpose(inertialRB_rot_link_dt[:,:,i_link,i_arm+1])))
    
        
    #print(inertiaTensor_struct[:,:,0,0])
    inertiaTensor_inertial_dt[:,:,0,0] = np.matmul((inertialRB_rot_joint_dt[:,:,0,0]),np.matmul(inertiaTensor_struct[:,:,0,0],np.transpose(inertialRB_joint[0:3,0:3,0,0])))  + np.matmul((inertialRB_joint[0:3,0:3,0,0]),np.matmul(inertiaTensor_struct[:,:,0,0],np.transpose(inertialRB_rot_joint_dt[:,:,0,0])))
    # inertiaTensor_inertial_dt[:,:,0,0] += np.matmul((inertialRB_joint[0:3,0:3,0,0]),np.matmul(inertiaTensor_struct[:,:,0,0],np.transpose(inertialRB_rot_joint_dt[:,:,0,0])))
    
    # position vectors
    
    jointPosInert_dt = linVel_joint
    linkPosInert_dt = linVel_link
    
  
    # jacobians
  
    # angular
    jointAxis_struct_dt = np.zeros(np.shape(jointAxis_struct))
    jacobianAngularManip_struct_dt = np.zeros((3,n_link.max(),n_link.max(),n_arm)) 
    jacobianLinearManip_struct_dt = np.zeros((3,n_link.max(),n_link.max(),n_arm)) 
    
    for i_arm in range(n_arm): 
    
        jointAxis_struct_dt[:,:,i_arm] = jointAxis_computing(n_link[i_arm],inertialRB_rot_joint_dt[:,:,:,i_arm+1]) # joint axis

        jacobianAngularManip_struct_dt[:,:,:,i_arm] = jacobianAngular_build(jointAxis_struct_dt[:,:,i_arm],n_link[i_arm]) 
        
        jacobianLinearManip_struct_dt[:,:,:,i_arm] = jacobianLinear_build_timeDerivative(jointAxis_struct[:,:,i_arm],inertialRB_link[:,:,:,i_arm+1],inertialRB_joint[:,:,:,i_arm+1],jointAxis_struct_dt[:,:,i_arm],n_link[i_arm],0,jointPosInert_dt[:,:,i_arm],linkPosInert_dt[:,:,i_arm])  





    return inertialRB_rot_link_dt,inertialRB_rot_joint_dt,jointAxis_struct_dt,jacobianAngularManip_struct_dt,jacobianLinearManip_struct_dt,inertiaTensor_inertial_dt,linkPosInert_wrtBase_dt


