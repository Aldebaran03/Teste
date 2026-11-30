def initialize_model(jointAngle_init,jointDeriv_init,base_angle,base_pos,J2CM_linkLength,CM2J_linkLength,mass_struct,fixedRB_jointRot_1,b_0,Tati,n_link,n_arm,n_itr): 
    
    import numpy as np
    
    from eulerAngles_ZYX import eulerAngles_ZYX
    from frameBuild_rigidBody import frameBuild_rigidBody
    from frameBuild_inertial import frameBuild_inertial
    from telemetryEE_computing import telemetryEE_computing
    from linkPositionStruct_computing import linkPositionStruct_computing
    
    ## 
    
    base_telemetry = np.zeros((6,n_itr))
    linAng_EE_strg = np.zeros((6,n_arm,n_itr)) 
    
    CMPos_inert_strg = np.zeros((3,n_itr))
    joint_telemetry = np.zeros((n_link.max(),n_arm,n_itr)) 
    joint_telemetry_vel = np.zeros((n_link.max(),n_arm,n_itr))
    joint_telemetry_accel = np.zeros((n_link.max(),n_arm,n_itr))
    
    
    fixedRB_joint = np.zeros((4,4,n_link.max()+1,n_arm+1))
    fixedRB_link = np.zeros((4,4,n_link.max()+1,n_arm+1))
    inertialRB_joint_loc = np.zeros((4,4,n_link.max()+1)); inertialRB_link_loc = np.zeros((4,4,n_link.max()+1))
    inertialRB_joint = np.zeros((4,4,n_link.max()+1,n_arm+1)); inertialRB_link = np.zeros((4,4,n_link.max()+1,n_arm+1))


    ## base
    base_telemetry[:,0] = np.hstack((np.transpose(base_pos), np.transpose(base_angle))) 
    base_telemetry[:,1] = np.hstack((np.transpose(base_pos), np.transpose(base_angle))) 
    
    inertialBase_jointRot,rot_x,rot_y,rot_z = eulerAngles_ZYX(base_angle[0],base_angle[1],base_angle[2]) 
      
    inertialBase_joint = np.vstack((np.hstack((inertialBase_jointRot,base_pos)), np.hstack((np.zeros((1,3)), np.array(1).reshape(-1,1)))))
    
    #sign_arm = [1,1,-1,-1]
    sign_arm = np.sign( np.array(b_0[0,:]) + 1e-7).astype(int)
    
    for i_arm in range(n_arm): 
        
        joint_telemetry[:,i_arm,1] = jointAngle_init[:,i_arm] - jointDeriv_init[:,i_arm]*Tati 
        joint_telemetry[:,i_arm,0] = jointAngle_init[:,i_arm]
  
        #joint_telemetry_vel[:,i_arm,0] = jointAngle_init[:,i_arm] - jointDeriv_init[:,i_arm]*Tati   
        joint_telemetry_vel[:,i_arm,0] = jointDeriv_init[:,i_arm]   
        
  
    ## FRAMES
    # FIXED-BODY FRAMES
        fixedRB_joint_loc,fixedRB_link_loc = frameBuild_rigidBody(sign_arm[i_arm],n_link[i_arm],joint_telemetry[:,i_arm,0],J2CM_linkLength[:,i_arm],CM2J_linkLength[:,i_arm],fixedRB_jointRot_1[:,:,i_arm],b_0[:,i_arm]) 

   
        inertialRB_joint_loc[:,:,0] = np.matmul(inertialBase_joint, fixedRB_joint_loc[:,:,0])
        inertialRB_link_loc[:,:,0] = np.matmul(inertialBase_joint, fixedRB_link_loc[:,:,0])
   
   
        inertialRB_joint_loc,inertialRB_link_loc = frameBuild_inertial(n_link[i_arm],fixedRB_joint_loc,fixedRB_link_loc,inertialRB_joint_loc,inertialRB_link_loc) 
 
   
    ## END-EFFECTOR
        pos_EE,ang_EE = telemetryEE_computing(inertialRB_joint_loc)
        
        linAng_EE_strg[0:2,i_arm,0] = pos_EE 
        linAng_EE_strg[5,i_arm,0] = ang_EE 
    
        
        ## DATA STORAGE

        fixedRB_joint[:,:,0:n_link[i_arm]+1,i_arm+1] = fixedRB_joint_loc 
        fixedRB_link[:,:,0:n_link[i_arm],i_arm+1] = fixedRB_link_loc
    
        inertialRB_joint[:,:,0:n_link[i_arm]+1,i_arm+1] = inertialRB_joint_loc
        inertialRB_link[:,:,:,i_arm+1] = inertialRB_link_loc
        
    
        
## RIGIDY BODY POSITIONS
    CMPos_inert,CMPos_wrtBase,linkPosInert_wrtBase,jointPosInert_wrtBase,linkPosInert,jointPosInert,linAng_EE_chain = linkPositionStruct_computing(n_link,base_pos,inertialRB_link,inertialRB_joint,mass_struct,n_arm)    
   

    linAng_EE_strg[:,:,1] = linAng_EE_strg[:,:,0]  
    CMPos_inert_strg[:,0] = CMPos_inert;



    return base_telemetry,joint_telemetry,joint_telemetry_vel,joint_telemetry_accel,linAng_EE_strg,CMPos_inert_strg