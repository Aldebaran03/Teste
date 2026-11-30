def robotFrames_updating(joint_angle,base_pos,base_angle,J2CM_linkLength,CM2J_linkLength,fixedRB_jointRot_1,b_0,n_link,n_arm): 
    
    import numpy as np    
    from eulerAngles_ZYX import eulerAngles_ZYX; from frameBuild_rigidBody import frameBuild_rigidBody; from frameBuild_inertial import frameBuild_inertial
        
    # PRE-ALLOCATION AND INITIALIZATION
    inertialRB_joint = np.zeros((4,4,max(n_link)+1,n_arm + 1)) 
    inertialRB_link = np.zeros((4,4,max(n_link),n_arm + 1)) 
    
    fixedRB_joint = np.zeros((4,4,max(n_link)+1,n_arm + 1))
    fixedRB_link = np.zeros((4,4,max(n_link),n_arm + 1))
    
    fixedRB_wrtBase_joint = np.zeros((4,4,max(n_link)+1,n_arm + 1))
    fixedRB_wrtBase_link = np.zeros((4,4,max(n_link),n_arm + 1))
    
    
    # robotic base
    
    inertialBase_jointRot,x_rot,y_rot,z_rot = eulerAngles_ZYX(base_angle[0],base_angle[1],base_angle[2]) 
    
   # inertialBase_joint = np.array[[inertialBase_jointRot, base_pos],[np.zeros(1,3),1]] 
    
    inertialBase_joint = np.vstack((np.hstack((inertialBase_jointRot,base_pos.reshape(-1,1))), np.hstack((np.zeros((1,3)), np.array(1).reshape(-1,1)))))
   
    inertialBase_link = inertialBase_joint.copy() 
    
    inertialRB_joint[:,:,0,0] = inertialBase_joint.copy() 
    inertialRB_link[:,:,0,0] = inertialBase_link.copy()
    
    fixedRB_wrtBase_joint[:,:,0,0] = np.vstack((np.hstack((np.eye(3),base_pos.reshape(-1,1))), np.hstack((np.zeros((1,3)), np.array(1).reshape(-1,1)))))
    fixedRB_wrtBase_link[:,:,0,0] = np.vstack((np.hstack((np.eye(3),base_pos.reshape(-1,1))), np.hstack((np.zeros((1,3)), np.array(1).reshape(-1,1)))))
  
    

     
    ## 
    #sign_arm = [1,-1,-1,-1]
    sign_arm = np.sign( np.array(b_0[0,:]) + 1e-7).astype(int)
    
    for i_arm in range(n_arm):
    
           
        # FIXED-BODY FRAMES
           
            fixedRB_joint_loc,fixedRB_link_loc = frameBuild_rigidBody(sign_arm[i_arm],n_link[i_arm],joint_angle[:,i_arm],J2CM_linkLength[:,i_arm],CM2J_linkLength[:,i_arm],fixedRB_jointRot_1[:,:,i_arm],b_0[:,i_arm]) 
            
            
        # INERTIAL FRAMES
            inertialRB_joint_loc = np.zeros((4,4,max(n_link)+1))
            inertialRB_link_loc = np.zeros((4,4,max(n_link)))
            
            fixedRB_wrtBase_joint_loc = np.zeros((4,4,max(n_link)+1))
            fixedRB_wrtBase_link_loc = np.zeros((4,4,max(n_link)))
            
        
            inertialRB_joint_loc[:,:,0] = np.matmul(inertialBase_joint, fixedRB_joint_loc[:,:,0])
            fixedRB_wrtBase_joint_loc[:,:,0] = fixedRB_joint_loc[:,:,0]
            
            
            inertialRB_joint_loc,inertialRB_link_loc = frameBuild_inertial(n_link[i_arm],fixedRB_joint_loc,fixedRB_link_loc,inertialRB_joint_loc,inertialRB_link_loc)
            fixedRB_wrtBase_joint_loc,fixedRB_wrtBase_link_loc = frameBuild_inertial(n_link[i_arm],fixedRB_joint_loc,fixedRB_link_loc,fixedRB_wrtBase_joint_loc,fixedRB_wrtBase_link_loc)
            
            
            fixedRB_joint[:,:,0:n_link[i_arm]+1,i_arm+1] = fixedRB_joint_loc 
            fixedRB_link[:,:,0:n_link[i_arm],i_arm+1] = fixedRB_link_loc
        
            inertialRB_joint[:,:,0:n_link[i_arm]+1,i_arm+1] = inertialRB_joint_loc
            inertialRB_link[:,:,:,i_arm+1] = inertialRB_link_loc 
            
            fixedRB_wrtBase_joint[:,:,0:n_link[i_arm]+1,i_arm+1] = fixedRB_wrtBase_joint_loc
            fixedRB_wrtBase_link[:,:,:,i_arm+1] = fixedRB_wrtBase_link_loc 
            
    return inertialRB_joint,inertialRB_link,fixedRB_wrtBase_joint,fixedRB_wrtBase_link
