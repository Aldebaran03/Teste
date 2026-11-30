def frameBuild_rigidBody(sign_arm,n_link,joint_angle,J2CM_linkLength,CM2J_linkLength,fixedRB_jointRot_1,b_0):
    
    import numpy as np
    from linkDH_computing import linkDH_computing
    
    fixedRB_joint = np.zeros((4,4,n_link.max()+1)); # joint frame i-1 w.r.t i
    fixedRB_link = np.zeros((4,4,n_link.max())); # link frame i w.r.t joint frame i
    
    
    fixedRB_joint[:,:,0] = np.vstack((np.hstack((fixedRB_jointRot_1,b_0.reshape(-1,1))),np.hstack((np.zeros((1,3)),np.array(1).reshape(-1,1))))) 
    
    
    #  joint
    for i_joint in range(1,n_link+1): 
        
        # DH-transformation
        
        
        fixedRB_joint[:,:,i_joint] = linkDH_computing(joint_angle[i_joint-1],0,0,sign_arm*(J2CM_linkLength[i_joint-1] + CM2J_linkLength[i_joint-1])) 
        
    
    
    # link
    
    for i_link in range(n_link):
        
        # DH-transformation
        
        fixedRB_link[:,:,i_link] = linkDH_computing(joint_angle[i_link],0,0,sign_arm*J2CM_linkLength[i_link]) 
    
    
    
    
    return fixedRB_joint,fixedRB_link