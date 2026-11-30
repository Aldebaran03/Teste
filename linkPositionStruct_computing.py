def linkPositionStruct_computing(n_link,base_pos,inertialRB_link,inertialRB_joint,mass_struct,n_arm):
        
    import numpy as np
    from telemetryEE_computing import telemetryEE_computing
    
    sum_posCM = np.zeros(3)
    linkPosInert_wrtBase = np.zeros((3,n_link.max(),n_arm))
    jointPosInert_wrtBase = np.zeros((3,n_link.max()+1,n_arm)) 
    
    linkPosInert = np.zeros((3,n_link.max(),n_arm)) 
    jointPosInert = np.zeros((3,n_link.max()+1,n_arm))
    
    for i_arm in range(n_arm):
    
        ##  link-position w.r.t base
        
        for i_link in range(n_link[i_arm]): 
            
            
            linkPosInert_wrtBase[:,i_link,i_arm] = inertialRB_link[0:3,3,i_link,i_arm+1] - base_pos.reshape(1,-1)
           
            jointPosInert_wrtBase[:,i_link,i_arm] = inertialRB_joint[0:3,3,i_link,i_arm+1] - base_pos.reshape(1,-1)
            
            linkPosInert[:,i_link,i_arm] = inertialRB_link[0:3,3,i_link,i_arm+1] 
            jointPosInert[:,i_link,i_arm] = inertialRB_joint[0:3,3,i_link,i_arm+1] 
            
            
            
        jointPosInert_wrtBase[:,n_link[i_arm],i_arm] = inertialRB_joint[0:3,3,n_link[i_arm],i_arm+1] - base_pos.reshape(1,-1) 
        
        #print('mat: ' + str(inertialRB_joint[0:3,3,n_link[i_arm],i_arm+1]))
        #print(' ' )
        #print('base:' + str(base_pos.reshape(1,-1)))
        #print('---')
        #import time; time.sleep(1)
        
        jointPosInert[:,n_link[i_arm],i_arm] = inertialRB_joint[0:3,3,n_link[i_arm],i_arm+1].copy()
    

        # CM position computing (mass-weighted position sum)
        for i_link in range(n_link[i_arm]):
    
             sum_posCM = sum_posCM + mass_struct[i_link,i_arm+1]*linkPosInert_wrtBase[:,i_link,i_arm] 
      #        sum_posCM = sum_posCM + mass_struct[i_link,i_arm+1]*linkPosInert[:,i_link,i_arm] 

        
    ## CM position
    
    CMPos_inert = np.transpose(base_pos) + (1/sum(sum(mass_struct))) * sum_posCM # CM-position (w.r.t inertial frame)
    # CMPos_inert = mass_struct[0,0] * np.transpose(base_pos) + sum_posCM
    
    
    CMPos_wrtBase = CMPos_inert - np.transpose(base_pos) # CM-position (w.r.t base frame)

    # end-effector
    
    linAng_EE_chain = np.zeros((6,n_arm))
    for i_arm in range(n_arm):
    
        inertialRB_joint_loc = inertialRB_joint[:,:,:,i_arm+1]
    
        pos_EE,ang_EE = telemetryEE_computing(inertialRB_joint_loc)
        
        linAng_EE_chain[0:2,i_arm] = pos_EE 
        linAng_EE_chain[5,i_arm] = ang_EE
    
    

    return CMPos_inert,CMPos_wrtBase,linkPosInert_wrtBase,jointPosInert_wrtBase,linkPosInert,jointPosInert,linAng_EE_chain
