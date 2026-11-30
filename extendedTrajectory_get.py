def extendedTrajectory_get(joint_telemetry_init,linAng_EE_init,linAng_EE_setpoint,linAng_EE_trj,n_link,n_arm,t_sm,Tati,n_itr,flg_internalTask,i_it,flgControl_struct): 
    
    import numpy as np; import math
    
    from multipleTrajectory_localInput import multipleTrajectory_localInput
    from spaceJointTrajectory_get import spaceJointTrajectory_get
    from spaceTaskTrajectory_get import spaceTaskTrajectory_get


    extendedTraject_JS,extendedTraject_TS_lin,extendedTraject_TS_ang = multipleTrajectory_localInput(n_link,n_arm)


    if(flg_internalTask == 1 and i_it == 1): 
        extendedTraject_TS_lin = np.zeros((3,n_arm,2)) 
        extendedTraject_TS_ang = np.zeros((3,n_arm,2)) 
        
        extendedTraject_TS_lin[0:2,0:n_arm,1] = linAng_EE_setpoint[0:2,0:n_arm]
        extendedTraject_TS_ang[2,0:n_arm,1] = 0*(180/math.pi)*linAng_EE_setpoint[5,0:n_arm]
    # import sys; sys.exit(0)    
    
    joint_telemetry_init = joint_telemetry_init * 180/math.pi 
    
    for i_arm in range(n_arm):     
        extendedTraject_JS[:,i_arm,0] = joint_telemetry_init[:,i_arm] # initial point, arm i
       
    extendedTraject_TS_lin[0:2,0:n_arm,0] = linAng_EE_init[0:2,0:n_arm]
    extendedTraject_TS_ang[2,0:n_arm,0] = (180/math.pi)*linAng_EE_init[5,0:n_arm] 


    nPoint_extTrj = len(extendedTraject_JS[0,0,:]) # number of points 
     
        
    if(flgControl_struct[4] == 2): # variation setpoint
      
            
        for i in range(0,nPoint_extTrj-1,2): 
          
            #for i_arm in range(n_arm): 
                #for i_link in range(n_link[i_arm]): 
    
                    #if(jointAngle_sweepDistrib[i_link,i_arm] == 0): # static joint
    
                        #extendedTraject_JS[i_link,i_arm,i+1] = 0
           
            
            extendedTraject_JS[:,:,i+1] = extendedTraject_JS[:,:,i+1] + extendedTraject_JS[:,:,i]

        
    n_int = int(np.ceil(t_sm/Tati))
    
    trajectRefPos_JS = np.zeros((n_link.max(),n_itr*(nPoint_extTrj-1),n_arm))
    trajectRefPos_JS_perArm = np.zeros((n_link.max(),n_itr))
    trajectRefPos_JS_piece_perArm = np.zeros((n_link.max(),n_itr))
    
    linTrajectRefPos_TS = np.zeros((3,n_itr*(nPoint_extTrj-1),n_arm))
    angTrajectRefPos_TS = np.zeros((3,n_itr*(nPoint_extTrj-1),n_arm))

    linTrajectRefPos_TS_perArm = np.zeros((3,n_itr))
    angTrajectRefPos_TS_perArm = np.zeros((3,n_itr))
    linTrajectRefPos_TS_piece_perArm = np.zeros((3,n_itr))
    angTrajectRefPos_TS_piece_perArm = np.zeros((3,n_itr))
    
    
    for i_extTrj in range(nPoint_extTrj-1):
    
    
    # PIECE TRAJECTORY (time task)
    
        # joint-space
        trajectRefPos_JS_piece,trajectRefAccel_JS_piece = spaceJointTrajectory_get(extendedTraject_JS[:,:,i_extTrj],extendedTraject_JS[:,:,i_extTrj+1],t_sm,Tati,n_link,n_arm)
        
        
        
        # task-space
        linTrajectRefPos_TS_piece,angTrajectRefPos_TS_piece,linTrajectRefAccel_TS_piece,angTrajectRefAccel_TS_piece = spaceTaskTrajectory_get(t_sm,Tati,n_link,extendedTraject_TS_lin[:,:,i_extTrj],extendedTraject_TS_ang[:,:,i_extTrj],
                                                                                                                                              extendedTraject_TS_lin[:,:,i_extTrj+1],extendedTraject_TS_ang[:,:,i_extTrj+1],n_arm) 



        # multiple trajectory build @ joint space
        
        
        for i_arm in range(n_arm):
        
            if(i_extTrj == 0):
                trajectRefPos_JS[:,0:n_itr,i_arm] = trajectRefPos_JS_piece[:,0:n_itr,i_arm]; 
             
            else:
               

                for i in range(n_itr):
                    trajectRefPos_JS_perArm[:,i] = trajectRefPos_JS[:,i,i_arm] 
                    trajectRefPos_JS_piece_perArm[:,i] = trajectRefPos_JS_piece[:,i,i_arm] 
                
                
                concat_data = np.hstack((trajectRefPos_JS_perArm,trajectRefPos_JS_piece_perArm))
                
                
                trajectRefPos_JS[0:np.shape(concat_data)[0],0:np.shape(concat_data)[1],i_arm] = concat_data
               

        
      # multiple trajectory build @ task space
        
        for i_arm in range(n_arm):
        
            if(i_extTrj == 0):
                
                linTrajectRefPos_TS[:,0:n_itr,i_arm] = linTrajectRefPos_TS_piece[:,:,i_arm]
                angTrajectRefPos_TS[:,0:n_itr,i_arm] = angTrajectRefPos_TS_piece[:,:,i_arm] 
               
            else:
      
                for i in range(n_itr): 
                    linTrajectRefPos_TS_perArm[:,i] = linTrajectRefPos_TS[:,i,i_arm] 
                    angTrajectRefPos_TS_perArm[:,i] = angTrajectRefPos_TS[:,i,i_arm] 
                 
                    
                    linTrajectRefPos_TS_piece_perArm[:,i] = linTrajectRefPos_TS_piece[:,i,i_arm] 
                    angTrajectRefPos_TS_piece_perArm[:,i] = angTrajectRefPos_TS_piece[:,i,i_arm] 
                    
                
                lin_concat_data = np.hstack((linTrajectRefPos_TS_perArm,linTrajectRefPos_TS_piece_perArm))
                ang_concat_data = np.hstack((angTrajectRefPos_TS_perArm,angTrajectRefPos_TS_piece_perArm))
        
      
                #linTrajectRefPos_TS[0:np.shape(lin_concat_data)[0],0:np.shape(lin_concat_data)[1],i_arm] = lin_concat_data
                #angTrajectRefPos_TS[0:np.shape(ang_concat_data)[0],0:np.shape(ang_concat_data)[1],i_arm] = ang_concat_data



    

    # HIGHER-ORDER DERIVATIVES 
    
    # @ joint space
    n_itr = len(trajectRefPos_JS[0,:,0]) 
    
    trajectRefAccel_JS = np.zeros((n_link.max(),n_itr,n_arm)) 
    for i_arm in range(n_arm):
        for i_data in range(2,len(trajectRefPos_JS[0,:,0])):
        
            trajectRefAccel_JS[:,i_data,i_arm] = (1/Tati**2) * (trajectRefPos_JS[:,i_data,i_arm] - 2*trajectRefPos_JS[:,i_data-1,i_arm] + trajectRefPos_JS[:,i_data-2,i_arm]) 
        
    
    
    if(i_it == 1): 
        for i_arm in range(n_arm): 
            for i_axis in range(2): 
                linTrajectRefPos_TS[i_axis,:,i_arm] = linAng_EE_trj[i_axis,i_arm,:]
            angTrajectRefPos_TS[2,:,i_arm] = linAng_EE_trj[5,i_arm,:]
        
    
        
    # @ task space
    n_itr = len(linTrajectRefPos_TS[1,:,1]) 
    
    linTrajectRefVel_TS = np.zeros((3,n_itr,n_arm)) 
    angTrajectRefVel_TS = np.zeros((3,n_itr,n_arm)) 
    
    linTrajectRefAccel_TS = np.zeros((3,n_itr,n_arm)) 
    angTrajectRefAccel_TS = np.zeros((3,n_itr,n_arm)) 
   
    for i_arm in range(n_arm): 
       
        for i_data in range(1,len(trajectRefPos_JS[0,:,0])): 
        
            
            linTrajectRefVel_TS[:,i_data,i_arm] = (1/Tati) * (linTrajectRefPos_TS[:,i_data,i_arm] - linTrajectRefPos_TS[:,i_data-1,i_arm]) 
            angTrajectRefVel_TS[:,i_data,i_arm] = (1/Tati) * (angTrajectRefPos_TS[:,i_data,i_arm] - angTrajectRefPos_TS[:,i_data-1,i_arm]) 
   
    
    
    for i_arm in range(n_arm): 
       
        for i_data in range(2,len(trajectRefPos_JS[0,:,0])): 
        
            
            linTrajectRefAccel_TS[:,i_data,i_arm] = (1/Tati**2) * (linTrajectRefPos_TS[:,i_data,i_arm] - 2*linTrajectRefPos_TS[:,i_data-1,i_arm] + linTrajectRefPos_TS[:,i_data-2,i_arm]) 
            angTrajectRefAccel_TS[:,i_data,i_arm] = (1/Tati**2) * (angTrajectRefPos_TS[:,i_data,i_arm] - 2*angTrajectRefPos_TS[:,i_data-1,i_arm] + angTrajectRefPos_TS[:,i_data-2,i_arm]) 
        
        
    return trajectRefPos_JS,trajectRefAccel_JS,linTrajectRefPos_TS,angTrajectRefPos_TS,linTrajectRefVel_TS,angTrajectRefVel_TS,linTrajectRefAccel_TS,angTrajectRefAccel_TS,n_itr