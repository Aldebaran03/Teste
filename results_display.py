def results_display(cond_data_strg,CMPos_inert_strg,base_telemetry_strg,joint_telemetry_strg,joint_telemetry_vel_strg,
                    joint_telemetry_accel_strg,trajectRefPos_JS,linAng_EE_strg,linAng_EE_chain_strg,linTrajectRefPos_TS,
                    angTrajectRefPos_TS,controlSignal_torque_strg,errorL2_cv,overallcv_L2_perArm,overallcv_L2,n_arm,n_link,n_itr,t_sm,
                    flgControl_struct,flgDisp_struct,jacob_kinematError_strg, kjc_perAxis, kjc_perArm, kjc_overall,robot_momentum,
                    angVel_joint_strg,linVel_joint_strg,linVel_link_strg,angVel_EE_diff,controlledVar_TS):
    
    import numpy as np
    import matplotlib.pyplot as plt
    import math
    
    axis_linear = [0,1]; axis_angular = [5] 
    
    # DATA UNPACKING
    t_vec = np.linspace(0,t_sm,n_itr)
    
    ## GRAPHS
    plt.close('all')
    
    # robot momentum
    
    legend_axis = ['x_axis','y-axis','z-axis','x_axis','y-axis','z-axis']

    if flgDisp_struct[0,7] == 1:
        
        plt.figure()
        for i in range(0,3):
            plt.plot(t_vec,robot_momentum[i,:],'x-',label=legend_axis[i])
        plt.xlabel('Time (sec)')
        plt.grid()
        plt.title('Net linear momentum')
        plt.ylabel('kg.m/s')
        plt.legend()
        
        plt.figure()
        for i in range(3,6):
            plt.plot(t_vec,robot_momentum[i,:],'x-',label=legend_axis[i])
        plt.xlabel('Time (sec)')
        plt.grid()
        plt.title('Net angular momentum')
        plt.ylabel('kg.m²/s')
        plt.legend()
        
            
    # inversion condition number of jacobian
    
    if(flgDisp_struct[2,3] == 1): 
        plt.figure()
        plt.plot(t_vec[3:-1],cond_data_strg[3:-1],'x-')
        plt.grid()
        plt.title('singularity condition')
        plt.xlabel('Time (sec.)')
        plt.ylabel('cond')
        
        '''
        plt.figure()
        plt.plot(t_vec[3:-1],cond_deriv[3:-1,-1],'x-')
        plt.grid()
        plt.title('cond derivative')
        plt.xlabel('Time (sec.)')
        plt.ylabel('cond')
        '''
    
    # jacobian kinematic consistency
    
    
    # time
    if(flgDisp_struct[3,3] == 1): 
        
        # linear 
        
        axis_list_translat = [0,1]; legend_list_translat = ['x-axis','y-axis']
        
        for i_arm in range(n_arm):
            plt.figure()
                
            for i_axis in range(len(axis_list_translat)): 
                
                plt.plot(t_vec,jacob_kinematError_strg[axis_list_translat[i_axis],i_arm,:],label=legend_list_translat[i_axis])
            plt.grid()
            plt.legend()
            plt.xlabel('Time (sec.)')
            plt.ylabel('Telemetry [m]')
            plt.title('[KJC @ arm ' + str(i_arm+1) + '] linear position')
            
        
        
        # angular
        
        axis_list_rotat = [5]; legend_list_rotat = ['z-axis']
        
        for i_arm in range(n_arm):
            plt.figure()
                
            for i_axis in range(len(axis_list_rotat)): 
                
                plt.plot(t_vec,(180/math.pi) * jacob_kinematError_strg[axis_list_rotat[i_axis],i_arm,:],label=legend_list_rotat[i_axis])
            plt.grid()
            plt.legend()
            plt.xlabel('Time (sec.)')
            plt.ylabel('Telemetry [deg]')
            plt.title('[KJC @ arm ' + str(i_arm+1) + '] angular position')
            
        
     # space
     
    if(flgDisp_struct[4,3] == 1): 
         
        for i_arm in range(n_arm):
            plt.figure()
            plt.plot(jacob_kinematError_strg[0,i_arm,:], jacob_kinematError_strg[1,i_arm,:])
            plt.plot(jacob_kinematError_strg[0,i_arm,0], jacob_kinematError_strg[1,i_arm,0],'x',label='start')
            plt.plot(jacob_kinematError_strg[0,i_arm,-1], jacob_kinematError_strg[1,i_arm,-1],'o',label='end')
            
            plt.grid()
            plt.xlabel('x-axis (m)')
            plt.ylabel('y-axis (m)')
            plt.title('[KJC @ arm ' + str(i_arm+1) + '] linear position')
    

               
# JOINT ANGULAR TELEMETRY

    if(flgDisp_struct[0,0] == 1 or flgDisp_struct[0,1] == 1 or flgDisp_struct[0,2] == 1): 
    
        for i_arm in range(n_arm): 
            
            joint_telemetry_loc = np.zeros((n_link.max(),n_itr)) 
            trajectRefPos_JS_loc = np.zeros((n_link.max(),n_itr))
            
            
            
            for i_data in range(n_itr): 
        
                joint_telemetry_loc[0:n_link[i_arm],i_data] = (180/math.pi)*joint_telemetry_strg[0:n_link[i_arm],i_arm,i_data] 
                trajectRefPos_JS_loc[0:n_link[i_arm],i_data] = (180/math.pi)*trajectRefPos_JS[0:n_link[i_arm],i_data,i_arm]


            if(flgDisp_struct[0,0] == 1):  
                plt.figure()
                for i_joint in range(n_link[i_arm]): 
                    plt.plot(t_vec,joint_telemetry_loc[i_joint,:],label=' joint ' + str(i_joint+1))
                    if(flgDisp_struct[0,1] == 1):
                        
                        if flgControl_struct[2] == 1:
                            plt.plot(t_vec,trajectRefPos_JS_loc[i_joint,:],'--')
                        
                plt.legend()
                plt.grid()
                plt.xlabel('Time (sec.)')
                plt.ylabel('Telemetry [deg.]')    
                plt.title('[joint space @ arm ' + str(i_arm+1) + '] angular position')


            if(flgDisp_struct[0,1] == 1 and flgDisp_struct[0,0] == 0):  
                plt.figure()
                for i_joint in range(n_link[i_arm]): 
                    plt.plot(t_vec,trajectRefPos_JS_loc[i_joint,:],label=' joint ' + str(i_joint+1))
                plt.legend()
                plt.grid()
                plt.xlabel('Time (sec.)')
                plt.ylabel('Telemetry [deg.]')    
                plt.title('[joint space @ arm ' + str(i_arm+1) + '] angular position reference')


                           
            if(flgDisp_struct[0,2] == 1):  
                plt.figure()
                for i_joint in range(n_link[i_arm]): 
                    plt.plot(t_vec,trajectRefPos_JS_loc[i_joint,:] - joint_telemetry_loc[i_joint,:],label=' joint ' + str(i_joint+1))
                plt.legend()
                plt.grid()
                plt.xlabel('Time (sec.)')
                plt.ylabel('Telemetry [deg.]')    
                plt.title('[joint space @ arm ' + str(i_arm+1) + '] angular position error')



#                if(flgControl_struct[3] == 3): # show joint reference
 #                   plt.plot(t_vec,trajectRefPos_JS_loc[i_joint,:],'--',label=' joint ' + str(i_joint))
                     
            

    if(flgDisp_struct[1,0] == 1): 
    
        for i_arm in range(n_arm): 
                
                joint_telemetry_vel_loc = np.zeros((n_link.max(),n_itr)) 
                
                for i_data in range(n_itr): 
            
                    joint_telemetry_vel_loc[0:n_link[i_arm],i_data] = (180/math.pi)*joint_telemetry_vel_strg[0:n_link[i_arm],i_arm,i_data] 
                 
    
                if(flgDisp_struct[0,0] == 1):  
                    plt.figure()
                    for i_joint in range(n_link[i_arm]): 
                        plt.plot(t_vec,joint_telemetry_vel_loc[i_joint,:],label=' joint ' + str(i_joint+1))
                            
                    plt.legend()
                    plt.grid()
                    plt.xlabel('Time (sec.)')
                    plt.ylabel('Telemetry [deg./s]')    
                    plt.title('[joint space @ arm ' + str(i_arm+1) + '] angular velocity')
    
    if(flgDisp_struct[2,0] == 1): 
    
        for i_arm in range(n_arm): 
                
                joint_telemetry_accel_loc = np.zeros((n_link.max(),n_itr)) 
                
                for i_data in range(n_itr): 
            
                    joint_telemetry_accel_loc[0:n_link[i_arm],i_data] = (180/math.pi)*joint_telemetry_accel_strg[0:n_link[i_arm],i_arm,i_data] 
                 
    
                if(flgDisp_struct[0,0] == 1):  
                    plt.figure()
                    for i_joint in range(n_link[i_arm]): 
                        plt.plot(t_vec,joint_telemetry_accel_loc[i_joint,:],label=' joint ' + str(i_joint+1))
                            
                    plt.legend()
                    plt.grid()
                    plt.xlabel('Time (sec.)')
                    plt.ylabel('Telemetry [deg./s²]')    
                    plt.title('[joint space @ arm ' + str(i_arm+1) + '] angular acceleration')
    
    
    

# END-EFFECTOR TELEMETRY

# X-Y
    if(flgDisp_struct[4,5] == 1 or flgDisp_struct[2,6] == 1): 
     
          
        for i_arm in range(n_arm): 
            
            linPos_EE_loc = np.zeros((2,n_itr))
            linPos_EE_chain_loc = np.zeros((2,n_itr))
            
            linTrajectRefPos_TS_loc = np.zeros((2,n_itr)) 
            
        
            for i_data in range(n_itr):
                linPos_EE_loc[0:2,i_data] = linAng_EE_strg[0:2,i_arm,i_data] 
                linPos_EE_chain_loc[0:2,i_data] = linAng_EE_chain_strg[0:2,i_arm,i_data] 
                
                linTrajectRefPos_TS_loc[0:2,i_data] = linTrajectRefPos_TS[0:2,i_data,i_arm] 
        
        
            plt.figure() 
            plt.plot(linPos_EE_loc[0,0],linPos_EE_loc[1,0],'o',label='start')
            plt.plot(linPos_EE_loc[0,-1],linPos_EE_loc[1,-1],'x',label='end')
            plt.plot(linPos_EE_loc[0,:],linPos_EE_loc[1,:],label='jacobian')
            # plt.plot(linPos_EE_chain_loc[0,:],linPos_EE_chain_loc[1,:],'x-',label='dir. kin.')
            
            
            #if(flgControl_struct[2] != 3): # show task reference
            #     plt.plot(linTrajectRefPos_TS_loc[0,:],linTrajectRefPos_TS_loc[1,:],'--')
            
            plt.grid()
            plt.legend()
       
            plt.xlabel('x-axis (m.)')
            plt.ylabel('y-axis (m.)')    
            plt.title('[task space @ arm ' + str(i_arm+1) + '] x-y EE linear position ')
            #plt.xlim([(linAng_EE_strg[0,:,:]).min(), (linAng_EE_strg[0,:,:]).max()])
            #plt.ylim([(linAng_EE_strg[1,:,:]).min(), (linAng_EE_strg[1,:,:]).max()])
            
            
            
            if(flgDisp_struct[2,6] == 1): 
                plt.figure()
                plt.plot(linTrajectRefPos_TS_loc[0,:] - linPos_EE_loc[0,:],linTrajectRefPos_TS_loc[1,:] - linPos_EE_loc[1,:])
                plt.grid()    
                plt.xlabel('x-axis (m.)')
                plt.ylabel('y-axis (m.)')    
                plt.plot(linTrajectRefPos_TS_loc[0,0] - linPos_EE_loc[0,0],linTrajectRefPos_TS_loc[1,0] - linPos_EE_loc[1,0],'o',label='start')
                plt.plot(linTrajectRefPos_TS_loc[0,-1] - linPos_EE_loc[0,-1],linTrajectRefPos_TS_loc[1,-1] - linPos_EE_loc[1,-1],'x',label='end')
                plt.legend()
                plt.title('[task space @ arm ' + str(i_arm+1) + '] x-y EE linear position error')
                    
                
            
      

# X-Y overlap
    if(flgDisp_struct[5,5] == 1):
    
          
        for i_arm in range(n_arm): 
        
            linPos_EE_loc = np.zeros(2,n_itr); 
            linTrajectRefPos_TS_loc = np.zeros(2,n_itr); 
            
            for i_data in range(n_itr): 
                linPos_EE_loc[0:2,i_data] = linAng_EE_strg[0:2,i_arm,i_data] 
                linTrajectRefPos_TS_loc[0:2,i_data] = linTrajectRefPos_TS[0:2,i_data,i_arm] 
        
    
            plt.figure()
            plt.plot(linPos_EE_loc[0,1],linPos_EE_loc[1,1],'o')
            plt.plot(linPos_EE_loc[0,-1],linPos_EE_loc[1,-1],'x')
            
            plt.plot(linPos_EE_loc[0,:],linPos_EE_loc[1,:])
            
            #if(flgControl_struct[2] != 3): # show task reference
            #    plt.plot(linTrajectRefPos_TS_loc[0,:],linTrajectRefPos_TS_loc[1,:],'--')
             
            plt.grid()
            
            plt.xlabel('x-axis (m.)')
            plt.ylabel('y-axis (m.)')    
            plt.xlim([(linAng_EE_strg[0,:,:]).min(), (linAng_EE_strg[0,:,:]).max()])
            plt.ylim([(linAng_EE_strg[1,:,:]).min(), (linAng_EE_strg[1,:,:]).max()])
            plt.title('[task space] x-y EE linear position ')
             
            
                
# END-EFFECTORS, POSITION, TIME
    error_ee_perAxis = np.zeros((3,n_arm))

# linear


    if(flgDisp_struct[0,5] == 1 or flgDisp_struct[1,5] == 1 or flgDisp_struct[0,6] == 1): 
        
        legend_axis = ['x-axis','y-axis','z-axis']
    
        for i_arm in range(n_arm): 
                    
            linPos_EE_loc = np.zeros((2,n_itr)) 
            linTrajectRefPos_TS_loc = np.zeros((2,n_itr)) 
            
            linPos_EE_chain_loc = np.zeros((2,n_itr))
            
            
            for i_data in range(n_itr):
                for i_axis in range(len(axis_linear)):
                    
                    linPos_EE_loc[i_axis,i_data] = linAng_EE_strg[axis_linear[i_axis],i_arm,i_data] 
                    linPos_EE_chain_loc[i_axis,i_data] = linAng_EE_chain_strg[axis_linear[i_axis],i_arm,i_data] 
                    
                    linTrajectRefPos_TS_loc[i_axis,i_data] = linTrajectRefPos_TS[axis_linear[i_axis],i_data,i_arm] 
            
            for i_axis in range(2):
           
                plt.figure()
            #     for i_axis in range(2):
                plt.plot(t_vec,linPos_EE_loc[i_axis,:],label=legend_axis[i_axis])
                # if(flgControl_struct[2] != 3): # show task reference
                if(flgControl_struct[2] == 1 or (flgControl_struct[2] == 2 and flgControl_struct[5] == 0)): # show task reference
                    
                       if controlledVar_TS[axis_linear[i_axis],i_arm] == 1:
                           plt.plot(t_vec,linTrajectRefPos_TS_loc[i_axis,:],'--', label=legend_axis[i_axis] +  ' (ref.)')
             
                # plt.plot(t_vec,linPos_EE_chain_loc[i_axis,:],label=legend_axis[i_axis] + ' (dir. kin)')
                    
                    #if(flgControl_struct[2] != 3): # show task reference
                    #    plt.plot(t_vec,linTrajectRefPos_TS_loc[i_axis,:],'--', label=legend_axis[i_axis] +  ' (ref.)')
             
                
                plt.grid()     
                plt.legend()
                plt.xlabel('Time (sec.)')
                plt.ylabel('telemetry [m]')    
                plt.title('[task space @ arm ' + str(i_arm+1) + '] EE linear position ')       
                
            if flgControl_struct[2] != 3:
                
                legend_axis = ['x-axis','y-axis']
                if(flgDisp_struct[0,6] == 1): 
                    plt.figure()
                    
                    for i_axis_error in range(len(axis_linear)):
                        if controlledVar_TS[axis_linear[i_axis],i_arm] == 1:
                            plt.plot(t_vec,linTrajectRefPos_TS_loc[axis_linear[i_axis],:] - linPos_EE_loc[axis_linear[i_axis],:],label=axis_linear[i_axis])
                    # plt.plot(t_vec,linTrajectRefPos_TS_loc[1,:] - linPos_EE_loc[1,:],label='y-axis')
                    plt.grid()
                    plt.legend()
                    plt.xlabel('Time (sec)')
                    plt.ylabel('telemetry [m]')    
                    plt.title('[task space @ arm ' + str(i_arm+1) + '] EE linear position error')       
                   
            error_ee_perAxis[0,i_arm] = np.sqrt(( sum( (linTrajectRefPos_TS_loc[0,:] - linPos_EE_loc[0,:])**2) / n_itr))
            error_ee_perAxis[1,i_arm] = np.sqrt(( sum( (linTrajectRefPos_TS_loc[1,:] - linPos_EE_loc[1,:])**2) / n_itr))

# angular
    if(flgDisp_struct[0,5] == 1): 
    
        for i_arm in range(n_arm): 
            
            angPos_EE_loc = np.zeros((2,n_itr))
            angTrajectRefPos_TS_loc = np.zeros((2,n_itr)) 
            
            for i_data in range(n_itr): 
                for i_axis in range(len(axis_angular)): 
                    angPos_EE_loc[i_axis,i_data] = (180/math.pi)*linAng_EE_strg[axis_angular[i_axis],i_arm,i_data]
                    angTrajectRefPos_TS_loc[i_axis,i_data] = (180/math.pi)*angTrajectRefPos_TS[axis_angular[i_axis]-3,i_data,i_arm] 
            
            plt.figure()
            for i_axis in range(1):
                plt.plot(t_vec,angPos_EE_loc[i_axis,:],label='z-axis')
                # if(flgControl_struct[2] != 3): # show task reference
                if(flgControl_struct[2] == 1): # show task reference
                    
                    if controlledVar_TS[axis_angular[i_axis],i_arm] == 1:
                        plt.plot(t_vec,angTrajectRefPos_TS_loc[i_axis,:],'--',label='z-axis (ref.)')
                
            plt.grid()
            plt.xlabel('Time (sec.)')
            plt.ylabel('telemetry [deg.]')    
            plt.title('[task space @ arm ' + str(i_arm+1) + '] EE angular position ')
            plt.legend()    
    
             
            if(flgDisp_struct[1,6] == 1): 
                plt.figure()
                plt.plot(t_vec,(angTrajectRefPos_TS_loc[0,:] - angPos_EE_loc[0,:]),label='z-axis')
                plt.grid()
                plt.legend()
                plt.xlabel('Time (sec)')
                plt.ylabel('telemetry [deg]')    
                plt.title('[task space @ arm ' + str(i_arm+1) + '] EE angular position error')       
            
            error_ee_perAxis[2,i_arm] = np.sqrt(( sum( (angTrajectRefPos_TS_loc[0,:] - angPos_EE_loc[0,:])**2) / n_itr))
            
            
            error_ee_perAxis[2,i_arm] = np.sqrt((sum(angTrajectRefPos_TS_loc[0,:] - angPos_EE_loc[0,:]) ** 2))
    
            
    
# END-EFFECTORS, VELOCITY, TIME


# angular
    if(flgDisp_struct[2,5] == 1): 
    
        for i_arm in range(n_arm): 
            
            angVel_EE_loc = np.zeros((2,n_itr))
            
            for i_data in range(n_itr): 
                for i_axis in range(1): 
                    angVel_EE_loc[i_axis,i_data] = (180/math.pi)*angVel_joint_strg[2+i_axis,-1,i_arm,i_data]
           
            if flgControl_struct[2] == 2 and flgControl_struct[5] == 1:
                
                for i_axis in range(1):
                    
                    
                    plt.figure()
                    
                    plt.plot(t_vec,angVel_EE_loc[i_axis,:],label='z-axis')
                    if controlledVar_TS[5 + i_axis,i_arm] == 1:
                        
                        plt.plot(t_vec,np.zeros(len(t_vec)),'--')
                    
                    plt.grid()
                    plt.xlabel('Time (sec.)')
                    plt.ylabel('telemetry [deg/s]')    
                    plt.title('[task space @ arm ' + str(i_arm+1) + '] EE angular velocity ')
                    plt.legend()    

                    
            else:
                    
                plt.figure()
                for i_axis in range(1):
                    plt.plot(t_vec,angVel_EE_loc[i_axis,:],label='z-axis')
                    
                plt.grid()
                plt.xlabel('Time (sec.)')
                plt.ylabel('telemetry [deg/s]')    
                plt.title('[task space @ arm ' + str(i_arm+1) + '] EE angular velocity ')
                plt.legend()    

# linear
            
    if(flgDisp_struct[3,5] == 1): 
        legend_axis = ['x-axis','y-axis','z-axis']
    
        for i_arm in range(n_arm): 
            
            linVel_EE_loc = np.zeros((2,n_itr))
            
            for i_data in range(n_itr): 
                for i_axis in range(2): 
                    linVel_EE_loc[i_axis,i_data] = linVel_joint_strg[i_axis,-1,i_arm,i_data]
            
            
            if flgControl_struct[2] == 2 and flgControl_struct[5] == 1:
                
                for i_axis in range(2):
                    
                    
                    plt.figure()
                    
                    plt.plot(t_vec,linVel_EE_loc[i_axis,:],label=legend_axis[i_axis])
                    if controlledVar_TS[i_axis,i_arm] == 1:    
                        plt.plot(t_vec,np.zeros(len(t_vec)),'--')
                    
                    plt.grid()
                    plt.xlabel('Time (sec.)')
                    plt.ylabel('telemetry [deg/s]')    
                    plt.title('[task space @ arm ' + str(i_arm+1) + '] EE linear velocity ')
                    plt.legend()    
            else:
                
                        
                plt.figure()
                for i_axis in range(2):
                    plt.plot(t_vec,linVel_EE_loc[i_axis,:],label=legend_axis[i_axis])
                    # plt.plot(t_vec,(180/math.pi) * angVel_EE_diff[5 + i_axis,i_arm,:],'--',label='z-axis, diff')
                    
                    #if(flgControl_struct[2] != 3): # show task reference
                    #    plt.plot(t_vec,angTrajectRefPos_TS_loc[i_axis,:],'--',label='z-axis (ref.)')
                    
                plt.grid()
                plt.xlabel('Time (sec.)')
                plt.ylabel('telemetry [deg/s]')    
                plt.title('[task space @ arm ' + str(i_arm+1) + '] EE linear velocity ')
                plt.legend()    
                
    
# BASE TELEMETRY

# linear
    legend_axis = ['x_axis','y-axis','z-axis']
    type_plot = ['-','--','-']
    if(flgDisp_struct[1,4] == 1): 
        
        plt.figure()
        for i_axis in range(3): 
            plt.plot(t_vec,base_telemetry_strg[i_axis,:],type_plot[i_axis],label=legend_axis[i_axis])
            
        plt.grid()
        plt.xlabel('Time (sec.)')
        plt.ylabel('telemetry [m]')    
        plt.title('base linear position ')
        plt.legend()
    
# angular
    legend_axis = ['x_axis','y-axis','z-axis']
    type_plot = ['-','-','--']
    if(flgDisp_struct[0,4] == 1): 
       
        plt.figure()
        for i_axis in range(3,6): 
            
            plt.plot(t_vec,(180/math.pi)*base_telemetry_strg[i_axis,:],type_plot[i_axis-3],label=legend_axis[i_axis-3])
            
        plt.grid()
        plt.xlabel('Time (sec.)')
        plt.ylabel('telemetry [degrees]')    
        plt.title('base angular position ')
        plt.legend()
        

    
# CENTER OF MASS

    legend_axis = ['x_axis','y-axis','z-axis']
    if(flgDisp_struct[1,3] == 1): 
        fig,axs = plt.subplots(3); fig.suptitle('Position change of CM')
        for i_axis in range(3): 
            axs[i_axis].plot(t_vec[:-1],CMPos_inert_strg[i_axis,:-1] - CMPos_inert_strg[i_axis,0],label=legend_axis[i_axis])
            axs[i_axis].grid()
            axs[i_axis].legend()    
            axs[i_axis].set_ylabel('telemetry [m]')
                
            if(i_axis == 2): 
                axs[i_axis].set_xlabel('Time (sec).')
            else:
                axs[i_axis].set_xticklabels([])
            
            
            
# CONTROL SIGNAL
    if(flgDisp_struct[0,3] == 1): 
        for i_arm in range(n_arm): 
            
            controlSignal_torque_loc = np.zeros((n_link.max(),n_itr)) 
          
            for i_data in range(n_itr): 
                controlSignal_torque_loc[0:n_link[i_arm],i_data] = controlSignal_torque_strg[0:n_link[i_arm],i_arm,i_data] 
           
            plt.figure()
            for i_joint in range(n_link[i_arm]): 
                plt.plot(t_vec,controlSignal_torque_loc[i_joint,:],label = 'joint ' + str(int(i_joint+1)))
            plt.grid()
                
            plt.legend()
            plt.xlabel('Time (sec.)')
            plt.ylabel('Torque [N.m]')    
            plt.title('[joint space @ arm ' + str(i_arm+1) + '] control signal')
    
        
## IRS
    print('\n' * 130)
    print('FREE-FLOATING MULTI-MANIPULATOR DYNAMICS SIMULATION')
    print('Author: Gabriel Rodrigues')
    print('.................................................... \n')
    print(' ')
    print('# JOINT SPACE TRAJECTORY')
    print('Initial (deg) | Final (deg) | Displacement (deg)')
    print(' ')
          
    for i_arm in range(n_arm):
        print('arm ' + str(int(i_arm+1)) + ':')
        for i_joint in range(n_link[i_arm]): 
            print('. joint ' + str(i_joint + 1) + ': ' + str(np.round((180/math.pi) * joint_telemetry_strg[i_joint,i_arm,0],1)) + ' | ' + str(np.round((180/math.pi) * joint_telemetry_strg[i_joint,i_arm,-1],1)) + ' | ' + str(np.round((180/math.pi) * (joint_telemetry_strg[i_joint,i_arm,-1] - joint_telemetry_strg[i_joint,i_arm,0]),1)))
        print(' ')
        
    
    print('.... \n')
    print('# TASK SPACE TRAJECTORY')
    print('Initial (m) | Final (m) | Displacement (m)')
    print(' ')
          
    
        
    for i_arm in range(n_arm):
        print('arm ' + str(int(i_arm+1)) + ':')
        
        #print('. x-translation: ' + str(np.round(linAng_EE_strg[0,i_arm,0],1)) + ' | ' + str(np.round(linAng_EE_strg[0,i_arm,-1],1)) + ' | ' + str(np.round( (linAng_EE_strg[0,i_arm,-1] - linAng_EE_strg[0,i_arm,0]),1)))
        #print('. y-translation: ' + str(np.round(linAng_EE_strg[1,i_arm,0],1)) + ' | ' + str(np.round(linAng_EE_strg[1,i_arm,-1],1)) + ' | ' + str(np.round( (linAng_EE_strg[1,i_arm,-1] - linAng_EE_strg[1,i_arm,0]),1)))
        
        print('. x-translation: ' + str(np.round(linAng_EE_chain_strg[0,i_arm,0],2)) + ' | ' + str(np.round(linAng_EE_chain_strg[0,i_arm,-1],2)) + ' | ' + str(np.round( (linAng_EE_chain_strg[0,i_arm,-1] - linAng_EE_chain_strg[0,i_arm,0]),2)))
        print('. y-translation: ' + str(np.round(linAng_EE_chain_strg[1,i_arm,0],2)) + ' | ' + str(np.round(linAng_EE_chain_strg[1,i_arm,-1],2)) + ' | ' + str(np.round( (linAng_EE_chain_strg[1,i_arm,-1] - linAng_EE_chain_strg[1,i_arm,0]),2)))
       
        # print('. z-rotation: ' + str(np.round((180/math.pi)*linAng_EE_strg[2,i_arm,0],1)) + ' | ' + str(np.round((180/math.pi)*linAng_EE_strg[2,i_arm,-1],1)) + ' | ' + str(np.round( (180/math.pi)*(linAng_EE_strg[2,i_arm,-1] - linAng_EE_strg[2,i_arm,0]),1)))
        print(' ')  
          
    print('.... \n')
    print('# BASE TRAJECTORY')
    print('Initial (m) | Final (m) | Displacement (m)')
    print(' ')
    print('. x translation: ' + str(np.round(base_telemetry_strg[0,0],3)) + ' | ' + str(np.round(base_telemetry_strg[0,-1],3)) + ' | ' + str(np.round( base_telemetry_strg[0,-1] - base_telemetry_strg[0,0],3) ))
    print('. y translation: ' + str(np.round(base_telemetry_strg[1,0],3)) + ' | ' + str(np.round(base_telemetry_strg[1,-1],3)) + ' | ' + str(np.round( base_telemetry_strg[1,-1] - base_telemetry_strg[1,0],3) ))
    print(' ')
    print('. z rotation, average: ' + str(np.round(np.mean(base_telemetry_strg[5,:]),3)))
    
    print('.... \n')
    print('# CM TRAJECTORY')
    print('Initial (m) | Final (m) | Displacement (m)')
    print(' ')
    print('. x translation: ' + str((CMPos_inert_strg[0,0])) + ' | ' + str((CMPos_inert_strg[0,-2])) + ' | ' + str(( CMPos_inert_strg[0,-2] - CMPos_inert_strg[0,0]) ))
    print('. y translation: ' + str((CMPos_inert_strg[1,0])) + ' | ' + str((CMPos_inert_strg[1,-2])) + ' | ' + str(( CMPos_inert_strg[1,-2] - CMPos_inert_strg[1,0]) ))
    print('. z translation: ' + str((CMPos_inert_strg[2,0])) + ' | ' + str((CMPos_inert_strg[2,-2])) + ' | ' + str(( CMPos_inert_strg[2,-2] - CMPos_inert_strg[2,0]) ))
    
    print('.... \n')
    print('# KINEMATIC JACOBIAN CONSISTENCY')
    print('-')
    
    legend_axis = ['x-translation', 'y-translation', 'z-rotation']
    for i_arm in range(n_arm): 
        
        print('arm ' + str(i_arm+1) + ': ')
        for i_axis in range(3): 
            
            print('. ' + legend_axis[i_axis] +  ': ' + str(kjc_perAxis[i_axis,i_arm]))
            
        
        print('overall @ arm ' + str(i_arm+1) + ': ' + str(kjc_perArm[i_arm]))
        print(' ')
          
    print('-')
    print('OVERALL SPACE ROBOT: ' + str(kjc_overall))

    
    print('.... \n')
    print('# CLOSED-LOOP PERFORMANCE')
    if(flgControl_struct[2] == 3): 
        print('. Control space: JOINT')
        control_string = '. joint #'
        n_data = n_link
    else:
        print('. Control space: TASK')
        n_data = 3 * np.ones(4); n_data = n_data.astype(int) 
        control_string = '. axis #'
    
    print('-')
    sum_overall = 0
    
    for i_arm in range(len(errorL2_cv)):
        print('arm ' + str(i_arm+1) + ': ')
            
        sum_perArm = 0
        for i_axis in range(len(errorL2_cv[i_arm])):
                print(str(control_string) + str(i_axis) +  ': ' + str(errorL2_cv[i_arm][i_axis]))
                sum_perArm += errorL2_cv[i_arm][i_axis]
        
        overall_arm = np.sqrt(sum_perArm**2 / len(errorL2_cv[i_arm]))
        sum_overall += overall_arm
        
        print('overall @ arm ' + str(i_arm+1) + ': ' + str(overall_arm))
        print(' ')    
    print('-')
    print('OVERALL SPACE ROBOT: ' + str(np.sqrt(sum_overall**2 / len(errorL2_cv))))

    
    """
    error_ee_perArm = np.zeros(n_arm)
    for i_arm in range(n_arm):
            error_ee_perArm[i_arm] = np.sqrt(sum(error_ee_perAxis[:,i_arm]**2) / np.size(error_ee_perAxis,0)) 

    
    error_ee = np.sqrt(sum(error_ee_perArm**2) / len(error_ee_perArm))

        
    
    
    if(flgControl_struct[2] != 3): 
   
        for i_arm in range(n_arm): 
            
            print('arm ' + str(i_arm+1) + ': ')
            for i_joint in range(max((n_data))): 
                
                print('. axis #' + str(i_joint) +  ': ' + str(error_ee_perAxis[i_joint,i_arm]))
                
            
            print('overall @ arm ' + str(i_arm+1) + ': ' + str(error_ee_perArm[i_arm]))
            print(' ')
        
        print('-')
        print('OVERALL SPACE ROBOT: ' + str(error_ee))

    else:
    

    
        for i_arm in range(n_arm): 
            
            print('arm ' + str(i_arm+1) + ': ')
            for i_joint in range(max((n_data))): 
                
                print('. data #' + str(i_joint) +  ': ' + str(errL2_cv[i_joint,i_arm]))
                
            
            print('overall @ arm ' + str(i_arm+1) + ': ' + str(overallcv_L2_perArm[i_arm]))
            print(' ')
        
        print('-')
        print('OVERALL SPACE ROBOT: ' + str(overallcv_L2))
    """
        
        
        
        
    plt.show()
    
    
