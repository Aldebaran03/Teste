def simulation_parameters(i_it):
    
    import numpy as np
    
    from dataEntry_displayResults import dataEntry_displayResults
    from dataEntry_control import dataEntry_control
    from dataEntry_arms import dataEntry_arms

    ## MANUAL ENTRIES
    n_arm, n_link = dataEntry_arms()
    
    controlledVar_TS = np.zeros((6,n_arm))
    
    (flg_controlLoop, flg_c_controlSpace, flg_c_controlTopology, flg_c_actSat, 
     flg_r_setpointType, flg_internalTask, Kp, Kd, controlledVar_TS, Tati, t_sm,
     torqueSat_sup, torqueSat_inf,flg_c_detumbling,flg_verbose,joint_mission) = dataEntry_control(controlledVar_TS)

# .......................................................................................


## PRE-PROCESSING
    
    if flg_c_controlSpace != 2:
        flg_internalTask = 0
        
    
    if(flg_internalTask): # internal task definition
        
        if(i_it == 0): # joint run
            flg_c_controlSpace = 3
        
        else: # task run, indirect
            flg_c_controlSpace = 2
    
    n_itr = int(np.ceil(t_sm/Tati))
    
    if flg_c_controlSpace != 2:
        flg_c_detumbling = 0
    
    # DATA PACKING
    torque_sat = [torqueSat_sup,torqueSat_inf] 
    
    # flag structure
    flgDisp_struct = dataEntry_displayResults() # control of results display
    flgControl_struct = [flg_c_actSat,flg_c_controlTopology,flg_c_controlSpace,
                         flg_controlLoop,flg_r_setpointType,flg_c_detumbling,flg_verbose]

    return (Tati,t_sm,n_itr,flgDisp_struct,flgControl_struct,torque_sat,
            flg_internalTask, controlledVar_TS, Kp, Kd,joint_mission)
