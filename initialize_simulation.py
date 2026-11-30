def initialize_simulation(i_it):
    
    import numpy as np
    
    from robotDef_geoInert import robotDef_geoInert
    from kinematics_init import kinematics_init
    from simulation_parameters import simulation_parameters
    from eulerAngles_ZYX import eulerAngles_ZYX
    from external_forces import external_forces
    
    ## ACQUIRE DATA
    
    # manipulator features
    n_link,inertiaTensor_struct,mass_struct,J2CM_linkLength,CM2J_linkLength,joint1_angle,b_0,n_arm = robotDef_geoInert(); 
    
    # kinematics initialization
    baseAngle_init,jointAngle_init,jointDeriv_init,basePos_init = kinematics_init(n_link,n_arm)
    
    # simulation parameters
    (Tati,t_sm,n_itr,flgDisp_struct,flgControl_struct,torque_sat, flg_internalTask,
    controlledVar_TS, Kp, Kd,joint_mission) = simulation_parameters(i_it)


    # external generalized forces
    timeInit_strg,timeDurat_strg,timeRise_strg, amplitude_strg = external_forces()

    ## INITIALIZE COORDINATE SYSTEMS ASSEMBLING
    fixedRB_jointRot_1 = np.zeros((3,3,n_arm))
    
    for i_arm in range(n_arm): 
        # joint 1 w.r.t joint 0 (robotic base)
        fixedRB_jointRot_1[:,:,i_arm],rot_x,rot_y,rot_z = eulerAngles_ZYX(joint1_angle[0,i_arm],joint1_angle[1,i_arm],joint1_angle[2,i_arm]) 
        
        
    

    return (n_arm,n_link,inertiaTensor_struct,mass_struct,J2CM_linkLength,CM2J_linkLength,joint1_angle,b_0,basePos_init,baseAngle_init,
            jointAngle_init, jointDeriv_init,Tati,t_sm,n_itr,flgDisp_struct,flgControl_struct,torque_sat,fixedRB_jointRot_1, timeInit_strg,
            timeDurat_strg,timeRise_strg, amplitude_strg, flg_internalTask,controlledVar_TS, Kp, Kd,joint_mission) 