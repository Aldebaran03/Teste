def dataEntry_control(controlledVar_TS):
    
    
    # CONTROL FLAGS
    flg_controlLoop = 1 # closed-loop control | 1: enabled -- 0: open loop 
    
    flg_c_controlSpace = 2 # control strategy domain | 1: task space (direct) -- 2: task space (indirect) -- 3: joint space
    flg_c_detumbling = 1 # detumbling task| 1: enabled -- 0: disabled | enabled only for flg_c_controlSpace = 2
    flg_c_controlTopology = 1 # controller topology | 1: computed torque -- 2: PD
    flg_c_actSat = 0 # control saturation | 1: enabled -- 0: disabled
    flg_r_setpointType = 2 # setpoint format | 1: absolute -- 2: variation
    
    flg_verbose = 1 # verbose display in run time | 1: enabled -- 0: disabled
    
    # actuator saturation (N.m)
    torqueSat_sup = 20 # sup. limit
    torqueSat_inf = -20 # inf. limit

    
    # compute task space reference trajectories first 
    flg_internalTask = 0 #  internal task input | 1: enabled -- 0: disabled 
    
    
    # CONTROLER PARAMETERS
    
    # detumbling
    Kp = 100000 #  proportional gain
    Kd = 1000 #  derivative gain 
    
    # joint tracking
    #Kp = 100 #  proportional gain
    #Kd = 10 #  derivative gain 
        
    
    # DETUMBLING
    
    # controlled variables of task space
    # [x,y,z,ang-x,ang-y,ang-z]
    
    controlledVar_TS[:,0] = [0,0,0,0,0,1]
    controlledVar_TS[:,1] = [0,0,0,0,0,1]
    
    joint_mission = 3 # joint index [0-N²] (enabled only for single variable detumbling)

    
    # DISCRETIZATION
    
    Tati = 0.001 # taxa de atualização de telemetria interna (sampling rate, sec.)
    t_sm = 1 # total simulation time (sec.)
    
    
    return (flg_controlLoop, flg_c_controlSpace, flg_c_controlTopology, flg_c_actSat, 
            flg_r_setpointType, flg_internalTask, Kp, Kd, controlledVar_TS, Tati, t_sm,
            torqueSat_sup, torqueSat_inf,flg_c_detumbling,flg_verbose,joint_mission)