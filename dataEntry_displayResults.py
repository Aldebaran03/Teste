def dataEntry_displayResults():
    
    import numpy as np
    
    ## MANUAL ENTRIES

    # controlled angular joint telemetry
    flg_g_ACPos = 1
    flg_g_ACVel = 0
    flg_g_ACAccel = 0

    # reference angular joint telemetry
    flg_g_ARPos = 0
    flg_g_ARVel = 0
    flg_g_ARAccel = 0

    # angular joint telemetry error
    flg_g_AerrPos = 0 # angular position error
    flg_g_AerrVel = 0 # angular velocity error
    flg_g_AerrAccel = 0 # angular acceleration error
    
    # base telemetry
    flg_g_angBase = 0 # angular base telemetry
    flg_g_posBase = 0 # base position
    
    # end-effector's telemetry
    flg_g_angPosEE = 1 # EE's angular position 
    flg_g_linPosEE = 1 # EE linear position
    
    flg_g_linPosEE_xy = 0 # x-y EE linear position
    flg_g_linPosEE_xy_overlap = 0 # x-y EE linear position overlaped
    
    # task space error
    flg_g_linPosEE_err = 0 # EE linear position error
    flg_g_angPosEE_err = 0 # EE angular position error
    
    flg_g_linPosEE_xy_err = 0 # x-y EE linear position error
        
    
    flg_g_angVelEE = 1 # EE's angular velocity 
    flg_g_linVelEE = 1 # EE linear velocity
    
    # 
    
    flg_g_cs = 0 # control signal
    
    flg_g_cm = 0 # position of CM
    
    flg_g_cond = 0 # jacobian's inversion condition number

    flg_g_jacob_time = 0 # jacobian's kinematic consistency
    flg_g_jacob_space = 0 # jacobian's kinematic consistency
    
    flg_g_externalForces = 1 # external momentum


# ...................................................................................
    
    
    
    flgDisp_struct = np.zeros((10,10))

    flgDisp_struct[0:3,0] = [flg_g_ACPos,flg_g_ACVel,flg_g_ACAccel]
    flgDisp_struct[0:3,1] = [flg_g_ARPos,flg_g_ARVel,flg_g_ARAccel]
    flgDisp_struct[0:3,2] = [flg_g_AerrPos,flg_g_AerrVel,flg_g_AerrAccel]
    flgDisp_struct[0:5,3] = [flg_g_cs,flg_g_cm,flg_g_cond,flg_g_jacob_time,flg_g_jacob_space]
    flgDisp_struct[0:2,4] = [flg_g_angBase,flg_g_posBase] 
    flgDisp_struct[0:6,5] = [flg_g_angPosEE,flg_g_linPosEE,flg_g_angVelEE,flg_g_linVelEE,flg_g_linPosEE_xy,flg_g_linPosEE_xy_overlap]
    flgDisp_struct[0:3,6] = [flg_g_linPosEE_err, flg_g_angPosEE_err, flg_g_linPosEE_xy_err] 
    flgDisp_struct[0,7] = flg_g_externalForces 
    
    
    return flgDisp_struct