def controlError_onlineComput(flg_c_controlSpace, error_telemetry_lexic,linAng_EE_lexic,
                              linAng_EE_ant_lexic,Tati,flg_c_detumbling, controlledVar_TS,n_link,n_arm):
    
    import numpy as np; import math
    from rebuild_matData import rebuild_matData
    
    
    flg_notCompute = 0
    if flg_c_controlSpace == 3: # joint space
        
        error_telemetry_eff = error_telemetry_lexic.copy()
        
        error_task = error_telemetry_lexic.copy()
    
    else:
        
        if flg_c_controlSpace == 1: # direct task
            
            error_task = error_telemetry_lexic.copy()
            
            
        else: # indirect task
            
            if flg_c_detumbling == 1:
                error_task = np.zeros(len(linAng_EE_lexic)) - (linAng_EE_lexic - linAng_EE_ant_lexic)/Tati
            else:
                error_telemetry_eff = error_telemetry_lexic.copy()
                flg_notCompute = 1
                
                
                error_task = error_telemetry_lexic.copy()
                
        
        if flg_notCompute == 0:
             # select variables to be controlled
            controlledVar_TS_lexic = controlledVar_TS.flatten('F')
            
            error_telemetry_eff = []
            for i_axis in range(len(controlledVar_TS_lexic)):    
                if controlledVar_TS_lexic[i_axis] == 1:
                    
                    # error_telemetry_eff.append(error_telemetry_lexic[i_axis])
                    error_telemetry_eff.append(error_task[i_axis])
                    
            error_telemetry_eff = np.array(error_telemetry_eff)
            
        

    rms_error = (1000 * 180/math.pi) * np.sqrt(np.sum(error_telemetry_eff**2) / len(error_telemetry_eff))
    
    
    return rms_error, error_task
        