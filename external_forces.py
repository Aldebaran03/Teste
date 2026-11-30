def external_forces(): 
    
    from dataEntry_externalForces import dataEntry_externalForces
    
    (amplitude_forceApply, timeInit_forceApply, timeRise_forceApply, timeDurat_forceApply,
     amplitude_torqueApply, timeInit_torqueApply, timeRise_torqueApply, timeDurat_torqueApply) = dataEntry_externalForces()
    
    # COMPACTING
    
    amplitude_strg = [amplitude_forceApply, amplitude_torqueApply]
    
    timeInit_strg = [timeInit_forceApply, timeInit_torqueApply]
    timeRise_strg = [timeRise_forceApply, timeRise_torqueApply]
    timeDurat_strg = [timeDurat_forceApply, timeDurat_torqueApply]
    

    return timeInit_strg,timeDurat_strg,timeRise_strg, amplitude_strg