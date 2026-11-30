def dataEntry_externalForces():
    
    
    # LINEAR FORCE (per axis)
    
    amplitude_forceApply = [0,0,0] # amplitude (N)

            
    timeInit_forceApply = [10,10,10] # initial time (% of total time)
    timeRise_forceApply = [5,5,5] # rise/fall time (% of total time)
    timeDurat_forceApply = [1,1,1] # duration of constant force (% of total time)
    
    # TORQUE (per axis)

    amplitude_torqueApply = [0,0,100] # amplitude (N)

            
    timeInit_torqueApply = [10,10,10] # initial time (% of total time)
    timeRise_torqueApply = [5,5,5] # rise/fall time (% of total time)
    timeDurat_torqueApply = [1,1,1] # duration of constant force (% of total time)
    
    
    return (amplitude_forceApply, timeInit_forceApply, timeRise_forceApply, timeDurat_forceApply,
            amplitude_torqueApply, timeInit_torqueApply, timeRise_torqueApply, timeDurat_torqueApply)