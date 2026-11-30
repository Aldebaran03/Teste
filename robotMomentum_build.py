def robotMomentum_build(Tati,t_sm,amplitude_forceApply,timeInit_forceApply,timeRise_forceApply,timeDurat_forceApply): 
    
    from externalForce_momentum_build import externalForce_momentum_build
    import numpy as np
    
    t_vec = np.arange(0,t_sm,Tati) 
    
    # MOMENTUM
    for i in range(3): 
        force_apply_loc,linMomentum_sys_loc = externalForce_momentum_build(t_vec,t_sm,Tati,amplitude_forceApply[i],timeInit_forceApply[i],timeRise_forceApply[i],timeDurat_forceApply[i])
        
        
        if(i == 0): 
            momentum_sys = np.zeros((3,len(linMomentum_sys_loc)))
            force_apply = np.zeros((3,len(linMomentum_sys_loc)))
            
        momentum_sys[i,:] = linMomentum_sys_loc.copy()
        force_apply[i,:] = force_apply_loc.copy()
    
    
    return momentum_sys,force_apply,t_vec