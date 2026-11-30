def externalForce_momentum_build(t_vec,t_sm,Tati,amplitude_forceApply,timeInit_forceApply,timeRise_forceApply,timeDurat_forceApply): 
    
    import numpy as np
    import matplotlib.pyplot as plt
    
    n_points = len(t_vec)
    
    # FORCE HISTORY
    
    force_apply = np.zeros(n_points)
    
    
    for i_sim in range(n_points): 
        
        if(  t_vec[i_sim] >= (timeInit_forceApply / 100) * t_sm): 
            
            if(t_vec[i_sim] - 1e-6 <= ( (timeInit_forceApply + timeRise_forceApply) / 100) * t_sm): 
                
                coef_rise = (amplitude_forceApply) / ( (timeRise_forceApply / 100) * t_sm)
                
                
                force_apply[i_sim] = coef_rise * (t_vec[i_sim] - (timeInit_forceApply / 100) * t_sm)
                amp_force = force_apply[i_sim]
            else:
                if(t_vec[i_sim] <= ( (timeInit_forceApply + timeRise_forceApply + timeDurat_forceApply) / 100) * t_sm):
                    force_apply[i_sim] = amp_force
                else:
                    if(t_vec[i_sim] <= ( (timeInit_forceApply + 2*timeRise_forceApply + timeDurat_forceApply) / 100) * t_sm):
                        force_apply[i_sim] = amp_force-coef_rise * (t_vec[i_sim] - ((timeInit_forceApply + timeRise_forceApply + timeDurat_forceApply) / 100)* t_sm) 
                        
    
    
    # MOMENTUM
    linMomentum_sys = np.zeros(n_points)
    
    for i_sim in range(n_points-1): 
        linMomentum_sys[i_sim+1] = linMomentum_sys[i_sim] + Tati * force_apply[i_sim]
        
    
    
    return force_apply,linMomentum_sys