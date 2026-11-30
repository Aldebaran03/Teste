def linkDH_computing_dt(beta,u,gamma,w,beta_dt,u_dt,gamma_dt,w_dt): 
    
    import numpy as np
        
    # notation following Wilde_2018
    
    linkTransf_DH = np.array([[-(np.sin(beta))*beta_dt   ,  (-np.cos(beta)*np.cos(gamma)) * beta_dt + (np.sin(beta)*np.sin(gamma))*gamma_dt  , (np.cos(beta)*np.sin(gamma)) * beta_dt + (np.sin(beta)*np.cos(gamma))*gamma_dt ,    w_dt*np.cos(beta) + (-w*np.sin(beta)) * beta_dt], 
                              [(np.cos(beta))*beta_dt   ,  (-np.sin(beta)*np.cos(gamma)) * beta_dt - (np.cos(beta)*np.sin(gamma))*gamma_dt  ,  (np.sin(beta)*np.sin(gamma)) * beta_dt - (np.cos(beta)*np.cos(gamma))*gamma_dt ,    w_dt*np.sin(beta) + (w*np.cos(beta)) * beta_dt],
                     [0,  np.cos(gamma) * gamma_dt,   -np.sin(gamma) * gamma_dt ,u_dt], 
                     [0,0,0,0]])
    
    
    
    return linkTransf_DH