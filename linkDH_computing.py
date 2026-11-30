def linkDH_computing(beta,u,gamma,w): 
    
    import numpy as np
        
    # notation following Wilde_2018
    
    linkTransf_DH = np.array([[np.cos(beta),-np.sin(beta)*np.cos(gamma),np.sin(beta)*np.sin(gamma),w*np.cos(beta)], 
                     [np.sin(beta),np.cos(beta)*np.cos(gamma),-np.cos(beta)*np.sin(gamma),w*np.sin(beta)],
                     [0,np.sin(gamma),np.cos(gamma),u], 
                     [0,0,0,1]])
    
    
    
    return linkTransf_DH