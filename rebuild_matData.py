def rebuild_matData(data_lexic,n_link,n_arm): 
    
    import numpy as np
    
    data_mat = np.zeros((n_link.max(),n_arm))
    
    for i_arm in range(n_arm):     
        
        data_mat[0:n_link[i_arm],i_arm] = data_lexic[ (i_arm)*n_link[i_arm]: (i_arm+1)*n_link[i_arm]]      
    
    return data_mat