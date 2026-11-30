def lexicOrder_data(data_mat,n_data,n_arm): 
    
    import numpy as np
    
    
    data_lexic = np.zeros((n_data).sum())
    
        
    for i_arm in range(n_arm):
    
        data_lexic[ (i_arm)*n_data[i_arm]: (i_arm+1)*n_data[i_arm]] = data_mat[0:n_data[i_arm],i_arm]
                   
    return data_lexic

