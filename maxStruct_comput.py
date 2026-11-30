def maxStruct_comput(input_data,n_arm,n_link): 
    
    import numpy as np
    
    max_data_vec = np.zeros((n_arm,n_link.max()))
    
    for i_arm in range(n_arm): 
   
        for i_joint in range(n_link[i_arm]): 
        
            max_data_vec[i_arm,i_joint] = (input_data[i_joint,i_arm,:]).max() 
        
    
    max_data = max_data_vec.max() 
    
    return max_data
