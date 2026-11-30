def skewSymmetricMat_build(input_vec): 
    
    import numpy as np
        
    # input: 3x1 euclidian vector
    # output: skew-symmetric matrix 
    
    output_matrix = np.array([[0,-input_vec[2],input_vec[1]], 
                     [input_vec[2],0,-input_vec[0]], 
                     [-input_vec[1],input_vec[0],0]])
    
    
    return output_matrix