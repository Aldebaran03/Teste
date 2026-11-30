def multiply_matrices(a,b):
    
    import numpy as np
    
    c = np.zeros((np.size(a,0),np.size(b,1)))
    
    for i_line in range(np.size(a,0)):
        for i_column in range(np.size(b,1)): 
          
            for i_sum in range(np.size(a,1)):
                c[i_line,i_column] += a[i_line,i_sum] * b[i_sum,i_column]
                
    
    return c
                
    
    