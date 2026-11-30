def derivative_comput(input_data,Tati):
        
    import numpy as np
    
    derivative_data = np.zeros(len(input_data)) 
    for i_deriv in range(1,len(input_data)):
       
        derivative_data[i_deriv] = (input_data[i_deriv] - input_data[i_deriv-1])/Tati 
        
    
    
    derivative_data[0] = derivative_data[1] 
    
    
    return derivative_data
