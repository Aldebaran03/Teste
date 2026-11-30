def saturate_data(data_nonSat,data_size,lim_sat): 
    
    
    data_sat = data_nonSat; 
##
    for i in range(data_size): 

       if(data_sat[i] > lim_sat[0]): 
           data_sat[i] = lim_sat[0]
       else: 
            if(data_sat[i] < lim_sat[1]):
                data_sat[i] = lim_sat[1]
            
       
    return data_sat
    
 