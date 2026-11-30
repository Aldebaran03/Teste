def cutOffSing_comput(singMetric_data,cutOff_sing,n_extJointInit):
    
    
    count_metric = 0;
    ind_metric = [];
    
    for i in range(n_extJointInit): 
       if(singMetric_data[i] > cutOff_sing[0] and singMetric_data[i] < cutOff_sing[1]): 
           count_metric = count_metric+1
           ind_metric.append(i)
       
    return ind_metric,count_metric