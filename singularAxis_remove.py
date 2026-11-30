def singularAxis_remove(generalized_jacobian,thresh_zeroJacob):
    
    import numpy as np
    
    jacob_lineSum = np.zeros(np.size(generalized_jacobian,0))
    ind_removeTS = np.ones(np.size(generalized_jacobian,0))
    for i_j in range(np.size(generalized_jacobian,0)):
        jacob_lineSum[i_j] = np.sum(abs(generalized_jacobian[i_j,:]))
        
        if jacob_lineSum[i_j] < thresh_zeroJacob:
            ind_removeTS[i_j] = 0
    
    return jacob_lineSum,ind_removeTS
