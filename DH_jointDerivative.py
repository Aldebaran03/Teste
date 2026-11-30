def DH_jointDerivative(qk,ak,ck): 
    
    import numpy as np
    
    DH_matrix_dq = np.array([[-np.sin(qk), -np.cos(qk) * np.cos(ak),  np.cos(qk) * np.sin(ak),  -ck * np.sin(qk)],  
                             [np.cos(qk), -np.sin(qk) * np.cos(ak),  np.sin(qk) * np.sin(ak),  ck * np.cos(qk)],
                             [0,0,0,0],
                             [0,0,0,0]])
    
    #DH_matrix_dq = np.array([[-np.sin(qk)*np.sign(qk), -np.cos(qk) * np.cos(ak)*np.sign(qk),  np.cos(qk) * np.sin(ak)*np.sign(qk),  -ck * np.sin(qk)*np.sign(qk)],  
    #                         [np.cos(qk)*np.sign(qk), -np.sin(qk) * np.cos(ak)*np.sign(qk),  np.sin(qk) * np.sin(ak)*np.sign(qk),  ck * np.cos(qk)*np.sign(qk)],
    #                         [0,0,0,0],
    #                         [0,0,0,0]])
    
                            
    return DH_matrix_dq