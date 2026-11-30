def dynMat_TS_compute(H_genInert, H_genInert_dt,generalized_jacobian_inv,generalized_jacobian_diff):
    
    import numpy as np
    
    H_genInert_TS = np.matmul(H_genInert, generalized_jacobian_inv) # task space transfer
    C_nonInert_TS = np.matmul(H_genInert_dt,generalized_jacobian_inv) - np.matmul(H_genInert,np.matmul(generalized_jacobian_inv,np.matmul(generalized_jacobian_diff,generalized_jacobian_inv)))
    
    return H_genInert_TS, C_nonInert_TS      