def generalizedInertiaMatrix_nArm_blocksBuild(H_genInert_blocks_dt,n_arm): 
    
    import numpy as np
    
    for i_column in range(n_arm): 
        for i_line in range(n_arm): 
            
                if(i_line == 0): 
                    H_genInert_line_dt = H_genInert_blocks_dt[:,:,i_column,i_line]
                else:
                    H_genInert_line_dt = np.hstack((H_genInert_line_dt,H_genInert_blocks_dt[:,:,i_column,i_line]))
                
        if(i_column == 0): 
            H_genInert_dt = H_genInert_line_dt
        else:
            H_genInert_dt = np.vstack((H_genInert_dt,H_genInert_line_dt))
            
            
    return H_genInert_dt