def effectiveTS_compute(linAng_EE_pos_lexic,linAng_EE_chain,generalized_jacobian):
    
     from singularAxis_remove import singularAxis_remove
     import numpy as np
    
    
     thresh_zeroJacob = 1e-10
    
     # detect singular axis    
     jacob_lineSum,ind_removeTS = singularAxis_remove(generalized_jacobian,thresh_zeroJacob)
     
     # remove singular axis
     linAng_vel = (linAng_EE_pos_lexic - linAng_EE_chain.flatten('F'))
     
     generalized_jacobian_eff = []; linAng_vel_eff = []
     for i_j in range(len(ind_removeTS)):
         if ind_removeTS[i_j] == 1:
             generalized_jacobian_eff.append(generalized_jacobian[i_j,:])
             linAng_vel_eff.append(linAng_vel[i_j])
             
     generalized_jacobian_eff = np.array(generalized_jacobian_eff); linAng_vel_eff = np.array(linAng_vel_eff)
     jointVel_eff = np.matmul(np.linalg.pinv(generalized_jacobian_eff),linAng_vel_eff) 
     
     
     return jointVel_eff