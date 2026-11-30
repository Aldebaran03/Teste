def effectiveGJM_comput(controlledVar_TS, generalized_jacobian, taskTrajectRefVel_TS_lexic):
    
     import numpy as np
        
     thresh_zeroJacob = 1e-7
    
     # select variables to be controlled
     controlledVar_TS_lexic = controlledVar_TS.flatten('F')
     
     generalized_jacobian_red = []; taskTrajectRefVel_TS_lexic_red = []
     for i_axis_sc in range(len(controlledVar_TS_lexic)):
             
         if controlledVar_TS_lexic[i_axis_sc] == 1 and np.sum(abs(generalized_jacobian[i_axis_sc,:])) > thresh_zeroJacob:
             generalized_jacobian_red.append(generalized_jacobian[i_axis_sc,:])
             
             if len(taskTrajectRefVel_TS_lexic) > 0:
                 taskTrajectRefVel_TS_lexic_red.append(taskTrajectRefVel_TS_lexic[i_axis_sc])
             
    
     # make array
     generalized_jacobian_red = np.array(generalized_jacobian_red)
     
     if len(taskTrajectRefVel_TS_lexic) > 0:
         taskTrajectRefVel_TS_lexic_red = np.array(taskTrajectRefVel_TS_lexic_red)
    
     return generalized_jacobian_red, taskTrajectRefVel_TS_lexic_red