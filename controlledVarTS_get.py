def controlledVarTS_get(controlledVar_TS,generalized_jacobian,generalized_jacobian_diff,control_signal_lexic,controlled_var_vel,error_telemetry_lexic):
    
     import numpy as np
    
     thresh_zeroJacob = 1e-7
    
     # select variables to be controlled
     controlledVar_TS_lexic = controlledVar_TS.flatten('F')
     generalized_jacobian_red = []; generalized_jacobian_diff_red = []
     control_signal_lexic_red = []; controlled_var_vel_red = []
     error_telemetry_lexic_red = []
    
     
     for i_axis_sc in range(len(controlledVar_TS_lexic)):
             
             if controlledVar_TS_lexic[i_axis_sc] == 1 and np.sum(abs(generalized_jacobian[i_axis_sc,:])) > thresh_zeroJacob:
                 generalized_jacobian_red.append(generalized_jacobian[i_axis_sc,:])
                 generalized_jacobian_diff_red.append(generalized_jacobian_diff[i_axis_sc,:])
                 control_signal_lexic_red.append(control_signal_lexic[i_axis_sc])
                 controlled_var_vel_red.append(controlled_var_vel[i_axis_sc])
                 error_telemetry_lexic_red.append(error_telemetry_lexic[i_axis_sc])
                 
     
     generalized_jacobian_red = np.array(generalized_jacobian_red)
     generalized_jacobian_diff_red = np.array(generalized_jacobian_diff_red)
     
     

     return generalized_jacobian_red,generalized_jacobian_diff_red,control_signal_lexic_red,controlled_var_vel_red,error_telemetry_lexic_red
