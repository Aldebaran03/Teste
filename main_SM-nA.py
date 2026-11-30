import numpy as np

from SMnA_levelZero import SMnA_levelZero
from pos_processing import pos_processing
from simulation_parameters import simulation_parameters
from results_display import results_display

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Tue Aug 19 09:18:36 2025

@author: gabriel rodrigues
"""

# SYSTEM ENTRIES

(Tati,t_sm,n_itr,flgDisp_struct,flgControl_struct,torque_sat, 
 flg_internalTask, controlledVar_TS, Kp, Kd,joint_mission) = simulation_parameters(0)

# ...

# internal task setup

if(flg_internalTask): # enable trajectory loop
    n_run = 2
else: # single run
    n_run = 1


linAng_EE_setpoint = np.zeros(6) 
linAng_EE_trj = []

for i_it in range(n_run): 
        
      # space robot simulation - level zero
      (CSL_value,trajectRefPos_JS,trajectRefAccel_JS,linTrajectRefPos_TS,angTrajectRefPos_TS,linTrajectRefAccel_TS,angTrajectRefAccel_TS,
      jointPosInert_strg,cond_data_strg,CMPos_inert_strg,linAng_EE_strg,linAng_EE_chain_strg,base_telemetry_strg,joint_telemetry_strg,
      joint_telemetry_vel_strg,joint_telemetry_accel_strg,controlSignal_torque_strg,error_telemetry_strg,error_telemetry_diff_strg,linVel_joint_strg,
      linVel_link_strg,angVel_joint_strg,flgDisp_struct,t_sm,n_itr,n_link,flgControl_struct,n_arm,generalized_jacobian_strg,jacob_kinematError_strg,
      robot_momentum,angVel_EE_diff,error_task_strg) = SMnA_levelZero(
                                                      i_it,linAng_EE_setpoint,linAng_EE_trj)
      
         # RECURSIVITY
      linAng_EE_setpoint = linAng_EE_strg[:,:,-2]
      
      linAng_EE_trj = linAng_EE_strg.copy()
 
      
      
      if(i_it == 0): 
          np.savez('_npz/endEff_trajectory.npz',linAng_EE_trj,generalized_jacobian_strg)
     
        
## POS-PROCESSING
errL2_cv,overallcv_L2_perArm,overallcv_L2,max_control,max_control_deriv, kjc_perAxis, kjc_perArm, kjc_overall = pos_processing(
        error_telemetry_strg,error_telemetry_diff_strg,n_arm,n_link,flgControl_struct,controlSignal_torque_strg,
        jacob_kinematError_strg,controlledVar_TS,error_task_strg)

## RESULTS

results_display(cond_data_strg,CMPos_inert_strg,base_telemetry_strg,joint_telemetry_strg,joint_telemetry_vel_strg,
                joint_telemetry_accel_strg,trajectRefPos_JS,linAng_EE_strg,linAng_EE_chain_strg,linTrajectRefPos_TS,
                angTrajectRefPos_TS,controlSignal_torque_strg,errL2_cv,overallcv_L2_perArm,overallcv_L2,n_arm,n_link,n_itr,t_sm,
                flgControl_struct,flgDisp_struct,jacob_kinematError_strg, kjc_perAxis, kjc_perArm, kjc_overall,robot_momentum,
                angVel_joint_strg,linVel_joint_strg,linVel_link_strg,angVel_EE_diff,controlledVar_TS)              
