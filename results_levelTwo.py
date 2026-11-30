def results_levelTwo(n_arm,flg_extJointInit,n_extJointInit,cutOff_sing,jointAngle_sweepDistrib_loop,count_CSL,count_RCD,ind_sort_CSL,ind_sort_RCD,cond_l2_strg,CSL_strg,jointAngle_limits_strg,jointAngle_crossZero_strg,flg_inputSingType,flg_inputSingValue):
    
    
    from disp_cutOffSing import disp_cutOffSing
        
    if(flg_inputSingType == 1): # input JS
        jointAngle_limits = jointAngle_limits_strg[0:2,:,:,:]
        jointAngle_crossZero = jointAngle_crossZero_strg[0,:,:,:]
    
    if(flg_inputSingType == 2): # output JS
        jointAngle_limits = jointAngle_limits_strg[2:4,:,:,:]
        jointAngle_crossZero = jointAngle_crossZero_strg[1,:,:,:]
    

    if(flg_extJointInit): 
        print('\n' * 130)
        print('# SM2A SINGULARITY ANALYSIS')
        print(['Number of simulated ocurrencies: ' + str(n_extJointInit)])
        print(['Cutoffs: ' + str(cutOff_sing[0]) + ' (CSL) | ' + str(cutOff_sing[1]), ' (RCD)'])
        print('Dynamic Joint Density (DJD)')
        
        for i_arm in range(n_arm): 
            print('. @ arm ' + str(int(i_arm + 1)) + ': ' + str(jointAngle_sweepDistrib_loop[:,1,1]))
        print(' ')
        
        print('------------')
        
        disp_cutOffSing('CSL',count_CSL,ind_sort_CSL,CSL_strg,cond_l2_strg,jointAngle_limits,jointAngle_crossZero,flg_inputSingValue) 
        disp_cutOffSing('RCD',count_RCD,ind_sort_RCD,CSL_strg,cond_l2_strg,jointAngle_limits,jointAngle_crossZero,flg_inputSingValue) 
        
    
