def jointSpaceJacobians_computing(linkPosInert_wrtBase,inertialRB_link,inertialRB_joint,inertiaTensor_inertial,mass_struct,n_link,n_arm): 
    
    import numpy as np
    
    from jointAxis_computing import jointAxis_computing
    from jacobianLinear_build import jacobianLinear_build    
    from jacobianAngular_build import jacobianAngular_build
    from jacobianLinearCoupling_build import jacobianLinearCoupling_build
    from jacobianAngularCoupling_build import jacobianAngularCoupling_build
    
    jointAxis_struct = np.zeros((3,n_link.max(),n_arm))
    jacobianLinearManip_struct = np.zeros((3,n_link.max(),n_link.max(),n_arm)) 
    jacobianAngularManip_struct = np.zeros((3,n_link.max(),n_link.max(),n_arm)) 

    jacobianLinear_coupling = np.zeros((3,n_link.max(),n_arm)) 
    jacobianAngular_coupling = np.zeros((3,n_link.max(),n_arm)) 



    for i_arm in range(n_arm): 
    
        ##  JOINT AXIS
        jointAxis_struct[:,:,i_arm] = jointAxis_computing(n_link[i_arm],inertialRB_joint[:,:,:,i_arm+1]) # joint axis

        ## MANIPULATOR CONTRIBUTION

        # linear
        jacobianLinearManip_struct[:,:,:,i_arm] = jacobianLinear_build(jointAxis_struct[:,:,i_arm],inertialRB_link[:,:,:,i_arm+1],inertialRB_joint[:,:,:,i_arm+1],n_link[i_arm],0)  

        # angular
        jacobianAngularManip_struct[:,:,:,i_arm] = jacobianAngular_build(jointAxis_struct[:,:,i_arm],n_link[i_arm]) 



        ## COUPLING EFFECT CONTRIBUTION

        # linear
        jacobianLinear_coupling[:,:,i_arm] = jacobianLinearCoupling_build(n_link[i_arm],jacobianLinearManip_struct[:,:,:,i_arm],mass_struct[:,i_arm+1]) 


        # angular
        jacobianAngular_coupling[:,:,i_arm] = jacobianAngularCoupling_build(n_link[i_arm],linkPosInert_wrtBase[:,:,i_arm],jacobianAngularManip_struct[:,:,:,i_arm],jacobianLinearManip_struct[:,:,:,i_arm],mass_struct[:,i_arm+1],inertiaTensor_inertial[:,:,:,i_arm+1]) 



    return jointAxis_struct,jacobianLinearManip_struct,jacobianAngularManip_struct,jacobianLinear_coupling,jacobianAngular_coupling
