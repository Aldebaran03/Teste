def inertiaBaseMatrix_timeDerivative(linVel_link,n_arm,n_link,base_linVel,linkPosInert_wrtBase,linkPosInert_wrtBase_dt,inertiaTensor_inertial_dt,mass_struct): 
    
    import numpy as np
    from skewSymmetricMat_build import skewSymmetricMat_build
    
   
    Hs_dt = np.zeros((3,3))
    H0_cm = np.zeros((3,3))
         
    for i_arm in range(n_arm):
           
   
        for i_link in range(n_link[i_arm]): 
          
            Hs_dt += inertiaTensor_inertial_dt[:,:,i_link,i_arm+1]
            Hs_dt += -mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_wrtBase_dt[:,i_link,i_arm]), skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]))
            Hs_dt += -mass_struct[i_link,i_arm+1] * np.matmul(skewSymmetricMat_build(linkPosInert_wrtBase[:,i_link,i_arm]), skewSymmetricMat_build(linkPosInert_wrtBase_dt[:,i_link,i_arm]))
            
            
            
            H0_cm += mass_struct[i_link,i_arm+1] * skewSymmetricMat_build(linkPosInert_wrtBase_dt[:,i_link,i_arm])
    
    
    Hs_dt += inertiaTensor_inertial_dt[:,:,0,0]
    H0_inertiaBase_dt = np.vstack((np.hstack((np.zeros((3,3)), -H0_cm)), np.hstack((H0_cm, Hs_dt)) ))                     
    
    
    
    return H0_inertiaBase_dt,Hs_dt