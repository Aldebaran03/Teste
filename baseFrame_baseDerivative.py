def baseFrame_baseDerivative(base_angle): 
    
    import numpy as np
    from eulerAngles_ZYX import eulerAngles_ZYX

    # ROTATIONAL
    inertialBase_jointRot,rot_x,rot_y,rot_z = eulerAngles_ZYX(base_angle[0],base_angle[1],base_angle[2]) 
    
    

    rot_x_diff = np.array([[0 , 0 , 0],
                           [0, -np.sin(base_angle[0]), -np.cos(base_angle[0])],
                          [0, np.cos(base_angle[0]), -np.sin(base_angle[0])]])
    
    rot_y_diff = np.array([[-np.sin(base_angle[1]), 0 ,np.cos(base_angle[1])],
                         [0, 0, 0],
                         [-np.cos(base_angle[1]), 0, -np.sin(base_angle[1])]])
    
    rot_z_diff = np.array([[-np.sin(base_angle[2]), -np.cos(base_angle[2]),0],
                         [np.cos(base_angle[2]), -np.sin(base_angle[2]),0],
                         [0,0,0]])
    
    
    inertialBase_jointRot_dx0_z =  np.matmul(rot_z_diff,np.matmul(rot_y,rot_x))
    inertialBase_jointRot_dx0_y = np.matmul(rot_z,np.matmul(rot_y_diff,rot_x))
    inertialBase_jointRot_dx0_x = np.matmul(rot_z,np.matmul(rot_y,rot_x_diff))
    
    inertialBase_ang_dx0_z = np.vstack((np.hstack((inertialBase_jointRot_dx0_z,np.zeros((3,1)))), np.hstack((np.zeros((1,3)), np.array(0).reshape(-1,1)))))
    inertialBase_ang_dx0_y = np.vstack((np.hstack((inertialBase_jointRot_dx0_y,np.zeros((3,1)))), np.hstack((np.zeros((1,3)), np.array(0).reshape(-1,1)))))
    inertialBase_ang_dx0_x = np.vstack((np.hstack((inertialBase_jointRot_dx0_x,np.zeros((3,1)))), np.hstack((np.zeros((1,3)), np.array(0).reshape(-1,1)))))
    
    
    
    # TRANSLATIONAL    
    
    
    inertialBase_lin_dx0_x = np.vstack((np.hstack((np.zeros((3,3)),(np.array([1,0,0])).reshape(-1,1))), np.hstack((np.zeros((1,3)), np.array(0).reshape(-1,1)))))
    inertialBase_lin_dx0_y = np.vstack((np.hstack((np.zeros((3,3)),(np.array([0,1,0])).reshape(-1,1))), np.hstack((np.zeros((1,3)), np.array(0).reshape(-1,1)))))
    inertialBase_lin_dx0_z = np.vstack((np.hstack((np.zeros((3,3)),(np.array([0,0,1])).reshape(-1,1))), np.hstack((np.zeros((1,3)), np.array(0).reshape(-1,1)))))
    
    

    # STACK
    
    inertialBase_dx0 = np.zeros((4,4,6))
    
    inertialBase_dx0[:,:,0] = inertialBase_lin_dx0_x
    inertialBase_dx0[:,:,1] = inertialBase_lin_dx0_y
    inertialBase_dx0[:,:,2] = inertialBase_lin_dx0_z
    inertialBase_dx0[:,:,3] = inertialBase_ang_dx0_x
    inertialBase_dx0[:,:,4] = inertialBase_ang_dx0_y
    inertialBase_dx0[:,:,5] = inertialBase_ang_dx0_z
    
    
    return inertialBase_dx0
    
    
    
    