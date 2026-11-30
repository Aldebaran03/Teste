def baseInertialFrame_jointDerivative(base_angle,base_angle_dq,base_pos_dq):
    
    import numpy as np
    from eulerAngles_ZYX import eulerAngles_ZYX
    inertialBase_jointRot,rot_x,rot_y,rot_z = eulerAngles_ZYX(base_angle[0],base_angle[1],base_angle[2]) 
    
    # rotational block

    rot_x_diff = np.array([[0 , 0 , 0],
                           [0, -np.sin(base_angle[0]), -np.cos(base_angle[0])],
                          [0, np.cos(base_angle[0]), -np.sin(base_angle[0])]])
    
    rot_y_diff = np.array([[-np.sin(base_angle[1]), 0 ,np.cos(base_angle[1])],
                         [0, 0, 0],
                         [-np.cos(base_angle[1]), 0, -np.sin(base_angle[1])]])
    
    rot_z_diff = np.array([[-np.sin(base_angle[2]), -np.cos(base_angle[2]),0],
                         [np.cos(base_angle[2]), -np.sin(base_angle[2]),0],
                         [0,0,0]])
    
    rot_x_dq = rot_x_diff * base_angle_dq[0]
    rot_y_dq = rot_y_diff * base_angle_dq[1]
    rot_z_dq = rot_z_diff * base_angle_dq[2]
    
    
    inertialBase_jointRot_dq =  np.matmul(rot_z_dq,np.matmul(rot_y,rot_x))
    inertialBase_jointRot_dq += np.matmul(rot_z,np.matmul(rot_y_dq,rot_x))
    inertialBase_jointRot_dq += np.matmul(rot_z,np.matmul(rot_y,rot_x_dq))
    
    
    # complete frame
    
    inertialBase_joint_dq = np.vstack((np.hstack((inertialBase_jointRot_dq,base_pos_dq.reshape(-1,1))), np.hstack((np.zeros((1,3)), np.array(1).reshape(-1,1)))))
   
    
    return inertialBase_joint_dq
    
   