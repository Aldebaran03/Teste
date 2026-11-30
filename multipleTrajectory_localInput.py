def multipleTrajectory_localInput(n_link,n_arm): 
    
    import numpy as np
    from dataEntry_trajectory import dataEntry_trajectory
    
    # this definition starts at index 1 due to robot initialization placed at index 0
    
    n_points = 2
    
    extendedTraject_JS = np.zeros((n_link.max(),n_arm,n_points))
    extendedTraject_TS_lin = np.zeros((3,n_arm,n_points)); extendedTraject_TS_ang = np.zeros((3,n_arm,n_points))
    
    
    extendedTraject_JS,extendedTraject_TS_lin,extendedTraject_TS_ang = (
                                                        dataEntry_trajectory(
                                                                extendedTraject_JS,
                                                                extendedTraject_TS_lin,extendedTraject_TS_ang))
    
    return extendedTraject_JS,extendedTraject_TS_lin,extendedTraject_TS_ang