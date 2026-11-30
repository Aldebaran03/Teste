def telemetryEE_computing(inertialRB_joint):
    
    import numpy as np; import math
    
 ## position   
    pos_EE = inertialRB_joint[0:2,3,-1] 

    
 ## angle
    yAng_EE = math.atan2(-inertialRB_joint[2,0,-1], np.sqrt(inertialRB_joint[0,0,-1]**2 + inertialRB_joint[2,1,-1]**2)) 
    if(yAng_EE == math.pi/2):
        ang_EE = math.atan2(inertialRB_joint[0,1,-1],inertialRB_joint[1,1,-1]) 
    else:
        if(yAng_EE == -math.pi/2):
            ang_EE = -math.atan2(inertialRB_joint[0,1,-1],inertialRB_joint[1,1,-1]) 
        else: 
            
            ang_EE = math.atan2(inertialRB_joint[1,0,-1]/np.cos(yAng_EE),inertialRB_joint[0,0,-1]/np.cos(yAng_EE))
           
            
    return pos_EE,ang_EE
    
    
   