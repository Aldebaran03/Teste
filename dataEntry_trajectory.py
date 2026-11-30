def dataEntry_trajectory(extendedTraject_JS,extendedTraject_TS_lin,extendedTraject_TS_ang):
    
    ## joint space (variation)
    
    extendedTraject_JS[:,0,1] = [5,5,5,5]
    extendedTraject_JS[:,1,1] = [-5,-5,-5,-5]
    
    #extendedTraject_JS[:,2,1] = [-5,-5,-5,-5]
    #extendedTraject_JS[:,3,1] = [5,5,5,5]
    

    ## task space (final values)

    extendedTraject_TS_lin[:,0,1] = [7.5,0.5,0]
    extendedTraject_TS_ang[:,0,1] = [0,0,0]

    extendedTraject_TS_lin[:,1,1] = [-7.5,0.5,0]
    extendedTraject_TS_ang[:,1,1] = [0,0,0]
    
    #extendedTraject_TS_lin[:,2,1] = [0.6072,5.656,0]
    #extendedTraject_TS_ang[:,2,1] = [0,0,75]
    
    return extendedTraject_JS,extendedTraject_TS_lin,extendedTraject_TS_ang

    