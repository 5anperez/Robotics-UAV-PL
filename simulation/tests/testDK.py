from dronekit import connect

vehicle = connect(
    "127.0.0.1:14550",
    wait_ready=True
)

try:
    print("Vehicle connected!")
    print("Mode:", vehicle.mode.name)
    print("Armed:", vehicle.armed)
    print("Heading:", vehicle.heading)
    print("Location:", vehicle.location.global_relative_frame)
    print("RC7_OPTION:", vehicle.parameters.get(name="RC7_OPTION"))

finally:
    vehicle.close()
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    