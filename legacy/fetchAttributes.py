"""
fetchAttributes.py

This script is a modernized version of the dronekit example script in vehicle_state.py. This version prints the two new attributes I implemented to report yaw from AHRS2 and the NAV_CONTROLLER_OUTPUT
"""

from dronekit import Vehicle, connect
import math

"""
TODO:
- ADD THE ARG PARSER LIBRARY BECAUSE YOU MUST DISTIGUISH BETWEEN SITL AND REAL DRONE!
"""



def connectToDrone(sitlInstance: bool) -> Vehicle:
    '''
    Connects to the drone, e.g., either a virtual drone, or the real thing.

    Args:
        sitlInstance (bool): Whether to connect to a SITL instance or the real drone.

    Returns:
        Vehicle: The vehicle object. 
    '''
    if sitlInstance:
        print("\nConnecting to SITL instance...\n")
        vehicle = connect('127.0.0.1:14550', wait_ready=True)
    else:
        print("\nConnecting to the drone...\n")
        vehicle = connect('/dev/ttyAMA0', baud = 921600, wait_ready = True)

    return vehicle
# connectToDrone()



def fetchAndPrintAttributes(vehicle: Vehicle) -> None:
    '''
    Prints useful attribute data representative of our vehicle's state.

    Args:
        vehicle (Vehicle): The vehicle object.
    '''

    print("\n" + "="*60)
    print(" "*10 + "TESTING ATTRIBUTE STRING REPRESENTATIONS")
    print("="*60 + "\n")

    # version and attributes
    vehicle.wait_ready('autopilot_version')
    print(f'Autopilot {vehicle.version}\n')
    print(f'Energy - {vehicle.battery}\n')
    print(f'Environment - {vehicle.wind}\n')
    print(f'State - {vehicle.system_status}\n')

    # read velocity (m/s) in NED coords
    print(f'Velocity - {vehicle.velocity}\n')

    # when was the last h.beat?
    print(f'Last heartbeat was at {vehicle.last_heartbeat}\n')

    # bool check the armable state
    print(f'Is the drone armable: {vehicle.is_armable}\n')

    # setter
    print(f'Groundspeed: {vehicle.groundspeed}\n')

    # print the flight mode
    print(f'{vehicle.mode}\n')
    print(f'{vehicle.mode.name} (using the name attribute)\n')

    # arm setter (returns 1 if props are spinning)
    print(f'Is the drone armed: {vehicle.armed}\n')

    # print the state estimation filter status
    print(f'Is the state estimation filter ok: {vehicle.ekf_ok}\n')
    
    # bool check if the firmware supports our on-board 
    # computer for attitude setter capabilities
    print(f'Is setting the attitude supported: {vehicle.capabilities.set_attitude_target_local_ned}\n')
    
    def wrap360_deg(angle: float) -> float:
        return angle % 360.0
    # wrap360_deg()
    
    # read attitude, roll, pitch, and yaw
    print(f'Orientation 1.1 - {vehicle.attitude}\n') # rads
    print(f'Orientation 1.2 - Attitude: yaw = {math.degrees(vehicle.attitude.yaw)}° (∈ degrees)\n')
    print(f'Orientation 1.3 - Attitude: yaw = {wrap360_deg(angle=math.degrees(vehicle.attitude.yaw))}° (normalized)\n')
    print(f'Orientation 2.1 (nav) - Bearing: {vehicle.nav_controller_bearing}°\n')
    print(f'Orientation 2.2 (nav) - Bearing: {wrap360_deg(angle=vehicle.nav_controller_bearing)}° (normalized)\n')
    print(f'Orientation 3.1 (ahrs2) - {vehicle.ahrs2_yaw}rads\n')
    print(f'Orientation 3.2 (ahrs2) - {math.degrees(vehicle.ahrs2_yaw)}° (∈ degrees)\n')
    print(f'Orientation 3.3 (ahrs2) - {wrap360_deg(angle=math.degrees(vehicle.ahrs2_yaw))}° (normalized)\n')
    
    # read heading
    print(f'Current Heading (North ∈ [350°, 0°, 10°]): {vehicle.heading}°\n')
    
    # norm method
    def wrap180_deg(angle: float) -> float:
        return (wrap360_deg(angle + 180.0) - 180)
    # wrap180_deg()
    
    
    norm_heading = wrap180_deg(vehicle.heading)
    print(f'Current Heading (North ∈ [-10°, 0°, 10°]): {norm_heading}° (normalized)\n')

    # Accesss and print a vehicle's global and global relative frame values
    # read the latitude, longitude, altitude, coords.
    print(f'Position - {vehicle.location.global_frame}\n')
    print(f'Position - {vehicle.location.global_relative_frame}\n')

    # Accesss and print a vehicle's local frame value
    # read the latitude, longitude, altitude, coords.
    print(f'Position - {vehicle.location.local_frame}\n')
    print(f'Position - {vehicle.gps_0}\n')
    
    print(f'LIDAR - {vehicle.rangefinder}\n')
    
    return None
# fetchAndPrintAttributes()




############# MAIN #############

# flag to initialize sitl instance 
# (change to true for simulations)
initSitl = True
# initSitl = False

# connect to the drone
vehicle = connectToDrone(sitlInstance=initSitl)

# print drone data
fetchAndPrintAttributes(vehicle=vehicle)

vehicle.close()



