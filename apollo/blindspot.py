import math
from config import SENSOR_RANGE


def get_yaw_from_orientation(orientation):
    # Orientation is typically represented as a quaternion: (qx, qy, qz, qw)
    # Extract the qz and qw components of the quaternion
    q_z = orientation.qz
    q_w = orientation.qw

    # Calculate yaw angle (rotation around the vertical axis)
    yaw = math.atan2(2 * (q_w * q_z), 1 - 2 * (q_z**2))

    # Convert yaw from radians to degrees
    yaw_degrees = math.degrees(yaw)

    return yaw_degrees

def is_within_sensor_range(relative_position):
    '''Check if the leading vehicle is within the sensor range'''
    return (relative_position[0] ** 2 + relative_position[1] ** 2) <= SENSOR_RANGE ** 2

def calculate_angle(relative_position, ego_yaw):
    '''Calculate the angle between ego vehicle's orientation and relative position of the leading vehicle'''
    ego_yaw_radians = math.radians(ego_yaw)

    # Calculate angle between ego vehicle's orientation and relative position
    angle = math.atan2(relative_position[1], relative_position[0]) - ego_yaw_radians

    # Normalize angle to range [-pi, pi]
    angle = math.atan2(math.sin(angle), math.cos(angle))
    angle_degrees = math.degrees(angle)

    return angle_degrees

def calculate_overlapping_blindspot_angle(ego_yaw, relative_positions):
    '''Calculate the overlapping blind spot angle for two vehicles'''
    blindspot_angles = []
    for relative_position in relative_positions:
        # Calculate angle between ego vehicle's orientation and relative position
        angle = calculate_angle(relative_position, ego_yaw)
        blindspot_angles.append(angle)

    blindspot_angles.sort()

    # Find the overlap between the blind spot angles
    if len(blindspot_angles) == 2:
        overlap = min(blindspot_angles[1] - blindspot_angles[0], 360 - (blindspot_angles[1] - blindspot_angles[0]))
        overlap = overlap if overlap < 90 else 0
    else:
        overlap = 0
    
    return overlap

def calculate_distance(relative_position):
    '''Calculate distance between ego vehicle and leading vehicle'''
    return abs(relative_position[0]) + abs(relative_position[1])

def get_occluded_vehicle_id(vehicle_positions):
    hidden_vehicle_id = None
    fardest_distance = 0
    
    for k, relative_position in vehicle_positions.items():
        # Calculate distance between ego vehicle and leading vehicle
        distance = calculate_distance(relative_position)
        if fardest_distance < distance:
            hidden_vehicle_id = k
            fardest_distance = distance
    return hidden_vehicle_id

def compute_blindspot_angle(ego_orientation, relative_positions):
    '''Compute the blind spot angle between ego vehicle's orientation and relative position of leading vehicles'''
    ego_yaw = get_yaw_from_orientation(ego_orientation)
    return calculate_overlapping_blindspot_angle(ego_yaw, relative_positions)