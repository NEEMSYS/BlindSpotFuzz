import numpy as np
from config import APOLLO_VEHICLE_LENGTH, APOLLO_VEHICLE_WIDTH


def get_relative_position(ego_position, npc_position):
    """
    Calculate the relative position of another vehicle with respect to the ego vehicle.

    Parameters:
        ego_position (Point3D position): position of the ego vehicle.
        npc_position (Point3D position): position of the other vehicle.

    Returns:
        tuple: Relative positions (x, y).
    """
    if -APOLLO_VEHICLE_WIDTH / 2 <= npc_position.y <= APOLLO_VEHICLE_WIDTH / 2:
        x = npc_position.y - ego_position.y + APOLLO_VEHICLE_WIDTH / 2
    else:
        x = abs(ego_position.y - npc_position.y) - APOLLO_VEHICLE_WIDTH / 2
    y = npc_position.x - (ego_position.x + APOLLO_VEHICLE_LENGTH)
    return x, y

# y < x < y+APOLLO_VEHICLE_LENGTH
def Occlusion1(x, y):
    c = y + APOLLO_VEHICLE_LENGTH - x
    a = np.sqrt(2 * x * x)
    b = np.sqrt(x * x + (y + APOLLO_VEHICLE_LENGTH) * (y + APOLLO_VEHICLE_LENGTH))
    return calculate_angle(a, b, c)

# y - APOLLO_VEHICLE_WIDTH <= x < y
def Occlusion2(x, y):
    c = np.sqrt(APOLLO_VEHICLE_LENGTH**2 + (y-x)**2)
    a = np.sqrt(2 * y * y)
    b = np.sqrt(x * x + (y + APOLLO_VEHICLE_LENGTH) * (y + APOLLO_VEHICLE_LENGTH))
    return calculate_angle(a, b, c)

# 0 <= x < y - APOLLO_VEHICLE_WIDTH
def Occlusion3(x, y):
    c = np.sqrt(APOLLO_VEHICLE_LENGTH**2 + APOLLO_VEHICLE_WIDTH**2)
    a = np.sqrt((x + APOLLO_VEHICLE_WIDTH) * (x + APOLLO_VEHICLE_WIDTH) + y * y)
    b = np.sqrt(x * x + (y + APOLLO_VEHICLE_LENGTH) * (y + APOLLO_VEHICLE_LENGTH))
    S0 = calculate_angle((x + APOLLO_VEHICLE_WIDTH) * np.sqrt(2), a, y - (x + APOLLO_VEHICLE_WIDTH))
    S1 = calculate_angle(a, b, c)
    return S0, S1

# -0.9 <= x < 0
def Occlusion4(x, y):
    c1 = APOLLO_VEHICLE_WIDTH
    a1 = np.sqrt((APOLLO_VEHICLE_LENGTH + x) * (APOLLO_VEHICLE_LENGTH + x) + y * y)
    b1 = np.sqrt(x * x + y * y)
    S0 = calculate_angle((x + APOLLO_VEHICLE_LENGTH) * np.sqrt(2), a1, y - APOLLO_VEHICLE_LENGTH - x)
    return S0, calculate_angle(a1, b1, c1)

def calculate_angle(a, b, c):
    """
    Calculate the angle opposite to side 'c' in a triangle given the lengths of all three sides.
    
    Parameters:
        a (float): Length of side 'a'.
        b (float): Length of side 'b'.
        c (float): Length of side 'c'.
    
    Returns:
        float: Angle opposite to side 'c' in degrees.
    """
    # Ensure the sides form a valid triangle
    if a + b > c and a + c > b and b + c > a:
        # Calculate the cosine of the angle using the law of cosines
        cos_angle = (a**2 + b**2 - c**2) / (2 * a * b)
        
        # Calculate the angle in radians and convert to degrees then return
        return np.degrees(np.arccos(cos_angle))
    else:
        raise ValueError("Invalid side lengths. The sides do not form a valid triangle.")

def calculate_occlusion_angle(a1, a2, b1, b2):
    """
    Calculate the angle between two occlusions.

    Parameters:
        a1 (float): Angle of occlusion 1 (left).
        a2 (float): Angle of occlusion 2 (left).
        b1 (float): Angle of occlusion 1 (right).
        b2 (float): Angle of occlusion 2 (right).

    Returns:
        float: Angle between the occlusions.
    """
    min_a = max(a1, b1)
    max_a = min(a2, b2)
    return max(0, max_a - min_a)

def compute_occlusion(x, y):
    """
    Compute the occlusion angles range of a vehicle given its relative position.

    Parameters:
        x (float): Relative position (x) of the vehicle.
        y (float): Relative position (y) of the vehicle.

    Returns:
        tuple: Occlusion angles (left, right).
    """
    a1, a2 = 0, 0
    if y <= x < y + APOLLO_VEHICLE_LENGTH:
        a2 = Occlusion1(x, y)
    elif y - APOLLO_VEHICLE_WIDTH <= x < y:
        a2 = Occlusion2(x, y)
    elif 0 <= x < y - APOLLO_VEHICLE_WIDTH:
        a1, a2 = Occlusion3(x, y)
        a2 += a1
    elif -0.9 <= x < 0:
        a1, a2 = Occlusion4(x, y)
        a2 += a1
    return a1, a2

def get_blindspot_angle_beta(ego_position, npc1_position, npc2_position):
    """
    Calculate the blindspot angle of NPC2 to Ego vehicle.

    Parameters:
        npc1_position (Point3D position): position of the Ego vehicle.
        npc1_position (Point3D position): position of the NPC1.
        npc2_position (Point3D position): position of the NPC2.

    Returns:
        float: Angle of blindspot.
    """

    # First determine whether both vehicles are in front of the ego vehicle
    if npc1_position.x > ego_position.x + APOLLO_VEHICLE_LENGTH and npc2_position.x > ego_position.x + APOLLO_VEHICLE_LENGTH:
        # When both cars are on the left or right
        if (npc2_position.y > ego_position.y and npc2_position.y > ego_position.y) or (npc2_position.y < ego_position.y and npc2_position.y < ego_position.y):
            # occlusion range of npc1
            x, y = get_relative_position(ego_position, npc1_position)
            a1, a2 = compute_occlusion(x, y)
            # occlusion range of npc2
            x, y = get_relative_position(ego_position, npc2_position)
            b1, b2 = compute_occlusion(x, y)
            
            beta = calculate_occlusion_angle(a1, a2, b1, b2)
            return beta
    return 0
