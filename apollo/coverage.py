from shapely.geometry import Polygon
import numpy as np
from apollo.utils import get_adc_front_center
from config import SENSOR_RANGE, CELL_SIZE, NUM_SECTORS

def create_coverage_grid(av_position):
    """Generate a grid of curved cells forming a fan shape in front of the AV."""
    grid_cells = {}
    theta_step = np.pi / NUM_SECTORS  # Divide semicircle into equal sectors
    r_steps = int(SENSOR_RANGE / CELL_SIZE)
    
    for r in range(1, r_steps + 1):
        for i in range(NUM_SECTORS):
            theta1 = -np.pi / 2 + i * theta_step
            theta2 = theta1 + theta_step
            
            cell = Polygon([
                (av_position.x + r * CELL_SIZE * np.cos(theta1), av_position.y + r * CELL_SIZE * np.sin(theta1)),
                (av_position.x + r * CELL_SIZE * np.cos(theta2), av_position.y + r * CELL_SIZE * np.sin(theta2)),
                (av_position.x + (r - 1) * CELL_SIZE * np.cos(theta2), av_position.y + (r - 1) * CELL_SIZE * np.sin(theta2)),
                (av_position.x + (r - 1) * CELL_SIZE * np.cos(theta1), av_position.y + (r - 1) * CELL_SIZE * np.sin(theta1))
            ])
            grid_cells[(r, i)] = cell  # Store with unique (r, sector) key
    
    return grid_cells


def calculate_coverage(grid_cells, occluded_object):
    """Calculate the number of grid cells covered by an occluded object."""
    newly_covered = set()
    
    for key, cell in grid_cells.items():
        if cell.intersects(occluded_object):
            newly_covered.add(key)
    return newly_covered

def compute_occlusion_coverage(ego_position, ego_heading, occluded_object):
    """Compute the number of grid cells covered by an occluded object to the ego vehicle."""
    
    adc_position = get_adc_front_center(ego_position, ego_heading)
    grid_cells = create_coverage_grid(adc_position)
    newly_covered = calculate_coverage(grid_cells, occluded_object)
    
    return newly_covered
