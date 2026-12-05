from nav_msgs.msg import OccupancyGrid
import numpy as np
from scipy.ndimage import binary_dilation
from typing import Tuple

HEIGHT = 240
WIDTH  = 320
MARGIN = 0.05
RESOLUTION = 0.025
RADIUS = 12 # ceil(0.30 / RESOLUTION) = 12

def make_cspace(map: OccupancyGrid) -> np.ndarry:
    cspace = np.array(map.data, dtype=np.int8).reshape(HEIGHT, WIDTH).T
    cspace[[0, -1], :] = 100
    cspace[:, [0, -1]] = 100

    x, y = np.ogrid[-RADIUS:RADIUS + 1, -RADIUS:RADIUS + 1]

    struct = (x ** 2) + (y ** 2) <= RADIUS ** 2
    occupied = ndimage.binary_dilation(cspace, structure=struct)

    return np.where(occupied, 100, 0).astype(np.int8)

def world_to_grid(x: float, y: float) -> Tuple[int, int]:
    return (int(x // RESOLUTION), int(y // RESOLUTION))

def grid_to_world(x: int, y: int) -> Tuple[float, float]:
    return ((x + 0.5) * RESOLUTION, (y + 0.5) * RESOLUTION)

def world_to_grid_np(pts) -> Tuple[np.ndarray, np.ndarray]:
    pts = np.asarray(pts)
    idx = np.floor(pts / RESOLUTION).astype(np.intp)
    return idx[..., 0], idx[..., 1]

