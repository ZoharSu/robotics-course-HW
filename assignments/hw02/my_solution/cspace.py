from nav_msgs.msg import OccupancyGrid, MapMetaData
from std_msgs.msg import Header
import numpy as np
from scipy.ndimage import binary_dilation
from typing import Tuple

HEIGHT = 240
WIDTH  = 320
MARGIN = 0.05
RESOLUTION = 0.025
RADIUS = 12 # ceil(0.30 / RESOLUTION) = 12

class CSpace:
    grid: np.ndarray
    info: MapMetaData

    def __init__(self, map: OccupancyGrid):
        cspace = np.array(map.data, dtype=np.int8).reshape(HEIGHT, WIDTH).T
        cspace[[0, -1], :] = 100
        cspace[:, [0, -1]] = 100

        x, y = np.ogrid[-RADIUS:RADIUS + 1, -RADIUS:RADIUS + 1]

        struct = (x ** 2) + (y ** 2) <= RADIUS ** 2
        occupied = ndimage.binary_dilation(cspace, structure=struct)

        self.grid = np.where(occupied, 100, 0).astype(np.int8)
        self.info = map.info

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        return (int(x // RESOLUTION), int(y // RESOLUTION))

    def grid_to_world(self, x: int, y: int) -> Tuple[float, float]:
        return ((x + 0.5) * RESOLUTION, (y + 0.5) * RESOLUTION)

    def world_to_grid_np(self, pts) -> Tuple[np.ndarray, np.ndarray]:
        pts = np.asarray(pts)
        idx = np.floor(pts / RESOLUTION).astype(np.intp)
        return idx[..., 0], idx[..., 1]

    def to_occupancy_grid(self, header: Header) -> OccupancyGrid:
        msg = OccupancyGrid()
        msg.header = header
        msg.info = self.info
        msg.data = np.asarray(self.grid).ravel(order="C")

        return msg
