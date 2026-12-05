# Code Commentary
## Structure
We opted to split the code into 4 files:
- `cspace.py`: Constructs the configuration-space(cspace henceforth), and provides utility functions
  related to transalting from world coordinates to grid coordinates, and the other way around.
- `prm.py`: Gets a configuration space, and constructs a PRM, inspired by the demo in tirgul 4.
- `astar.py`: gets a PRM and the two nodes, and attempts to construct a path.
- `planner.py`: Communicates with ROS, and uses each of the previously specified paths to move the robot.

## Configuration space
The `world_to_grid` function takes world coordinates and returns the grid indices for the cell.
Similarly, the `grid_to_world(_np)` function takes grid indices and returns the coordinates of the center
of the cell.

The `make_cspace` function takes an OccupancyGrid and returns a cspace represented by a numpy array.

Converting map.data to numpy turned out to be painless, easily handled by np.array + np.reshape.
Next up, we set the boundries to 100.

Applying the margin is a bit cumbersome, we use np.ogrid to mark all cells within the radius of an occupied cell,
we apply a binary_dilation to get a boolean map, which we finally convert to the output

## PRM

## A*

## The planner


# Running the code

