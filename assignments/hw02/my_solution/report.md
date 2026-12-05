# Code Commentary
## Structure
We opted to split the code into 4 files:
- `cspace.py`: Constructs the configuration-space(cspace henceforth), and provides utility functions
  related to transalting from world coordinates to grid coordinates, and the other way around.
- `prm.py`: Gets a configuration space, and constructs a PRM, inspired by the demo in tirgul 4.
- `astar.py`: gets a PRM and the two nodes, and attempts to construct a path.
- `planner.py`: Communicates with ROS, and uses each of the previously specified paths to move the robot.

## Configuration space
This part is implemented as a class, namely so that we could store the map metadata.

The `world_to_grid` function takes world coordinates and returns the grid indices for the cell.
Similarly, the `grid_to_world(_np)` function takes grid indices and returns the coordinates of the center
of the cell.

The `make_cspace` function takes an OccupancyGrid and returns a cspace represented by a numpy array.

Converting map.data to numpy turned out to be painless, easily handled by np.array + np.reshape.
Next up, we set the boundries to 100.

Applying the margin is a bit cumbersome, we use np.ogrid to mark all cells within the radius of an occupied cell,
we apply a binary_dilation to get a boolean map, which we finally convert to the output

The `path_free` and `point_free` functions are for the PRM, checking whether a line/point is occupied respectively.

Finally, we have a `to_occupancy_grid` function for making a cspace we can publish

## PRM
As mentioned above, we based the PRM on the tirgul 4.

The connect function is mostly the same.
We reimplemented `nearest`, using `np.argpartition` as a major optimization.

We also added a `get_edges`, which is meant to be used by the planner for the diagrams.

Finally, notice that we removed the attempts and the seconds fields, mostly
because we moved them to the planner.


## A*

## The planner


# Running the code

