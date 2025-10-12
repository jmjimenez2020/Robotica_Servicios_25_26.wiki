# Localized Vacuum Cleaner

## Goal

The objective of this exercise is to develop and implement a navigation algorithm for an autonomous vacuum cleaner that uses its localization capabilities. The robot is provided with a map and can determine its current position within it. The main goal is for the robot to navigate efficiently and **cover the largest possible area of the environment**. This means it should move through all accessible regions while avoiding obstacles, ensuring that the cleaning task is performed thoroughly with no area left unvisited.

![Robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2016-21-51.png)

## Map  

![Map](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-46-28.png)

For this exercise, we are provided with a map of the house, which can be loaded using:  

```python
MAP_IMAGE = cv2.imread('/resources/exercises/vacuum_cleaner_loc/images/mapgrannyannie.png', cv2.IMREAD_GRAYSCALE)
```
The robot is modeled as a single point. To ensure it does not collide with walls or obstacles, we dilate the obstacles on the map by at least half the size of the robot. This effectively increases the safety margin around obstacles.

![Expand obstacles](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-46-58.png)

Additionally, we reduce the map size due to certain matrix limitations. To do so, we apply a scaling factor that maintains both the proportions and structural details of the original map. The reasoning behind this adjustment will be explained in the next section.

## Matrix
There is a restriction on the size of the matrix used — it cannot be larger than 1000×1000, since this would negatively affect performance.
At the same time, it must be larger than 100×100 and square-shaped.

With these constraints in mind, we can create a matrix that satisfies all conditions and represents the house map.
Because we previously applied a scale reduction to the map, we can safely assign its pixel values to our matrix. This matrix will then be used to generate the path and navigate through the environment.

### Expanding obstacles cells

After creating the matrix, we use a function called expand_obstacles().
Earlier, the obstacles in the map were already expanded by half the robot’s size, to prevent collisions.
However, the path-planning algorithm we implemented treats a cell as an obstacle if any of its pixels have a value of 0 (representing walls or furniture).

> An alternative approach would be to only consider a cell an obstacle if more than half of its pixels are zero — but the simpler rule (“any pixel = obstacle”) was used here.

The expand_obstacles() function iterates through every cell in the matrix and, if it finds any obstacle pixels, it paints the entire cell as an obstacle, ensuring safe navigation.

![Expand cells](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-47-35.png)

### Creating the grid

Before performing matrix operations, the robot’s position is located on the map (this will be explained in the next section).
After expanding the obstacles, the draw_grid() function is called to help visualize how the map is divided into cells.

This grid serves as the foundation for the path-planning algorithm, allowing the robot to move systematically and cover nearly every area of the house — except the cells near walls, which are considered obstacles.

![Grid](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-48-07.png)

## Positions Conversion

To convert the robot’s position between the **world coordinates** and the **map (matrix) coordinates**,  
we first need to calculate a **transformation matrix**.

To obtain it, several pairs of points are required: positions in the real world and their corresponding points on the map.  
To get these pairs, I printed the robot’s position in a loop and used a function to mark a pixel on the map.  
That way, I could match each robot position in the world to its corresponding pixel on the map.

> When obtaining these points, the map scale was set to `0.5`. Therefore, all map points had to be multiplied by 2. To handle this automatically, a constant `SCALE_FIX_DATA` was used in both conversion functions (`world_to_map` and `map_to_world`) to prevent inconsistencies related to this scaling.

### Transformation Matrix (World → Map)

To calculate the transformation matrix, the following OpenCV function is used:

```python
M, inliers = cv2.estimateAffine2D(world_points, map_points)
```

This matrix M is then used in the `world_to_map` function to convert a position in the world to the corresponding row and column in the map. As a result, given any point in the world, the robot can accurately determine its position on the map and localize itself.

![Robot localized](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-47-18.png)

### Inverse Transformation (Map → World)

The `map_to_world` function performs the inverse operation, it converts a position from the map coordinates back to the corresponding point in the world.

To compute the inverse of the transformation matrix, the following code is used:

```python
M_h = np.vstack([M, [0, 0, 1]])
M_inv = np.linalg.inv(M_h)
```

The first line adds an extra row to make the matrix square (so it can be inverted), and the second line calculates the actual inverse of the transformation matrix.

Once we have M_inv, it can be used to determine the target position in the world that corresponds to a given cell on the map, allowing the robot to navigate toward that specific location in its real environment.

## Path 

## Travelling between cells

## Comments

## Results



![Captura 5](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-47-50.png)


![Captura 7](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-57-38.png)

![Captura 8](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2016-20-49.png)

![Captura 9](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2016-21-02.png)


[![Ver video en YouTube](https://img.youtube.com/vi/XrPS1HdvaHY/0.jpg)](https://www.youtube.com/watch?v=XrPS1HdvaHY)
