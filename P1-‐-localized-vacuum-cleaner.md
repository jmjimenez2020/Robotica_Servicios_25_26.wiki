# Localized Vacuum Cleaner

## 🔹 Goal

The objective of this exercise is to develop and implement a navigation algorithm for an autonomous vacuum cleaner that uses its localization capabilities. The robot is provided with a map and can determine its current position within it. The main goal is for the robot to navigate efficiently and **cover the largest possible area of the environment**. This means it should move through all accessible regions while avoiding obstacles, ensuring that the cleaning task is performed thoroughly with no area left unvisited.

![Robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2016-21-51.png)

## 🔹 Map  

![Map](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-46-28.png)

For this exercise, we are provided with a map of the house, which can be loaded using:  

```python
MAP_IMAGE = cv2.imread('/resources/exercises/vacuum_cleaner_loc/images/mapgrannyannie.png', cv2.IMREAD_GRAYSCALE)
```
The robot is modeled as a single point. To ensure it does not collide with walls or obstacles, we dilate the obstacles on the map by at least half the size of the robot. This effectively increases the safety margin around obstacles.

![Expand obstacles](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-46-58.png)

Additionally, we reduce the map size due to certain matrix limitations. To do so, we apply a scaling factor that maintains both the proportions and structural details of the original map. The reasoning behind this adjustment will be explained in the next section.

## 🔹 Matrix
There is a restriction on the size of the matrix used — it cannot be larger than 1000×1000, since this would negatively affect performance.
At the same time, it must be larger than 100×100 and square-shaped.

With these constraints in mind, we can create a matrix that satisfies all conditions and represents the house map.
Because we previously applied a scale reduction to the map, we can safely assign its pixel values to our matrix. This matrix will then be used to generate the path and navigate through the environment.

### 🟡 Expanding obstacles cells

After creating the matrix, we use a function called expand_obstacles().
Earlier, the obstacles in the map were already expanded by half the robot’s size, to prevent collisions.
However, the path-planning algorithm we implemented treats a cell as an obstacle if any of its pixels have a value of 0 (representing walls or furniture).

> An alternative approach would be to only consider a cell an obstacle if more than half of its pixels are zero — but the simpler rule (“any pixel = obstacle”) was used here.

The expand_obstacles() function iterates through every cell in the matrix and, if it finds any obstacle pixels, it paints the entire cell as an obstacle, ensuring safe navigation.

![Expand cells](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-47-35.png)

### 🟡 Creating the grid

Before performing matrix operations, the robot’s position is located on the map (this will be explained in the next section).
After expanding the obstacles, the draw_grid() function is called to help visualize how the map is divided into cells.

This grid serves as the foundation for the path-planning algorithm, allowing the robot to move systematically and cover nearly every area of the house — except the cells near walls, which are considered obstacles.

![Grid](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-48-07.png)

## 🔹 Positions Conversion

To convert the robot’s position between the **world coordinates** and the **map (matrix) coordinates**,  
we first need to calculate a **transformation matrix**.

To obtain it, several pairs of points are required: positions in the real world and their corresponding points on the map.  
To get these pairs, I printed the robot’s position in a loop and used a function to mark a pixel on the map.  
That way, I could match each robot position in the world to its corresponding pixel on the map.

> When obtaining these points, the map scale was set to `0.5`. Therefore, all map points had to be multiplied by 2. To handle this automatically, a constant `SCALE_FIX_DATA` was used in both conversion functions (`world_to_map` and `map_to_world`) to prevent inconsistencies related to this scaling.

### 🟡 Transformation Matrix (World → Map)

To calculate the transformation matrix, the following OpenCV function is used:

```python
M, inliers = cv2.estimateAffine2D(world_points, map_points)
```

This matrix M is then used in the `world_to_map` function to convert a position in the world to the corresponding row and column in the map. As a result, given any point in the world, the robot can accurately determine its position on the map and localize itself.

![Robot localized](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-47-18.png)

### 🟡 Inverse Transformation (Map → World)

The `map_to_world` function performs the inverse operation, it converts a position from the map coordinates back to the corresponding point in the world.

To compute the inverse of the transformation matrix, the following code is used:

```python
M_h = np.vstack([M, [0, 0, 1]])
M_inv = np.linalg.inv(M_h)
```

The first line adds an extra row to make the matrix square (so it can be inverted), and the second line calculates the actual inverse of the transformation matrix.

Once we have M_inv, it can be used to determine the target position in the world that corresponds to a given cell on the map, allowing the robot to navigate toward that specific location in its real environment.

## 🔹 Path 

To compute the navigation path, a **Breadth-Search Algorithm (BSA)**–like logic is used.  
The `zigzag_with_return` function starts by **saving the robot’s initial position** into the path and then continues by **checking the neighboring cells**.

The robot follows a **list of preferred directions**, which determines the next move among the available free neighbors.  
At the start, the preferred direction is **west**, although this can be adjusted if needed.

The function `calculate_neigh` checks the values of adjacent cells — if a cell is detected as an **obstacle**, it won’t be included as a valid neighbor.  
Additionally, another function monitors whether at least one adjacent cell is free. If so, the current cell is added to a list of **return points**.

### 🟡 Critical Points and Return Strategy

The algorithm proceeds normally until the robot reaches a **cell with no available neighbors**.  
This situation is called a **critical point**.  
>At this moment, the robot isn’t physically moving — it’s **only calculating the path**, marking visited cells as virtual obstacles to avoid revisiting them later.

When a critical point is found, the algorithm searches for the **nearest return point** in the list.  
Two scenarios are possible:

1. **Direct visibility:**  
   If there are no obstacles between the critical point and the return point, the algorithm computes a straight line between them, determines the corresponding cells, and **adds them directly to the path**.

2. **Obstructed visibility:**  
   If obstacles are present, a **return path** is calculated.  
   This path must be made up of **previously visited cells**, ideally forming the **shortest possible route** back to the return point.  
   This process uses the helper function `search_return_path`, which performs a **Breadth-First Search (BFS)** over the visited cells:

```python
def search_return_path(current_point, target_point, path, matrix):
    ...

    while queue:
        route = queue.pop(0)
        row_cell, col_cell = route[-1]

        if (row_cell, col_cell) == goal_cell:
            return route

        neighbors = [
            (row_cell-1, col_cell),
            (row_cell+1, col_cell),
            (row_cell, col_cell-1),
            (row_cell, col_cell+1)]

        for next_row_cell, next_col_cell in neighbors:
            if (next_row_cell, next_col_cell) in visited_cells and (next_row_cell, next_col_cell) not in seen:
                seen.append((next_row_cell, next_col_cell))
                queue.append(route + [(next_row_cell, next_col_cell)])

    return None
```

The obtained route is then **added to the global path**, allowing the robot to continue its virtual exploration.  
To make this process easier to understand and debug, the algorithm **paints the return paths** directly on the matrix before the robot starts moving.  
This visual aid helps confirm that the robot’s computed return routes make sense, especially when it needs to travel between distant parts of the environment.

![Return Paths](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-47-50.png)

### 🟡 Key Path Extraction

After constructing the full exploration path, the algorithm simplifies it using the function `extract_key_path`.  
Instead of forcing the robot to visit **every single cell**, this function extracts only the **essential waypoints**, creating a shorter and smoother path that preserves full area coverage.

The **reduced path** includes:
- The **starting and ending positions**.
- The **first and last cells** whenever the robot **changes direction**.
- The **return points** and their corresponding **return paths**.

```python
def extract_key_path(path):
    ...

    for current_cell in range(1, len(path)):
        prev_row_cell, prev_col_cell = path[current_cell - 1]
        row_cell, col_cell = path[current_cell]

        diff_row = row_cell - prev_row_cell
        diff_col = col_cell - prev_col_cell

        if diff_row < 0 and diff_col == 0:
            direction = "north"
        elif diff_row > 0 and diff_col == 0:
            direction = "south"
        elif diff_row == 0 and diff_col > 0:
            direction = "east"
        elif diff_row == 0 and diff_col < 0:
            direction = "west"
        else:
            direction = "return"
        ...
```

This optimization ensures that the robot efficiently covers the environment while avoiding redundant movements, improving both **performance and navigation clarity**.

## 🔹 Travelling between cells

In order to move the robot we have `go_to_cell`.  
It first calculates the target in world coordinates and obtains the robot's current position.  
Then it computes the difference between them to calculate the error, which is used for the PID controller.  

I added code that forces the robot to stay aligned with the target cell for a while.  
If it isn’t aligned, it won’t move toward the cell.  

With another function, we calculate the number of free cells ahead of the robot.  
Depending on this value, we set different linear speeds (`v`).  

We also use a smoothing factor for the velocities to avoid abrupt changes when the number of free cells changes.

```python
def go_to_cell(row_cell, col_cell, M, matrix_with_grid):
    center_row, center_col = get_cell_center(row_cell, col_cell)
    target_x, target_y = map_to_world(center_row, center_col, M)

    ...

    while True:
        pose = HAL.getPose3d()
        robot_x, robot_y, robot_yaw = pose.x, pose.y, pose.yaw

        robot_row, robot_col = world_to_map(robot_x, robot_y, M)
        robot_row_cell, robot_col_cell = get_cell(robot_row, robot_col)

        ...

        diff_x = target_x - robot_x
        diff_y = target_y - robot_y

        rho = math.hypot(diff_x, diff_y)
        target_theta = math.atan2(diff_y, diff_x)
        alpha = normalize_angle(target_theta - robot_yaw)

        if rho < TOL_POS:
            HAL.setV(0.0)
            HAL.setW(0.0)
            break

        error = alpha
        integral_error += error * dt
        derivative_error = (error - prev_error) / dt
        prev_error = error

        w_target = Kp * error + Ki * integral_error + Kd * derivative_error

        ...

            cells_free = free_cells_ahead(matrix_with_grid, robot_row_cell, robot_col_cell, row_cell, col_cell, max_cells=3)

            if cells_free == 3:
                v_target, kw = 0.45, 0.0
            elif cells_free == 2:
                v_target, kw = 0.3, 0.5
            elif cells_free == 1:
                v_target, kw = 0.15, 1.0
            else:
                v_target, kw = 0.0, 2.0
```

I implemented a function called `free_cells_ahead`. It receives the robot position and the target position. It calculates how many cells ahead are free: one, two, or three. As mentioned before, this information is used to set the robot's linear velocity.

```python
def free_cells_ahead(matrix, robot_row_cell, robot_col_cell, target_row_cell, target_col_cell, max_cells=3):
    ...
    for _ in range(max_cells):
        next_row_cell = row_cell + step_row
        next_col_cell = col_cell + step_col

        status = check_cell(matrix, next_row_cell, next_col_cell)
        if status != 'free':
            break

        free_count += 1
        row_cell, col_cell = next_row_cell, next_col_cell

    return free_count
```

Here is a capture of the robot in the middle of execution. At this moment, it is trying to reach a specific cell.


![Captura 7](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-57-38.png)

## 🔹 Comments

I first did the registration and then used the matrix at half the size of the map.  
However, I wanted the scale to be changeable and still have the program work correctly.  
I ran into some problems because of that. I tried to obtain the position of the robot. But the position calculated for the matrix was wrong once I changed the scaling factor. I eventually discovered the cause, the values I used were based on the matrix being half the size of the map. I was using these values incorrectly. To fix this, I applied `SCALE_FIX_DATA` in the `map_to_world` and `world_to_map` functions. This ensures that the robot is correctly located both in the map and in the world.  

I also faced issues when trying to add the returning paths to the complete path.  
Some checks in my code prevented cells from being added if they were already in the path.  
To solve this, I implemented a function called `not_duplicated`. It checks if a cell was included in the last two positions of the path. If so, it is not added again.  
This way, the returning paths are correctly incorporated into the complete path.

I have a function called `paint_cell`. Given a row and a column of a cell, it paints all the pixels considered part of that cell. However, since it is used several times in the code, I needed to handle a special case. When moving, the robot paints the cell it occupies. Without this differentiation, it would paint over the grid. It is a minimal change, but it was necessary.

## 🔹 Results
The algorithm performs well. It is able to cover all the areas of the house that are considered free (not obstacles). 

Here are some photos of the map and the matrix after the robot has finished cleaning the house. 

![Captura 9](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2016-21-02.png)

![Captura 8](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2016-20-49.png)

There is also a video showing the robot working at 10x speed.

[![Ver video en YouTube](https://img.youtube.com/vi/XrPS1HdvaHY/0.jpg)](https://www.youtube.com/watch?v=XrPS1HdvaHY)
