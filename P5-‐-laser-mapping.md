## 🔹 Goal
The purpose of this project is to design a navigation strategy that enables a robot to independently explore a warehouse setting while building a precise map of its surroundings using data captured by a LIDAR sensor.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/laser_mapping/robot.png)

## 🔹 Scenario

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/laser_mapping/mundo.png)

The scenario of this practice takes place in a warehouse environment. We are provided with a function called `poseToMap`, which is used to transform points from the world frame into the map frame. 

```python
def world_to_map(x, y):
    res = WebGUI.poseToMap(x, y, 0)
    if res is None: return None, None
    return res[0], res[1]
```
This function becomes essential during the robot's trajectory, as it allows us to collect pairs of points: their position in the world frame and their corresponding location in the map.

```python
mundo = np.array([
    [-0.009,  3.427],
    [-3.928,  3.469],
    [-5.230,  2.335],
    [-5.328, -10.389],
    [ 1.127, -10.448],
    [11.116, -4.215],
    [11.182,  3.438],
    [ 1.477,  3.514]
])

mapa = np.array([
    [832, 480],
    [833, 387],
    [807, 357],
    [507, 354],
    [506, 507],
    [653, 742],
    [833, 744],
    [834, 515]
])
```
Once these point pairs are collected, we can compute the transformation and its inverse. This enables us to create a function that, given a point in the map frame, can generate the appropriate command for the robot to reach that position.

```python
def map_to_world(px, py):
    vec = np.array([px, py, 1])
    M = np.array([[coeff_x[0], coeff_x[1], coeff_x[2]],
                  [coeff_y[0], coeff_y[1], coeff_y[2]],
                  [0, 0, 1]])
    inv_M = np.linalg.inv(M)
    x, y, _ = inv_M @ vec
    return x, y
```

## 🔹 Map
In this section, the map is constructed using a probabilistic occupancy grid updated from LIDAR measurements. The algorithm maintains a **log‑odds representation**, where each cell stores the belief of being occupied or free. Initially, all cells are set to an unknown state.

The map uses three states:

* Occupied (OCC = 0) – Indicates a high probability that an obstacle exists.

* Free (FREE = 255) – Indicates the space is clear.

* Unknown (UNKNOWN = 127) – Cells that have not yet received sensor information.

To update these states, the algorithm employs log‑odds, which allow stable and incremental Bayesian updates:

* `LO_OCC_SENSOR` increases the log‑odds when the laser detects an obstacle.

* `LO_FREE_SENSOR` decreases it when the laser ray passes through free space.

* All values are clamped between `LO_MIN` and `LO_MAX` to avoid divergence.

For each robot pose update:

1. The robot retrieves LIDAR distances for all 360 degrees.

2. For each measurement:

* If the range is valid, the endpoint of the laser is computed in world coordinates.

* This point is converted to map coordinates using `world_to_map()`.

* A Bresenham ray‑tracing algorithm marks all points between the robot and the endpoint as **free**.

* The final point is marked as **occupied** (unless the measurement is max range).

`bresenham_update()` traces each laser ray point by point:

Every traversed point receives a **free-space update**.

The endpoint receives an **occupied update**, if the obstacle is confirmed.

Finally, `get_occupancy_map()` converts log‑odds back to image‑ready values:

* `logodds < 0` → free point

* `logodds > 0` → occupied point

* otherwise → unknown

This probabilistic approach allows the robot to build an increasingly accurate map of the warehouse, even in the presence of noise and partial observations.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/laser_mapping/mapa_perimetro.png)

## 🔹 Exploration  

The exploration process consists of two main phases: **perimeter following** and **frontier-based exploration**.

### 🟡 Perimeter Following (FSM-Based Navigation)

The robot first performs a full perimeter sweep of the environment using a Finite State Machine (FSM). This system divides its behavior into several states, such as:

* **INIT / TURN** – Aligning the robot to a cardinal direction.

* **APPROACH_WALL** – Moving forward until detecting a nearby wall.

* **TURN_LEFT / TURN_RIGHT** – Adjusting orientation to maintain wall following.

* **FOLLOW_WALL** – Navigating consistently while keeping the wall on one side.

* **ADVANCE_AFTER_LOST / CHECK_RIGHT_AGAIN** – Handling situations where the wall temporarily disappears.

This perimeter traversal allows the robot to gather initial map data while keeping control stable and predictable around obstacles and walls.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/laser_mapping/rutas_perimetro.png)

### 🟡 Frontier-Based Exploration

Once the perimeter loop is complete, the robot transitions into **frontier exploration**, which focuses on discovering unknown areas.

A frontier is defined as:

> A free cell located adjacent to at least one unknown cell.

These points are valuable because they represent the boundary between known and unexplored regions.

The robot:

1. Detects all frontier cells using the occupancy grid.

2. Selects a suitable frontier target (in this case, the farthest one).

3. Converts the frontier location into world coordinates.

4. Navigates toward it using direct motion or A* path planning when needed.

By iteratively moving to frontiers, the robot progressively expands its map until no unexplored areas remain.
```python
def update_plan_map():
    plan_map[:]=0
    for gy in range(GRID_H):
        for gx in range(GRID_W):
            y0, x0 = gy*CELL_SIZE, gx*CELL_SIZE
            y1, x1 = min(y0+CELL_SIZE, MAP_H), min(x0+CELL_SIZE, MAP_W)
            cell = logodds[y0:y1, x0:x1]

            # Si hay algún pixel desconocido
            if np.any(cell == 0.0):
                plan_map[gy,gx] = 2      # desconocido
            # Si todos los píxeles son libres
            
            if np.all(cell < 0.0):
                plan_map[gy,gx] = 0      # libre
            # Si hay al menos un píxel ocupado y ningún desconocido
            
            if np.any(cell > 0.0):
                plan_map[gy,gx] = 1      # obstáculo

def detect_frontiers(min_unknown_neighbors=2):
    frontiers = []
    for gy in range(GRID_H):
        for gx in range(GRID_W):
            if plan_map[gy,gx]==0:
                vecinos = plan_map[max(0,gy-1):gy+2, max(0,gx-1):gx+2]
                if np.sum(vecinos==2) >= min_unknown_neighbors:
                    frontiers.append((gx, gy))
    return frontiers
```

## 🔹 Movement

The robot's movement strategy is divided into two main stages: **perimeter motion control** and **navigation toward frontier points**.

```python
def goTo(wx, wy):
    px, py = world_to_map(wx, wy)
    if px is None or py is None: return False
    gx, gy = int(px//CELL_SIZE), int(py//CELL_SIZE)

    pose = HAL.getPose3d()
    px_r, py_r = world_to_map(pose.x, pose.y)
    gx_r, gy_r = int(px_r//CELL_SIZE), int(py_r//CELL_SIZE)

    if is_direct_path_free_cells((gx_r, gy_r), (gx, gy)):
        return goToPID(wx, wy)
    else:
        path = a_star((gx_r, gy_r), (gx, gy))
        if path is None: return False
        for gx_step, gy_step in path:
            wx_step, wy_step = map_to_world(gx_step*CELL_SIZE + CELL_SIZE/2,
                                            gy_step*CELL_SIZE + CELL_SIZE/2)
            if not goToPID(wx_step, wy_step):
                return False
        return True
```

### 🟡 Perimeter Movement Control

During the perimeter-following stage, the robot uses a combination of **PID-based angular control** and simple forward velocity commands. The goal is to keep the robot aligned with the environment’s boundaries while maintaining a stable trajectory.

* **Angular PID control** adjusts the robot’s rotation to reach a desired yaw.

* Forward speed remains constant unless an obstacle appears.

* When the laser detects a close wall, the robot transitions between FSM states to correct its heading.

This controlled movement enables the robot to trace the warehouse’s perimeter smoothly while continuously updating the occupancy map.

### 🟡 Movement Toward Frontier Points

Once the robot enters the frontier exploration phase, movement becomes goal-oriented.

Two navigation layers are used:

**Direct PID Navigation (goToPID)**

If the path from the robot’s current position to the selected frontier is free of obstacles, the robot:

* Computes the direction toward the target.

* Uses a PID controller for both linear and angular velocities.

* Continuously updates the map while moving.

This allows precise motion without overcomplicated planning.

**A Path Planning (goTo)***

If obstacles block the direct path, the robot switches to **A*** search on the grid map. The planner:

* Generates a sequence of intermediate grid cells leading to the target.

* Converts each grid cell back into world coordinates.

* Uses `goToPID()` to move between each waypoint.

This combination guarantees that the robot can navigate safely and efficiently, even in cluttered areas, ensuring reliable exploration until all frontiers have been visited.

## 🔹 Comments

I had a problem with the path generated, as the robot tries to reach a point, which is a frontier point, that is correct, but it tries to cross an obstacle, instead of going through intermidiate positions. However, in this case, following the walls is good enough to cover almost all the map. Correcting the path planning part would make this code more robust.


## 🔹 Results

This is a video of the algorithm performing the perimeter part in 5x speed.

[![Ver video en YouTube](https://img.youtube.com/vi/_p_o4ZffwUA/0.jpg)](https://www.youtube.com/watch?v=_p_o4ZffwUA)
