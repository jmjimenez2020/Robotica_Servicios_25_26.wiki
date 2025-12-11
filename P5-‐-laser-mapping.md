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

## 🔹 Exploration  

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/laser_mapping/mapa_perimetro.png)

## 🔹 Movement

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/laser_mapping/rutas_perimetro.png)

## 🔹 Comments

## 🔹 Results

[![Ver video en YouTube](https://img.youtube.com/vi/_p_o4ZffwUA/0.jpg)](https://www.youtube.com/watch?v=_p_o4ZffwUA)
