# Amazon warehouse

## 🔹 Goal

The purpose of this exercise is to develop the control logic that enables a logistics robot to transport shelves to designated target locations using its localization system. The robot has access to a map of the environment and continuously knows its position within it. The main objective is to compute and follow the shortest collision-free path to accomplish the task efficiently.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/robot.PNG)

## 🔹 Scenarios

There are two possible scenarios for this exercise, each representing a different warehouse layout where both the initial robot position and the shelf locations vary. If we want to switch between scenarios, these differences must be taken into account.

In our case, we use Scenario 1, which contains six shelves placed side-by-side. The robot’s task in this scenario is to pick up all the shelves one by one and move them to a different designated area.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/mundo1.PNG)

Scenario 2 is larger and includes more shelves, but as mentioned, our implementation is based on Scenario 1.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/mundo2.PNG)

In addition, the exercise allows us to choose between two types of robots for transporting the shelves:

* Holonomic robot:
Has the same width and length, can rotate on the spot, and offers full omnidirectional movement.

* Ackermann-type robot:
Longer than it is wide and cannot rotate in place, which restricts its movement and requires a different motion model.

Because of these differences, the path-planning and navigation strategies must be adapted depending on which robot is used, as both their geometry and maneuverability affect how paths are generated and executed.

## 🔹 Approach

There are several ways to approach this exercise, and the solution can be progressively improved by refining how collisions and robot geometry are handled.

The simplest method is to treat the robot as a single point and check only one pixel of the map to verify whether a candidate trajectory is valid.
However, since the real robot has area, this requires modifying the map: obstacles must be inflated to create a safety margin. This prevents the point-based robot from colliding with shelves or walls during path computation.

```python
kernel = np.ones((7, 7), np.uint8)  # Tamaño del kernel de dilatación
nuevo_mapa = cv2.erode(nuevo_mapa, kernel, iterations=1)  # Realizar la erosión en el mapa
```

Even with inflated obstacles, this point-robot approximation is not ideal, because checking a single pixel often leads to suboptimal or unrealistic paths.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/engordado.PNG)

A more robust approach is to consider the actual geometry of the robot when validating states during path planning. Instead of inflating the environment, the planner checks whether the robot’s shape fits within the free space. This ensures that the robot only navigates through passages that are physically wide enough for it to pass.

Additionally, the robot’s geometry changes depending on the task phase:

* On the way to the shelf:
The collision model corresponds to the robot’s base footprint.

* On the return trip while carrying the shelf:
The collision model must match the combined geometry of the robot plus the shelf, which is usually larger.
This is crucial to avoid collisions when transporting the shelf.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/sin_engordar.PNG)

The robot type also plays a key role: switching from the holonomic robot to the Ackermann robot changes the footprint and the motion constraints.
Although both robots share the same effective geometry once a shelf is mounted on top, their free-movement geometry differs significantly.
For example:

* The holonomic robot is symmetric and can rotate in place.

* The Ackermann robot is longer, cannot turn on the spot, and therefore requires different feasible paths.

All these factors must be considered to ensure correct and realistic trajectory planning in every stage of the task.

## 🔹 Coordinates Conversion

To convert points between the 3D world coordinates and the 2D map coordinates, I first determined the transformation matrix and its inverse.
The approach consisted of printing the robot’s real-world position continuously in the console and manually testing corresponding pixel locations on the map.

By drawing circles on the map at candidate pixel positions and comparing them to the robot’s actual position in the environment, I incrementally adjusted the pixel values until they accurately matched the real-world locations.
Once several matching point pairs were identified, I used them to compute the homography matrix that maps world coordinates to map coordinates.
The resulting transformation matrix is:

```python
M = np.array([
    [-0.0510630640, -20.0275309,   206.243436],
    [-21.1323511,    0.00906575395,141.720982],
    [0.0,            0.0,           1.0]
])

M_inv = np.linalg.inv(M)
```

With both matrices available, I implemented two functions that allow converting points:

* From world coordinates to map coordinates (using M)
```python
def world_to_map(x, y):
    p = np.array([x, y, 1.0])
    u, v, _ = M @ p
    return int(round(u)), int(round(v))

```
* From map coordinates back to world coordinates (using M_inv)
```python
def map_to_world(u, v):
    p = np.array([u, v, 1.0])
    x, y, _ = M_inv @ p
    return x, y
```
This enables accurate positioning on the occupancy map and ensures that the robot’s location is consistent across both representations.

## 🔹 Path Planning

The `plan_path function` is in charge of figuring out how the robot should move from a starting point to a destination without hitting any obstacles. To do this, it first defines a helper function called `isStateValid`, which checks whether a position on the map is safe. When the robot is moving normally, only a small area around the robot is checked. However, when it is carrying a shelf, a larger area is used to match the size of the shelf, making sure the robot won’t collide with anything on the way back.

After that, the function sets up a 2D space that represents all possible positions the robot can take on the map. It then tells the planner where the robot starts and where it needs to go. The planner used is RRT*, which tries to find a good path that avoids obstacles and stays as short as possible.

The planner is given up to 10 seconds to find a valid path. If it succeeds, the path is simplified to remove unnecessary points, and then returned as a list of coordinates the robot will follow. If no safe path is found, the function returns `None`.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/path.PNG)

## 🔹 Geometry

In the `isStateValid` function, the robot’s footprint is used to determine whether a candidate state is free from collisions. Two different geometries are defined depending on the robot’s current task:

* Normal navigation (robot alone):
A safety margin around the robot is defined, typically a circular region, to check whether the path is clear. This ensures that the robot does not get too close to obstacles while moving.

* Carrying a shelf:
When the robot transports a shelf, its collision geometry is updated to match the dimensions of the shelf. This ensures that the planner only considers states where the combined robot-and-shelf footprint can safely pass. Without this adjustment, the robot could collide with obstacles during the return trip.

The code implements this by computing a bounding box (or radius) around the robot depending on the `carrying` flag, then checking all pixels in that region for occupancy. This approach allows dynamic adjustment of the collision model based on the robot’s state, ensuring safe navigation under all conditions

```python
    def isStateValid(state):
        u, v = int(state[0]), int(state[1])
        u = np.clip(u, 0, map_img.shape[1] - 1)
        v = np.clip(v, 0, map_img.shape[0] - 1)

        if carrying:
            half_h = 50 // 2
            half_w = 22 // 2

            u_min = max(u - half_w, 0)
            u_max = min(u + half_w, map_img.shape[1] - 1)
            v_min = max(v - half_h, 0)
            v_max = min(v + half_h, map_img.shape[0] - 1)

        else:
            radius = 10
            u_min = max(u - radius, 0)
            u_max = min(u + radius, map_img.shape[1] - 1)
            v_min = max(v - radius, 0)
            v_max = min(v + radius, map_img.shape[0] - 1)

        patch = map_img[v_min:v_max+1, u_min:u_max+1]
        return patch.size > 0 and np.all(patch != 0)
```

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/estanteria_encima.PNG)

## 🔹 Following Objectives

The `move_to_goal` function is used to navigate the robot toward target points along a planned path. It implements a simple proportional controller that continuously adjusts the robot’s orientation and speed to minimize distance and angular error relative to the goal. First, the robot aligns itself with the target direction, and only once properly oriented does it move forward toward the point. Linear and angular velocities are limited to predefined maximums to prevent overshooting or deviating from the trajectory, ensuring smooth and accurate navigation throughout the path.

```python
def move_to_goal(x_goal, y_goal, Kp_v=1, Kp_w=1, v_max=0.1, w_max=0.1, dist_threshold=0.05, angle_threshold=0.05):
    state = "turn"
    dt = 0.05

    while True:

    ...

        if state == "turn":
            if abs(angle_error) < angle_threshold:
                state = "forward"
                HAL.setV(0)
                HAL.setW(0)
            else:
                w = Kp_w * angle_error
                w = max(min(w, w_max), -w_max)
                HAL.setV(0)
                HAL.setW(w)

        elif state == "forward":
            if dist < dist_threshold:
                HAL.setV(0)
                HAL.setW(0)
                break
            v = Kp_v * dist
            w = Kp_w * angle_error
            v = max(min(v, v_max), -v_max)
            w = max(min(w, w_max), -w_max)
            HAL.setV(v)
            HAL.setW(w)
```

## 🔹 Problems

Several challenges arose during the implementation of this exercise.

The first issue was related to path planning when only a single point of the robot was checked against the map, with obstacles inflated to prevent collisions. Even though this approach prevented immediate collisions, the resulting paths were not entirely safe. The robot sometimes attempted to pass through areas where shelves were already placed, inadvertently displacing them and producing undesired outcomes. This problem was solved by incorporating the actual geometry of the robot into the collision checks, eliminating the need to artificially inflate obstacles and resulting in more reliable paths.

Another problem occurred when the robot carried a shelf. In the simulation, because the shelf is not rigidly fixed to the robot, it can slightly shift during transport. This sometimes prevents the shelf from being perfectly aligned or placed straight in the world, which is not an issue with the code itself, but rather a limitation of the simulation environment, where low friction and resistance can lead to positioning errors.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/colocadas.PNG)

## 🔹 Results

The video shows the robot operating at 3× speed, demonstrating the complete shelf relocation task. The robot first has access to both the initial positions of the shelves and their final target locations. For each shelf, the process is as follows: the path from the robot’s current position to the shelf is calculated, the robot aligns itself and picks up the shelf, and the shelf is temporarily removed from the map. Next, a path is planned to the shelf’s final destination, and the robot carries the shelf to that location. Once placed, the shelf’s position is updated on the map. This process is repeated for all shelves sequentially until all of them have been relocated to the designated area.

The video clearly illustrates the robot’s ability to navigate, lift, transport, and place shelves while dynamically updating the environment and following the planned paths.

[![Ver video en YouTube](https://img.youtube.com/vi/1pRVfTtRfwI/0.jpg)](https://www.youtube.com/watch?v=1pRVfTtRfwI)