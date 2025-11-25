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

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/engordado.PNG)

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/sin_engordar.PNG)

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

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/path.PNG)

## 🔹 Geometry

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/estanteria_encima.PNG)


## 🔹 OMPL

```python
```

## 🔹 Following Objectives

## 🔹 Problems

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/amazon_warehouse/colocadas.PNG)


## 🔹 Results
[![Ver video en YouTube](https://img.youtube.com/vi/1pRVfTtRfwI/0.jpg)](https://www.youtube.com/watch?v=1pRVfTtRfwI)