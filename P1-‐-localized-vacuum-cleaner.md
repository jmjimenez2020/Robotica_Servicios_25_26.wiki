# Localized Vacuum Cleaner

## Goal
The goal of this practice is to design and implement a navigation algorithm for an autonomous vacuum cleaner that uses its localization capabilities. The robot is provided with a map and can determine its current position within it. The main objective is to enable the robot to efficiently navigate and cover the largest possible area of the environment using the developed algorithm.

![Robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2016-21-51.png)

## Map  

For this exercise, we are provided with a map of the house, which can be loaded using:  

```python
MAP_IMAGE = cv2.imread('/resources/exercises/vacuum_cleaner_loc/images/mapgrannyannie.png', cv2.IMREAD_GRAYSCALE)
```
The robot is modeled as a single point. To ensure it does not collide with walls or obstacles, we dilate the obstacles on the map by at least half the size of the robot. This effectively increases the safety margin around obstacles.

Additionally, we reduce the map size due to certain matrix limitations. To do so, we apply a scaling factor that maintains both the proportions and structural details of the original map. The reasoning behind this adjustment will be explained in the next section.

![Map](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-46-28.png)


## Matrix

## Conversion from 3D to 2D


## Path 


## Travelling between cells



![Captura 2](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-46-58.png)

![Captura 3](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-47-18.png)

![Captura 4](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-47-35.png)

![Captura 5](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-47-50.png)

![Captura 6](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-48-07.png)

![Captura 7](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2015-57-38.png)

![Captura 8](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2016-20-49.png)

![Captura 9](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/Captura%20desde%202025-10-11%2016-21-02.png)


[![Ver video en YouTube](https://img.youtube.com/vi/XrPS1HdvaHY/0.jpg)](https://www.youtube.com/watch?v=XrPS1HdvaHY)
