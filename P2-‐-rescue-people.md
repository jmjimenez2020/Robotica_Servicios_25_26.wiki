# Rescue People

## 🔹 Goal
This project aims to implement an autonomous algorithm that enables a quadrotor to detect human faces, 
determine the locations of missing people, and save these coordinates for future rescue procedures. 
The drone begins its mission positioned above the rescue boat, which serves as its base of operations. 
After takeoff, it must navigate toward the accident zone, where it uses the ventral camera to detect the 
faces of potential survivors and record their coordinates for later rescue actions. Once the drone’s battery 
level becomes low, it must automatically return to the boat to safely land and report the detected locations.

![Drone](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/rescue_people/Captura%20desde%202025-10-26%2013-11-48.png)

## 🔹 Coordinates

The mission begins with the provided positions of both the safety boat and the potential survivors.  
The boat is located at **40°16’48.2” N, 3°49’03.5” W**, while the victims are expected to be near **40°16’47.23” N, 3°49’01.78” W**.  

Since the drone operates using **UTM coordinates** for navigation, these GPS locations must be converted to UTM. To perform this conversion, an online tool called [converter](https://franzpc.com/apps/conversor-coordenadas-geograficas-utm.html) was used, which transforms GPS coordinates into UTM coordinates suitable for the drone’s local frame calculations.

Once the GPS positions are converted to UTM, the drone needs to operate in a **local coordinate frame** relative to its starting position above the safety boat.  

- The function `utm_to_drone_coords()` converts UTM coordinates of the victims into the drone’s local frame `(x, y)` relative to the boat. This allows the drone to calculate distances and directions for navigation. 
```python
def utm_to_drone_coords(utm_start, utm_target):
    utm_east_start, utm_north_start = utm_start
    utm_east_target, utm_north_target = utm_target

    x_relative = utm_north_target - utm_north_start
    y_relative = utm_east_target - utm_east_start
    
    return y_relative, x_relative
``` 
- The function `drone_to_utm_coords()` transforms the local coordinates of any detected survivors back into **UTM coordinates**, enabling the rescue team to know their precise global location.
```python
def drone_to_utm_coords(utm_start, drone_coords):
    utm_east_start, utm_north_start = utm_start
    y_relative, x_relative = drone_coords

    utm_east_victim = utm_east_start + y_relative
    utm_north_victim = utm_north_start + x_relative

    return [utm_east_victim, utm_north_victim]
``` 
This two-way conversion ensures accurate navigation and reporting: the drone can fly relative to the boat while still providing real positions of the detected victims.


## 🔹 Face Detection

## 🔹 Drone Control

## 🔹 States

### 🟡 Rotating

### 🟡 Approach

### 🟡 Detect_faces

### 🟡 Return_boat

### 🟡 Boat_reached

## 🔹 Comments

## 🔹 Results