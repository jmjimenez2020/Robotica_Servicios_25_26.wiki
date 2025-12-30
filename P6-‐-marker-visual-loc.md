## 🔹 Goal
The objective of this exercise is to estimate the position and orientation of a robot in a 2D environment by detecting and analyzing visual markers known as AprilTags.
In this process, a camera is used to identify the tags in the robot’s surroundings, and mathematical methods are applied to compute the robot’s position with respect to them.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/marker_visual_loc/robot_house.png)

## 🔹 Scenario
The environment consists of a house with visual markers distributed throughout it, similar to QR codes, which are used for detection and for estimating the robot’s position.
These markers are placed at a height of 0.8 meters and have a size of 0.3 × 0.3 meters. The robot moves around the house and continuously localizes itself using these markers.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/marker_visual_loc/map.png)

## 🔹 Camera Calibration
Before starting the detection of the markers, the camera used to extract this information must be calibrated. To do so, the intrinsic camera parameters, such as the focal length and the optical center, must be defined. This step is crucial to achieve an accurate estimation of the robot’s position.

A camera typically follows the pinhole model, and the parameters used in this case are:
```python
size = image.shape
focal_length = size[1]
center = (size[1] / 2, size[0] / 2)
camera_matrix = np.array(
    [[focal_length, 0, center[0]],
    [0, focal_length, center[1]],
    [0, 0, 1]],
    dtype="double",
)
dist_coeffs = np.zeros((4, 1))
```
## 🔹 Tags Detection
In this exercise, there are two important processes related to the tags that must be carried out. The first one is detecting them, since if we do not know where they are, we cannot extract any information. The second one is selecting which tag to use, because if several are detected, the information could become confusing or not relevant.

Additionally, as will be explained later, if the beacon is not visible at some point, we will rely on the increments obtained from odometry.

### 🟡 Finding Tag
To detect the tags, we first define a detector. The image from the robot’s camera, converted to grayscale, is then passed to this detector.
```python
detector = pyapriltags.Detector(searchpath=["apriltags"], families="tag36h11")

tags = detector.detect(gray)
```
### 🟡 Choosing Tag
Now we move on to the task of selecting the tag closest to the robot. This will be the one that appears with the largest size in the image. To do this, a function retrieves the corners of the visual markers and computes their area. If multiple tags are present in the image at the same time, only the one with the largest area is selected.

```python
def tag_area(tag):
    corners = tag.corners

    x_min, y_min = corners.min(axis=0)
    x_max, y_max = corners.max(axis=0)

    return (x_max - x_min) * (y_max - y_min)
```
### 🟡 Drawing Tag
Once the tag closest to the robot has been detected, its information is stored in a variable called `closest_tag`. From this variable, we can extract the corners, the center, and its ID in order to identify it. With this information, we draw the contour of the marker and its center, and we also display its ID nearby to verify that it is being detected correctly.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/marker_visual_loc/tag.png)

## 🔹 Exploration

### 🟡 Forward State

### 🟡 Turn State

## 🔹 Odometry

## 🔹 PnP

## 🔹 Computing Robot Pose
![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/marker_visual_loc/estimated.png)

## 🔹 Comments
![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/marker_visual_loc/rutas.png)

## 🔹 Results
[![Ver video en YouTube](https://img.youtube.com/vi/kWuU9aa_Iks/0.jpg)](https://www.youtube.com/watch?v=kWuU9aa_Iks)