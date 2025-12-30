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
When exploring the house, a laser sensor is used to measure the distances between the robot and surrounding obstacles. Since the laser provides 360-degree coverage, the rays are divided into four sectors, although in practice only three of them are used. For each sector, a range of laser readings is scanned and the minimum distance within that sector is selected. This information is used in the `forward` and `turn` states, as explained in the following section.

```python
def get_sectors(laser_data):
    values = laser_data.values  # Laser readings as a list of distances

    def min_valid(distances):
        # Filter out invalid (zero or negative) measurements and return the minimum distance
        valid = [d for d in distances if d > 0]
        return min(valid) if valid else float('inf')

    # Divide the 360° laser scan into four main sectors
    sectors = {
        "front": min_valid(values[350:360] + values[0:10]),
        "left":  min_valid(values[60:120]),
        "right": min_valid(values[240:300]),
        "back":  min_valid(values[170:190])
    }

    return sectors
```
### 🟡 Forward State
For the `forward` state, we consider the front sector, which continuously checks if the minimum distance is less than 1 meter. If it is not, the robot continues in the forward state. However, if it is, we switch to the turn state. Before switching, the left and right sectors are also checked, and the robot turns in the direction with the greater distance.

### 🟡 Turn State
For turning, we set a random turning duration and a fixed angular velocity. This way, each time the robot explores the house, it follows a random path, and we can verify that the robot correctly localizes itself on the map regardless of its current path or position.

## 🔹 Odometry
When there are tags in the image, we don’t encounter many problems, since we can extract the robot’s position relative to them, as we will explain in the next section. But before that, let’s see what we do when we are unable to detect any tags in the image.

If this happens at a moment when a tag was previously detected, the process is not very complex. What we do is take the last known position calculated when the marker was detected, and add the increments obtained in each axis—both x and y—as well as the yaw. We keep summing these increments to the values from the previous iteration. In this way, we accumulate all the increments, and the robot remains approximately well-localized until it detects a marker again.

```python
        odom = HAL.getOdom()

        if last_odom is not None and RT_world_robot_est is not None:

            # Compute odometry increments since the last update
            dx = odom.x - last_odom.x
            dy = odom.y - last_odom.y
            dyaw = odom.yaw - last_odom.yaw

            # Extract current estimated position from the world transformation
            pos = RT_world_robot_est[:3, 3]

            R = RT_world_robot_est[:3, :3]

            # Recover the current yaw angle from the rotation matrix
            yaw_est = math.atan2(R[1,0], R[0,0])

            # Update position and orientation using odometry increments
            pos[0] += dx
            pos[1] += dy
            yaw_est += dyaw

            RT_world_robot_est[:3, 3] = pos

            # Rebuild the rotation matrix from the updated yaw angle
            RT_world_robot_est[:3, :3] = [
                [math.cos(yaw_est), -math.sin(yaw_est), 0],
                [math.sin(yaw_est),  math.cos(yaw_est), 0],
                [0, 0, 1]
            ]

            last_odom = odom
```

## 🔹 PnP
The function first checks whether a tag is detected. If no tag is present, it returns None. If a tag is detected, the 3D coordinates of its corners are defined relative to the tag’s own reference frame, assuming it lies on the XY plane. These points are then matched with the corresponding 2D image points extracted from the camera image.

Using these 3D-2D correspondences, the PnP algorithm computes the rotation and translation that describe the tag’s pose in the camera frame. This information is then converted into a 4×4 homogeneous transformation matrix, combining rotation and translation, which can be used later to calculate the robot’s position relative to the world.

```python
def compute_pnp(closest_tag, camera_matrix, dist_coeffs, tag_size=0.24):
    # Define 3D coordinates of the tag corners in its own frame (Z=0, tag in XY plane)
    half_size = tag_size / 2
    object_points = np.array([
        [-half_size, -half_size, 0],
        [ half_size, -half_size, 0],
        [ half_size,  half_size, 0],
        [-half_size,  half_size, 0]
    ], dtype=np.float32)

    # Get corresponding 2D image points from the detected tag
    image_points = closest_tag.corners.astype(np.float32)

    # Solve the PnP problem to estimate rotation (rvec) and translation (tvec)
    success, rvec, tvec = cv2.solvePnP(
        object_points,
        image_points,
        camera_matrix,
        dist_coeffs,
        flags=cv2.SOLVEPNP_ITERATIVE
    )

    # Convert rotation vector to a 3x3 rotation matrix
    R, _ = cv2.Rodrigues(rvec)

    # Build 4x4 transformation matrix from camera to tag
    RT_cam_tag = np.eye(4)
    RT_cam_tag[:3, :3] = R
    RT_cam_tag[:3, 3] = tvec.flatten()

    return RT_cam_tag
```
## 🔹 Computing Robot Pose
With PnP, what we have done is calculate an RT (rotation-translation) matrix, so we need to combine several of these to extract the robot’s position in the world. First, we obtain the position of the tag we are currently observing in the world as an RT matrix as well, since the goal is to multiply all the RT matrices we have and from there obtain the estimated position.

Once we have this `RT_world_tag`, the next step is to apply a rotation to transform the camera axes to the world axes, since they do not coincide, and this would cause problems when calculating positions. Finally, we need the inverse of the RT matrix calculated with PnP to estimate the position of the tag relative to the camera.

Having these three RT matrices, we can multiply them in the following way to obtain the estimated position of the robot as a new RT, from which we can extract all the information we need.

```python
RT_world_tag = rpy_to_rt(*tag_pos)

R_c2w = np.array([
                [ 0, 0, -1],
                [ -1, 0, 0],
                [ 0, 0, 1]
            ])

            RT_c2w = np.eye(4)
            RT_c2w[:3,:3] = R_c2w

RT_cam_tag = compute_pnp(closest_tag, camera_matrix, dist_coeffs)

RT_world_robot_est = RT_world_tag @ RT_c2w @ np.linalg.inv(RT_cam_tag)
```
![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/marker_visual_loc/estimated.png)

## 🔹 Comments
It is important to clarify one thing, as we can observe, there are some inaccuracies when calculating the robot’s exact position relative to a tag when it is at a considerable distance. However, the error is acceptable, since by continuously updating the position, it gets corrected as the robot approaches the tag and eventually finds a more precise location. Additionally, because odometry is used and it is not accurate to the millimeter, small variations from the robot’s real position can be observed. Nevertheless, overall, the robot’s behavior is appropriate.

![robot](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/marker_visual_loc/rutas.png)

## 🔹 Results
Next, a video is shown at 4× speed of the code running to observe the results obtained.

[![Ver video en YouTube](https://img.youtube.com/vi/kWuU9aa_Iks/0.jpg)](https://www.youtube.com/watch?v=kWuU9aa_Iks)