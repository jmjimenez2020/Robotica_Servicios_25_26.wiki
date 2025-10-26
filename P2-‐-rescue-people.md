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

```python
# UTM coords [east, north]
UTM_START_POS = [430492, 4459162] 
UTM_VICTIMS_POS  = [430532, 4459131]
```
![People](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/rescue_people/Captura%20desde%202025-10-26%2013-12-06.png)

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

In order to detect victims and store their positions we need a way of determining there is a person there. For that we use the **Haar Cascade classifiers** from OpenCV, which is able to recognize a face in an image. To load the classifier we need the next line in the code:

```python
face_cascade = cv2.CascadeClassifier(cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')
```

This method works well for images where faces are vertical or close to it. However, in ventral images captured by the drone, the orientation of the victim may vary relative to the drone. To fix that, the image is rotated (18 times) in fixed angular steps (20º) to ensure that faces can be detected regardless of orientation.

```python
for i in range(18):
    angle = i * 20 
    h, w = gray_original.shape[:2]
    center = (w // 2, h // 2)

    # Compute the rotation matrix for the current angle
    rot_mat = cv2.getRotationMatrix2D(center, angle, 1.0)

    # Apply the rotation to the masked grayscale image
    rotated = cv2.warpAffine(gray_masked, rot_mat, (w, h))

    # Detect faces in the rotated image using the Haar Cascade classifier
    faces = face_cascade.detectMultiScale(rotated, scaleFactor=1.1, minNeighbors=6, minSize=(25, 25), maxSize=(80, 80))
```
Then, when a face is found we need to transform back to the original image coordinates, as we had the image rotated. This is necessary so that the victim can be localized in the drone's reference frame. This approach allows the drone to reliably detect potential victims while performing the spiral search, regardless of the orientation of their faces relative to the drone’s ventral camera.

![Face Detection](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/rescue_people/Captura.PNG)

## 🔹 Drone Control

We were given some functions in the exercise that made the drone move. I chose the mode that I thought would best fit each task. The three following drone control functions are non-blocking, i.e. each time you send a new command to the aircraft it immediately discards the previous control command.

1. **Position control**  
   HAL.set_cmd_pos(x, y, z, az) — command absolute position (x, y, z) in meters and yaw az in radians, referenced to the takeoff point (map frame).

2. **Velocity control**  
   HAL.set_cmd_vel(vx, vy, vz, az) — command linear velocities in the drone body frame (vx, vy, vz in m/s) and yaw rate az (rad/s).

3. **Mixed control**  
   HAL.set_cmd_mix(vx, vy, z, az) — command linear velocities vx, vy (m/s), an absolute height z (m, relative to takeoff), and a yaw rate az (rad/s). This combines velocity-level lateral control with position-level vertical control.

During the approach to the victims zone, the `set_cmd_mix()` function was used. This mixed control is convenient for a flight to an objective while we keep track of not losing height, so that the drone doesn't fall. In the spiral the function `set_cmd_vel()` was the chosen one. In the state Detect_faces positions of the spiral are calculated and we could have `used set_cmd_pos()`, but I decided to asign velocities to reach those targets, so that I could control that the drone's height is always around the desired one.

Also, it's important to know there are two ways of flying the drone towards an objective. The first one is **Heads-Free Mode**, in which we have no yaw control, the initial orientation is fixed and the drone may fly sideways or backwards. Multi-rotors can do this, but it is not ideal if you want the drone to face specific points of interest. The second way is **Nose-Forward Mode**, in which the drone points toward the reference. This is better for perception (frontal/ventral cameras) and motion.

The solution I developed uses the Nose-Forward behaviour to approach victim's area, and while describing the spiral and detecting faces, the drone uses Heads-Free Mode mode. Yaw is calculated with the difference between drone's yaw and the angle to the target. This value will be used in the state Rotating.
```python
# Compute angle from the drone to the victim's zone and the error
    angle_to_target = math.atan2(dy, dx)
    yaw_error = normalize_angle(angle_to_target - yaw)
```

## 🔹 States
The drone operates through several distinct states, each designed to guide it through the rescue mission efficiently. These states define how the drone takes off, navigates toward the accident zone, searches for survivors, and returns to the safety boat. Each state will be explained in detail below.

### 🟡 Rotating

### 🟡 Approach

### 🟡 Detect_faces

### 🟡 Return_boat

### 🟡 Boat_reached

## 🔹 Comments

I had a problem with the platform and I couldn't see the console, so the prints were not shown I didn't know if I was doing the exercise correctly. To fix that I came up with the following solution. What I decided to do is showing a text on top of the ventral and frontal images, so that I visualize when a victim has been found, and the complete list of the coords that have already been found. Also, when the drone lands on the boat the list is shown again. This part of the code was only added because the console wasn't working well. These are two photos of how the lists are shown, the first one is when the drone is still searching for victims and the second is once it has arrived at the boat.

![list](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/rescue_people/Captura%20desde%202025-10-26%2013-15-23.png)
![listv](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/rescue_people/Captura%20desde%202025-10-26%2013-14-53.png)

The drone’s **battery duration** was set to **1200 seconds**, defining the maximum operational time before initiating the return-to-boat procedure.  
This parameter can be adjusted depending on the desired mission length — a shorter duration for quick searches, or a longer one to allow the drone to perform extended spiral scanning and increase the probability of detecting additional victims.

## 🔹 Results

The implemented algorithm successfully guides the drone through all phases of the rescue operation.  
Starting from the safety boat, the drone takes off, navigates toward the accident zone, and executes the spiral search pattern while detecting potential victims through face recognition.  
The positions of all detected victims are stored in local frame coordinates and transformed to UTM once the drone returns to its base.

[![Ver video en YouTube](https://img.youtube.com/vi/kKq_3Yv48tA/0.jpg)](https://www.youtube.com/watch?v=kKq_3Yv48tA)

This is a video showing the drone at 5x speed.
