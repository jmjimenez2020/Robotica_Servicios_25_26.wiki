# Autoparking

## 🔹 Goal
The goal of this code is to implement an autonomous parking system for a robot that can park in various parking scenarios. The robot uses laser sensors to detect parking spaces and other cars, and the algorithm allows the car to navigate into the spot, align with surrounding cars, and park.
![car](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/autoparking/car.PNG)

## 🔹 Scenarios
The parking algorithm is divided into three main situations, each with specific behavior depending on the number and position of reference cars:

* Parking between two cars (one in front and one in the back).

* Parking with a car in front (only one reference car, and the robot parks behind it).

* Parking with a car in the back (only one reference car, and the robot parks in front of it).

Each of these cases follows a basic common structure, but the control maneuvers differ based on the position and requirements of the reference car. Let’s see each of these cases:

1. Parking Between Two Cars (PARKING_2_CARS)

> In this case, the robot needs to park between two cars: one in front and one in the back. This requires the robot to align with both cars, ensuring it's centered and positioned correctly. First, the robot positions itself next to the front car. Then, the code it's divided into different phases. In the first, it rotates to face the parking spot correctly. Then, it moves backwards. In the third, the robot enters the parking space (with both cars as references). Finally, the robot adjusts to align itself between the two cars. This process is complex because the robot needs to maintain an equilibrium between both cars and stay centered to avoid any collisions.

2. Parking with a Car in Front (PARKING_CAR_FRONT)

> In this scenario, there’s only one car in front, and the robot needs to park behind that car. This is simpler than parking between two cars because the robot only has to align with the car in front. The robot first detects the car in front. After detection, it aligns with the car. If not fully aligned, it makes adjustments. Once aligned, it moves to the ALIGN_CAR_FRONT_PHASES phase, where it performs a series of specific maneuvers to park. The parking maneuvers here are simpler compared to the case with two cars, as it only needs to avoid colliding with the car in front

3. Parking with a Car in the Back (PARKING_CAR_BACK)

> In this case, the robot needs to park in front of the car. Similar to the previous case, there’s only one reference car, but here the robot needs to perform the maneuver in reverse. The robot first faces the parking space moving forward. Then, it starts aligning with the line going backwards. During the reverse phase, it adjusts its position using the laser sensor readings. This case is simpler in terms of maneuvers.

## 🔹 Searching Spot
The process of finding a parking spot is a critical first step in the parking algorithm. In this phase, the robot uses its laser sensors to scan for spots on the right side of the road, dividing the environment into different zones. This allows the robot to detect and evaluate potential parking spaces more efficiently.

1. **Laser Data Collection:**
The robot continuously collects data from its laser sensors (front, right, and back), which provide a detailed view of the surroundings. The right laser sensor, in particular, is used to scan the environment on the right side of the robot. This data helps the robot identify obstacles in the potential parking zones, which is essential for determining whether a space is free.

![laser](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/autoparking/laseres.PNG)


2. **Spot Validation:**
Once the robot detects a potential parking area, it checks whether the space meets certain criteria. The robot evaluates the distance between obstacles using predefined thresholds. If the space is too narrow or obstructed, it is discarded as a potential parking spot. The robot uses the laser data to ensure there is enough room for the car to fit.

![laser](https://raw.githubusercontent.com/jmjimenez2020/Robotica_Servicios_25_26/main/media/autoparking/spot_laser.PNG)

3. **Determining Parking Zones:**
The robot divides the environment into four key zones for scanning. These zones are defined to ensure that the robot checks both proximity and position accurately. The right laser is used to scan each zone and determine if there is enough free space to park:

* "Front-close": The area directly in front of the robot and close to it.

* "Front-far": The area directly in front but farther away from the robot.

* "Back-close": The area directly behind the robot and close to it.

* "Back-far": The area directly behind but farther away from the robot.

4. **Confirming the Parking Spot:**
Once a potential parking zone is identified using the right laser, the robot then uses additional sensors to confirm the availability of space in that zone. Depending on which zone was detected, the robot may use either the front laser or the back laser to confirm the presence of enough free space. For example:

* In the "front-close" and "front-far" zones, the right laser initially checks for free space, and the front laser is used to confirm the space’s availability.

* In the "back-close" and "back-far" zones, the right laser scans for potential spots, with confirmation from the back laser to ensure that the area is clear of obstacles and the robot can park without hitting anything.

5. **Selecting a Parking Spot:**
Once a valid parking spot is identified and confirmed, the robot moves forward to position itself for parking. Depending on the situation (parking between two cars, parking in front of a car, or parking behind a car), the robot will begin the appropriate maneuver to align with the spot. If no valid spot is found, the robot continues to search until a suitable space is detected.

```python
def find_parking_spot_combined(laser_right, laser_front, laser_back,
                               threshold=THRESHOLD_FREE, min_free_count=45):
    vals_r = safe_values(laser_right)
    if not vals_r:
        return None

    zones = [
        ("trasera_lejana", 0, 45, laser_back, 90, 135),
        ("trasera_cercana", 45, 90, laser_back, 135, 180),
        ("delantera_cercana", 90, 135, laser_front, 0, 45),
        ("delantera_lejana", 135, 180, laser_front, 45, 90),
    ]

    for zone_name, start_r, end_r, confirm_laser, start_c, end_c in zones:
        right_ok = check_laser_segment_free(laser_right, start_r, end_r,
                                            threshold=threshold, min_free_count=min_free_count)
        if not right_ok:
            continue

        confirm_ok = check_laser_segment_free(confirm_laser, start_c, end_c,
                                              threshold=threshold, min_free_count=min_free_count // 2)

        if confirm_ok:
            return zone_name

    return None
```

## 🔹 Aligning car
The alignment phase is critical for the parking algorithm to ensure that the robot parks accurately without colliding with other vehicles. Depending on the specific parking scenario, the alignment process varies. Below, we will explain the alignment process for each case where alignment is necessary, as well as when it's not needed.

1. **PARKING_2_CARS: Parking Between Two Cars (One in Front, One Behind)**

> In this case, the robot needs to park between two cars: one in front and one behind. The robot must align with the car in front before it begins reversing into the parking space to avoid collisions with both cars. The function uses the front laser sensor to detect the car in front. The robot approaches the car using the front laser to get close to it. Once it is near, it switches to reading the back laser to ensure that the robot is perfectly aligned with the car in front and then it starts the reverse parking maneuver.

2. **PARKING_CAR_FRONT: Parking Behind a Reference Car**

> In this scenario, the robot needs to park behind a reference car. The robot must align with the car in front to ensure smooth parking. Similar to the previous case, the robot needs to be aligned with the car in front to park accurately. It’s essential to ensure the robot doesn’t hit the car ahead as it moves backward into the space. This works similarly to the PARKING_2_CARS case. The robot first uses the front laser to detect the car in front and approach it. When the robot is close enough to the car, it switches to the back laser to verify alignment. If the back laser indicates that the robot is aligned correctly, it can proceed with the parking maneuver.

```python
def align_with_front_car(laser_front, laser_back, yaw,
                         front_range=(0, 9), back_range=(165, 175),
                         target_yaw=0.0, speed=0.5, front_detected=False):

    vals_f = safe_values(laser_front)
    vals_b = safe_values(laser_back)

    if not vals_b:
        v = speed
        w = point_or(yaw, target_yaw)
        return v, w, False, front_detected

    if not front_detected:
        front_vals = vals_f[front_range[0]:front_range[1]]
        if not front_vals or not all(d != float('inf') for d in front_vals):
            v = speed
            w = point_or(yaw, target_yaw)
            return v, w, False, False
        else:
            front_detected = True

    back_vals = vals_b[back_range[0]:back_range[1]]
    if not back_vals or all(d == float('inf') for d in back_vals):
        v = speed
        w = point_or(yaw, target_yaw)
        return v, w, False, front_detected
    else:
        v, w = 0.0, 0.0
        return v, w, True, front_detected
```
3. **PARKING_CAR_BACK: Parking in Front of a Reference Car**
> In this case, the robot needs to park in front of a reference car. The robot needs to move forward to park in the space. In this scenario, the robot doesn’t need to align with the car in front. Instead, it passes the reference car, and once the robot has surpassed the car, it simply needs to drive forward into the space. The alignment is unnecessary because the robot is moving forward, not reversing into the spot. In this case the function "align_with_front_car" is not used.

## 🔹 States
In the parking algorithm, the robot transitions through several states, each representing a specific phase of the parking process. These states are designed to handle different aspects of the parking maneuver, from initialization to parking and final positioning. As the robot progresses, it moves from one state to another based on its sensor data and the actions it needs to perform. Each state has its own set of conditions and behaviors. We'll go through each state in detail, highlighting the key actions, decision points, and sensor-based responses that make the parking process smooth and precise.

### 🟡 INIT
This is the initial state where the robot prepares for parking. It moves forward before starting to gather sensor data. The robot will stay in this state for a specified duration before transitioning to the next phase: searching for a parking spot.

### 🟡 SEARCH_SPOT
The robot scans the environment using laser sensors to find potential parking spaces. It checks for clear areas in different zones around the robot. If a suitable spot is found, the robot transitions to searching for reference cars. If no spot is found, it keeps searching.

### 🟡 SEARCH_REFERENCES
In this state, the robot detects the presence of reference cars, either in front, behind, or both. Based on the detected cars, the robot selects the appropriate parking strategy (parking in front, behind, or between two cars). It moves to the next phase once reference cars are identified.

### 🟡 PARKING_CAR_FRONT
The robot parks behind a reference car. It first aligns with the car in front using laser readings and gradually moves backward into the parking space. This state involves precise control to ensure the robot doesn’t collide with the reference car.

### 🟡 PARKING_CAR_BACK
The robot parks in front of a reference car by aligning itself directly with the space. Unlike the other parking states, it doesn’t need to align with the car behind. The robot moves forward, passes the reference car, keeps moving forward facing the spot to enter, and then backs up into the parking space.

### 🟡 PARKING_2_CARS
The robot parks between two reference cars. It first aligns with the space, then moves backward while monitoring the environment to ensure it doesn't hit either of the cars. This state involves more complex maneuvering to maintain proper position between the two vehicles.

### 🟡 APPROACHING_CAR_FRONT
The robot approaches the car in front in preparation for parking. It moves forward to get into position for aligning with the front car. The robot continues until it is ready to transition to parking behind the car.

### 🟡 ALIGN_2_CARS
This state is triggered when the robot is parking between two cars. It uses sensor data to align itself with both cars. The robot makes precise adjustments to ensure it is perfectly positioned before beginning the parking maneuver.

### 🟡 ALIGN_CAR_FRONT_PHASES
The robot is aligning itself with the reference car in front. This involves a series of steps: facing the spot, moving back to adjust, and finally entering the parking space. The robot uses laser readings from the front and rear to guide these maneuvers.

### 🟡 ORIENTING_2_CARS
Once the robot is between two cars, it adjusts its orientation to fit correctly within the space. It moves forward and backward as needed to avoid hitting either of the parked cars. This final alignment ensures the robot is parked safely.

### 🟡 STOP
This state is the final stop after the robot has completed parking. The robot halts its movement, signaling the end of the parking process. It will remain in this state until a new task is assigned or the process is reset.

## 🔹 Comments
* Orientation and Initial Position:
The current code focuses on controlling the orientation of the robot, but not the position. While this works for maintaining the robot’s direction, a significant problem arises if the robot starts facing a direction that's far from its expected path. In such cases, the robot may attempt to correct its orientation, but if it drifts too much from its initial position, it might struggle to detect parking spots effectively, or it might not even see certain spots due to the changed perspective. A more robust approach would be to check the robot's initial position and ensure it’s within a specific range of the expected starting position before proceeding with the parking spot search. Once the robot is near or at the desired position, it can then begin searching for available spots. This would prevent the robot from missing parking spaces simply because its starting point was too far off.

* Naming Conventions:
The naming conventions used for the parking states—PARKING_CAR_FRONT and PARKING_CAR_BACK—can be a bit confusing. These names refer to the relative position of the reference car, but the actions the robot takes are the opposite of what the state names suggest.

> PARKING_CAR_FRONT: This state refers to the robot parking behind a reference car, not in front of it. The robot will align itself with the car and then back up into the parking spot.

> PARKING_CAR_BACK: This state refers to the robot parking in front of a reference car. In this case, the robot will drive forward to enter the parking space after it’s aligned with the spot.

* Repetitive Code and Encapsulation:
There are several sections of the code where the same logic is repeated in different states, particularly when dealing with laser data and checking whether a parking spot is available. This kind of repetitive code could lead to maintenance challenges and increases the risk of errors. To avoid repeating code, the logic for laser readings and parking spot detection could be encapsulated into a single function or set of functions. For example, a unified function could handle, checking for available parking spots based on laser data, verifying if a parking spot is valid, aligning the robot with the parking spot or reference car. This would make the code more modular and easier to maintain. Even if time constraints prevented this in the current iteration, it’s something to consider for future updates or improvements.

## 🔹 Results
Scenario 1: Parking Behind a Car (PARKING_CAR_BACK)
The car aligns with the vehicle behind and moves forward to park into the spot.

[![Ver video en YouTube](https://img.youtube.com/vi/P22dJJrqPP4/0.jpg)](https://www.youtube.com/watch?v=P22dJJrqPP4)

Scenario 2: Parking in Front of a Car (PARKING_CAR_FRONT)
The car aligns with the vehicle in front and reverses into the parking spot.

[![Ver video en YouTube](https://img.youtube.com/vi/bTLep0F81Wc/0.jpg)](https://www.youtube.com/watch?v=bTLep0F81Wc)

Scenario 3: Parking Between Two Cars (PARKING_2_CARS)
The car parks between two vehicles, adjusting its position and alignment to fit into the space.

[![Ver video en YouTube](https://img.youtube.com/vi/lerhL8XYW28/0.jpg)](https://www.youtube.com/watch?v=lerhL8XYW28)
