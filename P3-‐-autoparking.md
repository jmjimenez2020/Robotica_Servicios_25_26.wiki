# Autoparking

## 🔹 Goal
The goal of this code is to implement an autonomous parking system for a robot that can park in various parking scenarios. The robot uses laser sensors to detect parking spaces and other cars, and the algorithm allows the car to navigate into the spot, align with surrounding cars, and park.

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

2. **Spot Validation:**
Once the robot detects a potential parking area, it checks whether the space meets certain criteria. The robot evaluates the distance between obstacles using predefined thresholds. If the space is too narrow or obstructed, it is discarded as a potential parking spot. The robot uses the laser data to ensure there is enough room for the car to fit.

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

## 🔹 Aligning car

## 🔹 States
In the parking algorithm, the robot transitions through several states, each representing a specific phase of the parking process. These states are designed to handle different aspects of the parking maneuver, from initialization to parking and final positioning. As the robot progresses, it moves from one state to another based on its sensor data and the actions it needs to perform. Each state has its own set of conditions and behaviors. We'll go through each state in detail, highlighting the key actions, decision points, and sensor-based responses that make the parking process smooth and precise.

### 🟡 INIT

### 🟡 SEARCH_SPOT

### 🟡 SEARCH_REFERENCES

### 🟡 PARKING_CAR_FRONT

### 🟡 PARKING_CAR_BACK

### 🟡 PARKING_2_CARS

### 🟡 APPROACHING_CAR_FRONT

### 🟡 ALIGN_2_CARS

### 🟡 ALIGN_CAR_FRONT_PHASES

### 🟡 ORIENTING_2_CARS

### 🟡 STOP

## 🔹 Comments

## 🔹 Results
