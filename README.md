# COMP4034 Robotics - Minitask 3
## Group 30

### Team Members
- Mohammed Azeez
- Muhammed Mehboob

## Project Overview
This project implements an integrated autonomous navigation and computer vision system for the TurtleBot3. The robot performs a patrol mission between predefined waypoints using the ROS2 Navigation Stack (Nav2) while simultaneously scanning for green objects using an RGB-D camera. Upon detection, the robot interrupts its patrol to investigate the object's location.

### Project Structure
```
.
├── nav_package/
│   └── nav_package/
│       └── nav_node.py     # Navigation action client and state machine
├── eye_package/
│   ├── eye_package/
│   │   └── eye_node.py     # Computer vision and 3D coordinate extraction
│   └── launch/
│       └── mt3.launch.py   # Integrated system launcher
└── maps/                   # Map files for navigation
```

### Features
1. Autonomous Navigation:
   - Waypoint-based patrolling
   - ROS2 Nav2 Action Client integration
   - Dynamic goal cancellation and reassignment
   - State machine architecture (Patrol, Investigate, Wait)

2. Computer Vision:
   - Real-time green object detection (HSV Color Space)
   - Contour analysis and noise filtering
   - 3D coordinate extraction using depth data
   - Coordinate transformation (Camera frame to Map frame)

### Team Contributions

#### Mohammed Azeez
- Implemented the `nav_package` and `NavigationNode` class
- Developed the patrol state machine logic
- Integrated the Nav2 `NavigateToPose` action client
- Implemented the patrol interruption and resumption logic
- Handled coordinate system integration

#### Muhammed Mehboob
- Implemented the `eye_package` and `ImageSubscriber` class
- Developed HSV color filtering and contour detection algorithms
- Implemented depth data processing and 3D deprojection
- Handled TF2 transformations for object localization
- Created the integrated launch file system

### Technical Implementation
The project utilizes advanced ROS2 and Computer Vision concepts:
- **Action Clients**: For robust navigation control
- **TF2 (Transform Library)**: For transforming visual data into the global map frame
- **OpenCV Bridge**: For processing ROS image messages
- **Publisher-Subscriber**: For inter-node communication (`/green_object_location`)
- **Launch System**: For orchestrated node startup

### Running the Code
1. Build the packages:
   ```bash
   colcon build --packages-select nav_package eye_package
   ```

2. Source the setup file:
   ```bash
   source install/setup.bash
   ```

3. Launch the simulation (Terminal 1):
   ```bash
   ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py
   ```

4. Launch the Navigation Stack (Terminal 2):
   ```bash
   ros2 launch turtlebot3_navigation2 navigation2.launch.py map:=src/maps/my_map.yaml
   ```

5. Run the Integrated System (Terminal 3):
   ```bash
   ros2 launch eye_package mt3.launch.py
   ```

### Behavior Parameters
- **Patrol Waypoints**: 4 predefined locations
- **Vision Detection**: Green color (HSV Range: Lower[40,40,40], Upper[80,255,255])
- **Contour Filter**: Minimum area > 500 pixels
- **Investigation Wait Time**: 3 seconds
- **Control Loop Rate**: 1.0 Hz

### Design Decisions
1. **State Machine Architecture**:
   - Used a clear state machine (PATROL, INVESTIGATING, WAITING) to manage robot behavior, ensuring predictable transitions and easy debugging.

2. **Vision Processing**:
   - Implemented morphological operations (Open/Close) to reduce noise in the color mask.
   - Used the camera's intrinsic parameters for accurate 3D deprojection of pixel coordinates.

3. **Coordinate Transformation**:
   - Decoupled vision from navigation by transforming all detected object coordinates into the fixed `map` frame before publishing, allowing the navigation node to operate independently of the robot's current pose.

### Testing
The system was tested in the Gazebo simulation environment:
- Verified accurate patrolling between all waypoints.
- Confirmed reliable detection of the green trash can under simulated lighting.
- Validated the interruption logic when the object comes into view.
- Checked for smooth resumption of patrol after investigation.

### Future Improvements
1. Dynamic waypoint generation based on map exploration.
2. Detection of multiple object colors/types.
3. Obstacle avoidance during the "investigation" approach phase.
4. Adaptive HSV thresholding for varying lighting conditions.

### References
- ROS2 Navigation2 Documentation
- OpenCV Python Tutorials
- Intel RealSense SDK Documentation
- TF2 Transformation Library
