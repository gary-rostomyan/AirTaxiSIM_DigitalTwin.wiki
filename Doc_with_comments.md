# AirTaxiSIM_DigitalTwin





This README is the documentation for the new version of AirTaxiSIM (based on ROS 2). It not only summarizes the functionalities of AirTaxiSIM, but also introduces the new version that uses ROS 2.








## AirTaxiSIM Overview





AirTaxiSIM is a simulation project designed to **test autonomous flying taxis** (also known as **eVTOL** - electric Vertical Take-Off and Landing aircraft) in realistic urban environments before they fly in the real world.





Imagine trying to build a self-driving car, but for aircraft that can take off like a helicopter and fly through city skyscrapers — you can't just test it in the real world because crashes would be catastrophic. **This simulator solves that problem by creating a virtual city where researchers can safely test how these air taxis perceive obstacles, plan safe flight paths, and land on helipads.**





The project combines several technologies: 


- **CARLA (an open-source driving simulator built on Unreal Engine)** provides the photorealistic 3D urban environment with buildings, roads, and pedestrians.


- **ROS2 (Robot Operating System 2)** acts as the communication bridge, allowing different software modules to talk to each other through a publish-subscribe messaging system.


- **JAX** powers the high-fidelity aircraft physics simulation (JaxGUAM), calculating how the aircraft moves based on aerodynamics and control inputs.


- **YOLOv5/v8** neural networks handle computer vision to detect helipads and obstacles from camera feeds.


- **LiDAR sensors (simulated)** provide 3D point cloud data for obstacle detection.


- **$A*$ pathfinding algorithms** compute collision-free routes through the city.


- Everything runs in **Docker containers** for easy deployment.


- The system can simulate multiple sensors (6 cameras, 6 LiDARs), dynamic traffic, pedestrians, and even adversarial objects to stress-test the autonomous systems.








## ROS 2 Update





ROS 1 was designed in 2007 primarily for academic robotics research, running on a single robot in a controlled lab environment, whereas ROS 2 (released 2017) was rebuilt from the ground up for industrial, real-time, and safety-critical applications.





The most fundamental architectural change is the communication layer.


- ROS 1 relies on a centralized `roscore` master node. If it crashes, the entire system goes down


- ROS 2 uses **DDS (Data Distribution Service)**, a decentralized peer-to-peer middleware that eliminates this single point of failure and enables true distributed systems.





ROS 2 also introduces **Quality of Service (QoS)** policies allowing fine-grained control over message reliability, latency, and persistence (e.g., **"best effort"** for sensor streams vs. **"reliable"** for commands), which ROS 1 completely lacked.





Other key improvements include: native real-time support for deterministic execution, multi-platform compatibility (Windows, macOS, embedded Linux, not just Ubuntu), lifecycle-managed nodes for cleaner startup/shutdown sequences, better security with DDS-Security for encrypted communications, and a modernized Python 3 / C++14+ codebase.





To upgrade to ROS 2, key code changes include:


- Replacing `rospy`/`roscpp` with `rclpy`/`rclcpp`.


- Converting `rospy.init_node()` to `rclpy.init()` + `Node` class inheritance.


- Updating `rospy.Subscriber`/`Publisher` to `node.create_subscription`/`create_publisher`.


- Replacing `rospy.spin()` with `rclpy.spin()` or `spin_once()`.


- Migrating launch files from XML to Python-based launch scripts. **[currently undone]**





Note:


- Message definitions (`.msg`, `.srv`) remain largely compatible across ROS 1 and ROS 2.


- Package manifests change from package.xml format 2 to format 3.


- Build systems shift from `catkin` to `ament_cmake`/`ament_python`.





### What is ROS 2's `Node`?





In ROS 2, a **node** is the basic building block of any robotic system. Please think of it as an independent **"worker"** or **"agent"** that does one specific job and can talk to other workers through **messages**.





Just like how a company has different departments (accounting, shipping, customer service) that communicate via email or phone, a robot system has different nodes (camera processing, motor control, path planning) that communicate via **topics** (broadcast messages), **services** (request-response calls), or **actions** (long-running tasks with feedback).





Each Node has a unique **name**, can publish data to topics, subscribe to receive data from topics, and runs its own logic loop. 





**Nodes are decoupled**. The camera node doesn't need to know who's listening to its images, and the path planner doesn't care where the position data comes from. They just publish and subscribe to agreed-upon topic names.





### What classes should inherit from or hold a `Node`?





Any class that needs to communicate with other parts of the system via ROS 2 messaging should either inherit from `rclpy.node.Node` (Python) or `rclcpp::Node` (C++), or hold a reference to a `Node` object.





Looking at this project's codebase:


- `Vehicle_Node` in `utils/vehicle.py` inherits from `Node` because it needs to publish vehicle pose (`/{vehicle}/pose`) and velocity.


- `GUAM_Node` and `MiniHawk_Node` inherit from `Vehicle_Node` because they're specialized vehicles that also subscribe to waypoint commands.


- `PathPlanner` inherits from both `BasePathPlanner` and `Node` because it needs to publish waypoints and subscribe to pose updates.


- However, pure computational classes like the A* algorithm helper functions or data structures (e.g., `ROSMsgMatrix`, `FPSTimer`) don't inherit from `Node` — they're just regular Python classes that get used by nodes.





Generally, if your class needs `create_publisher()`, `create_subscription()`, `create_service()`, timers, or access to `get_clock()`/`get_logger()`, it needs `Node`; if it's just math, data processing, or utilities, it doesn't.





## Modules with Detailed Explanation





### **CARLA Simulation Environment** (`env_sim/rraaa`)


- **CARLA (Car Learning to Act)** is an open-source simulator built on Unreal Engine 4 that provides photorealistic 3D urban environments for testing autonomous vehicles. Originally developed for self-driving car research, **it offers detailed city maps with roads, buildings, traffic lights, pedestrians, and dynamic weather/lighting conditions.** 


  - In this project, CARLA has been extended with custom aerial vehicle models (eVTOLs) and serves as the "world" where the simulated flying taxi perceives its surroundings through virtual sensors while navigating through a realistic cityscape.


- Purpose: Provides the 3D simulation environment using the CARLA simulator (Unreal Engine-based)


- Key Components:


  - `node_carla.py` - Main CARLA ROS2 node


  - `environment.py` - Environment management (vehicle spawning, sensors, traffic)


  - Manages ego vehicle, adversarial objects, sensors (cameras, LiDARs), and traffic

  - **Timing**: CARLA runs in sync mode with a 0.1 s step and publishes sim time on `/clock`.
    The loop now keeps a steady 10 Hz on the wall clock (1.0x real time, was ~0.78x).
    It prints a `[carla pacing]` log every 50 ticks.



### **Vehicle Models** (`vehicles`)


- **JaxGUAM** (`vehicles/jaxguam/`)


  - High-fidelity _vertical take off and landing_ (VTOL) aircraft dynamics model using JAX.


    - We're simulating a vertical take-off and landing aircraft with realistic physics, not just "move forward when you push the joystick," but accounting for aerodynamic lift and drag, rotor thrust curves, motor response delays, weight distribution, air density changes with altitude, and how tilting one direction affects all the other axes simultaneously - the same math that aerospace engineers use to design real aircraft.


    - **JAX** is Google's high-performance numerical computing library (similar to `numpy` but with automatic differentiation and GPU acceleration), which allows these complex physics equations involving matrices and differential equations to run fast.


    - **GUAM (Generic Urban Air Mobility)** is a high-fidelity aircraft simulation model originally developed by NASA for researching urban air mobility. The GUAM model captures the full complexity of such a vehicle: **aerodynamics** (how air flows over wings, tails, and propellers at different speeds and angles), **propulsion** (rotor thrust, torque, motor dynamics), **control surfaces** (flaps, ailerons, elevators, rudder), **equations of motion** (6-DOF rigid body dynamics — how forces and moments translate to acceleration and rotation), **flight controllers** (the autopilot logic that converts pilot commands into actuator signals), and **environmental effects** (wind, turbulence, air density changes with altitude).


  - `node_vehicle.py` - JAX-based flight dynamics simulation


  - Implements lift+cruise vehicle controller

  - **Timing**: steps once per `guam.dt` on the wall clock. Prints `guam.dt` at startup and the rate every 1000 steps.

  - **GPU (optional)**: remove `backend='cpu'` and set `XLA_PYTHON_CLIENT_PREALLOCATE=false` in compose. We will test whether GPU is faster.


- **MiniHawk** (`vehicles/minihawk/`)


  - _Alternative_ vehicle model interfacing with Gazebo/PX4


  - `node_vehicle.py` - MiniHawk controller bridge





### **Ground Station** (`ground_station/`)


- This module acts as the "mission command center" that tells the aircraft where it needs to go. In a real-world urban air mobility scenario, this would be the equivalent of a dispatcher or air traffic controller assigning a destination, something like "_pick up passenger at Helipad A, fly them to Helipad B._" 


- In this project, the `node_target.py` script reads the target coordinates $(x, y, z)$ from the YAML configuration file and continuously publishes them to the `/target/pose` ROS topic as a `Twist` message.


- The module supports two modes: **absolute positioning** (the target is at fixed world coordinates like "fly to position $(-80, 75, 30)$ in CARLA's global frame") or **relative positioning** (the target is defined relative to where the aircraft started, like "fly 50 meters north and 20 meters down from your starting point"). For relative mode, the Ground Station first subscribes to the vehicle's pose topic to capture the initial position, then adds the configured offset to compute the actual world coordinates before publishing.


- **Other modules depend on this published target.** the Path Planner subscribes to `/target/pose` to know the final destination and compute waypoints; the `sim_control` module subscribes to it to determine when the aircraft has reached within the landing threshold distance and the mission is complete. Without the Ground Station publishing the target, the aircraft would have nowhere to go. **In conclusion, the Ground Station is the starting point of the entire navigation chain.**


- `node_target.py` - Target pose publisher (absolute/relative)





### **Perception System** (`perception/`)


**What is Perception?** Perception is the aircraft's ability to "see" and "understand" its surroundings — **transforming raw sensor data (pixels from cameras, laser points from LiDAR) into actionable information like "there's a helipad 50 meters below" or "obstacle detected 20 meters ahead, avoid it."** Just like human pilots use their eyes and spatial awareness to navigate, the autonomous air taxi uses perception algorithms to build a mental model of the world. Without perception, the aircraft would be flying blind — it might have a perfect flight controller and path planner, but it wouldn't know where obstacles are or where to land.





In this project, we have three perception modules, they are:


- **YOLOv5** (`perception/yolov5/`)


  - **YOLOv5 (You Only Look Once, version 5)** is a deep learning-based object detection system that processes camera images and identifies what objects are in the scene and where they are located in the image frame. The neural network takes a camera frame (e.g., $448 \times 448$ pixels from the downward-facing camera) and outputs a list of bounding boxes (rectangles around detected objects) along with class labels (e.g., "helipad," "vehicle," "person") and confidence scores (e.g., "92% sure this is a helipad"). 


    - For example, during landing, the downward camera captures an image of a rooftop. YOLOv5 processes this image and outputs: `[helipad, bounding_box=(x1=120, y1=80, x2=320, y2=280), confidence=0.94]`. This tells the system "there's a helipad in the center-ish part of the image, and we're 94% confident." The controller can then use this bounding box to guide the aircraft toward the helipad center.


  - Because the aircraft is moving and the helipad appears in slightly different positions each frame, the system uses **SORT (Simple Online and Realtime Tracking)** to **track objects across frames**. SORT assigns a persistent ID to each detected helipad, so even if detection briefly fails for one frame, the system knows "this is still the same helipad I was tracking before" rather than treating it as a brand new object.


- **Verifiable Object Detection** (`perception/verifiable_od/`)


  - While YOLOv5 uses neural networks (which can make mistakes and are hard to formally verify), V**erifiable OD uses geometry-based LiDAR clustering to detect obstacles in a way that provides mathematical safety guarantees**.


  - The system takes 3D LiDAR point clouds and applies depth clustering (grouping nearby points that likely belong to the same object). **If a cluster of points suddenly appears at 15 meters away and is large enough, it's flagged as an obstacle.** Unlike neural networks that might hallucinate objects or miss unusual ones, geometric clustering is deterministic: if enough laser beams hit something, it will be detected.


    - For example, the aircraft is cruising at 50 meters altitude when another drone enters its path. The LiDAR returns points at coordinates `[(12.3, 0.5, 48.2), (12.4, 0.6, 48.1), (12.2, 0.4, 48.3), ...]` — a cluster of ~50 points roughly 12 meters ahead. The depth clustering algorithm groups these points together and reports: "obstacle detected, `center=(12.3, 0.5, 48.2)`, `size≈1.5m`, `distance=12.3m`." The path planner receives this and immediately triggers avoidance maneuvers. This detection is geometry-based, safety engineers can certify: "any object larger than 0.5m within 100m range will be detected with 99.9% probability", so this is a guarantee you cannot get from neural networks alone.


- **Mapper** (`perception/mapper/`)


  - **The Mapper fuses LiDAR data from multiple sensors into a single, unified point cloud and publishes it for downstream consumers (like OctoMap).** Since this aircraft has 6 LiDAR sensors pointing in different directions (up, down, left, right, front, back), each produces its own partial view of the world, **and the Mapper stitches them together**.


  - Each LiDAR sensor publishes points in its own local coordinate frame (e.g., "down-LiDAR" thinks straight down is $Z=0$). The Mapper transforms all these points into a common vehicle body frame or world frame using known sensor mounting positions and the aircraft's current pose. **The result is one combined point cloud representing everything the aircraft can see in all directions.**


  - For example, at a given moment:


    - Down-LiDAR sees 5,000 points (ground, rooftops below)


    - Front-LiDAR sees 3,000 points (building ahead)


    - Left-LiDAR sees 2,000 points (another building to the side)


    - Up/Right/Back LiDARs see mostly empty sky (few points)


    - The Mapper transforms all ~10,000+ points into world coordinates and publishes a single `/merged_point_cloud` topic. **OctoMap subscribes to this merged cloud and builds the 3D occupancy grid — it doesn't need to know there are 6 separate sensors; it just sees one coherent point cloud representing the aircraft's complete $360^\circ$ perception of the environment.**





| Module        | Input                   | Output                        | Purpose                                               |


|---------------|-------------------------|-------------------------------|-------------------------------------------------------|


| YOLOv5        | Camera images           | Bounding boxes + class labels | What objects are in the image and where?              |


| Verifiable OD | LiDAR point cloud       | Obstacle positions + sizes    | Where are obstacles with safety guarantees?           |


| Mapper        | $6\times$ LiDAR streams | $1\times$ merged point cloud  | Combine all sensor views into one unified 3D scan     |





### **Octomap Server** (`env_sim/octomap_server/`)


- **The Octomap Server can convert raw LiDAR sensor data into a structured "3D grid map" that tells the aircraft where obstacles are.** 


  - **Here's how it works:** a LiDAR sensor shoots out thousands of laser beams per second and measures how far each beam travels before hitting something — the result is a "point cloud," essentially a scattered collection of millions of $(x, y, z)$ coordinates representing surfaces the laser touched (buildings, trees, ground, other aircraft). However, raw point clouds are messy and expensive to process directly. They're just dots with no notion of "occupied space" vs "free space" vs "unknown."


  - In this project, the Octomap server divides the 3D world into tiny cubes called "voxels" (like 3D pixels), and for each voxel, it tracks a probability: **"how confident are we that this cube contains an obstacle?"** When LiDAR points fall inside a voxel, its occupancy probability increases; when a laser beam passes through a voxel without hitting anything, the probability decreases (meaning it's likely free space). Over time, you get a complete 3D model where each voxel is colored as "occupied" (obstacle), "free" (safe to fly through), or "unknown" (never observed). **The path planner then uses this map to find collision-free routes** — it knows exactly which 1-meter cubes in the sky are blocked by buildings and which are clear air.


- **The Octomap system maintains multiple separate 3D maps simultaneously**, each representing a different type of information about the environment, rather than cramming everything into one single map. 


  - For example, in this air taxi simulation, you might have: 


    - **Layer 1** (Static obstacles) — permanent structures like buildings, bridges, and terrain that never move.


    - **Layer 2** (Dynamic obstacles) — moving objects like other aircraft, birds, or cranes that change position over time.


    - **Layer 3** (Ground plane) — specifically tracking where the ground/rooftops are for safe landing zone detection.


    - **Layer 4** (No-fly zones) — regulatory restrictions or dangerous areas that aren't physical obstacles but still can't be traversed.


  - The benefit is that **each layer can be updated at different rates and handled differently by the planner**: 


    - Static obstacles only need to be mapped once and rarely change.


    - Dynamic obstacles require constant updates. 


  - When planning a path, the system can **query all layers together** ("is this voxel blocked by anything?") or **selectively** ("show me only moving obstacles within 50 meters"). 


  - It also allows the system to reason about why something is blocked. For example, hitting a building is very different from violating a temporary flight restriction. Without multi-layer separation, you'd have one giant map where a permanent skyscraper and a passing helicopter look identical, making intelligent decision-making much harder.


- **Note: In this project, Octomap is indeed part of the perception pipeline, but it's not the whole perception system.** 


  - The term "_perception_" is the broad category of "understanding the world from sensors," which includes multiple stages: 


    - **(1) raw sensor processing** — filtering noise from LiDAR points, undistorting camera images.


    - **(2) object detection/recognition** — identifying what things are (that's a helipad, that's another aircraft, that's a building) using neural networks like YOLOv5.


    - **(3) spatial mapping** — building a geometric representation of where things are in 3D space.


  - OctoMap server specifically handles stage (3). It's a geometric mapping tool that takes point clouds and builds a voxel grid showing occupied vs. free space. But it doesn't know what anything is; **it just knows "something solid is here." It's blind to semantics.**


  - In this project's architecture: 


    - **perception/YOLOv5** looks at camera images and says "there's a helipad at pixel coordinates $(x, y)$".


    - **perception/Verifiable OD** clusters LiDAR points and says "there's an obstacle 20 meters ahead".


    - **perception/Mapper** fuses multiple LiDAR streams into a unified point cloud.


    - OctoMap server takes that fused point cloud and builds the 3D occupancy grid the path planner uses. 


  - **So OctoMap is the final spatial representation stage of perception. It consumes the output of other perception modules and produces the map. It is downstream from the detection/recognition modules that extract semantic meaning from raw sensors.**





### **Path Planning** (`path_planner/`)





The Path Planner is the aircraft's "GPS navigation system". It figures out how to get from point A to point B without crashing into buildings. Given **the current position** (where am I?), **the target destination** (where do I need to go?), and **a map of obstacles** (what's in the way?), it computes **a sequence of intermediate waypoints** that form a safe, collision-free route through the city.





- Inputs


  - Target destination (`/target/pose` from Ground Station) — the final landing coordinates


  - Current vehicle position (`/{vehicle}/pose` from Vehicle Node) — where the aircraft is right now


  - Obstacle map (static obstacles loaded from file, or from OctoMap in advanced setups) — which 3D regions are blocked by buildings





- Processing


  - The planner uses A* algorithm extended to 3D space. It discretizes the world into a grid of 1-meter voxels, marks obstacle voxels as impassable, then searches for the shortest path from start to goal that only passes through free voxels. It also computes appropriate velocities for each segment — slow down near waypoints, speed up on long straight stretches.





- Outputs


  - Current waypoint + velocity (`/target/waypoint` to Vehicle Node) — a `Float32MultiArray` containing `[x, y, z, vx, vy, vz]` telling the aircraft "fly toward this position at this velocity"





In this project, there are two path planners, they are:


- **Planner** (`path_planner/planner/`)


  - A* 3D path planning with obstacle avoidance


  - Waypoint generation and velocity computation


  - `SafePathPlanner` with MLN-based safety verification


- **RRT Planner** (`path_planner/trajectory_planner/`)


  - Rapidly-exploring Random Tree trajectory planning





### **Simulation Control** (`sim_control/`)


- `node_control.py` - Landing Detection


  - This node constantly watches two things: **where the aircraft currently is** (`/{vehicle}/pose`) and **where it's supposed to land** (`/target/pose`). Every update, it calculates the 3D distance between them. When that distance drops below the configured threshold (e.g., 3.5 meters), it declares "_landing target reached!_" and publishes a success signal to `/sim_control/target_reached`. It also writes this status to a shared file so the main Python script (`rraaa.py`) knows when to stop the simulation or start the next iteration. Without this node, the simulation would run forever with no way to know if the mission succeeded.


- `node_recorder.py` - Data Recording


  - This node records all the important ROS topics (vehicle pose, sensor data, planner outputs, etc.) into a `rosbag` file for later analysis. After the simulation ends, researchers can "replay" the bag to debug what went wrong, plot trajectories, or extract training data for machine learning. It's like a flight data recorder (black box) for the virtual aircraft.


- `node_sim_start.py` - Simulation Start Signal


  - This node publishes a `/sim_start/started` flag that other modules can subscribe to. Some components (like adversarial objects that follow pre-recorded trajectories) need to know "okay, everything is initialized, NOW start moving." It synchronizes the simulation so all modules begin their timed behaviors at the same moment, rather than some starting before others are ready.





###**Utilities** (`utils/`)


- `config.py` - YAML configuration management


- `docker.py` - Docker container orchestration


- `vehicle.py` - Base vehicle node class


- `planner.py` - Path planning algorithms


- `mln_safety_verifier.py` - Markov Logic Network safety verification


- `ros.py` - ROS 1 utilities **(deprecated)**


## Deployment and Configuration

Create `docker/.env` on each machine:

```bash
CARLA_RUNTIME_DIR=/path/to/your/CARLA_build
HOST_UID=1000   # id -u
HOST_GID=1000   # id -g
```

- If you get "CARLA_RUNTIME_DIR is missing", run `ln -s docker/.env .env` in the repo root.
- Code changes don't need a rebuild. Rebuild only after changing a Dockerfile or the UID/GID.





## Data and Message Flow





```mermaid


flowchart TB


    subgraph CARLA_SIM["🏙️ CARLA Simulator"]


        CARLA_ENV["Environment<br/>(env_sim/rraaa)"]


    end





    subgraph VEHICLE_DYNAMICS["🚁 Vehicle Dynamics"]


        JAXGUAM["JaxGUAM Node<br/>(vehicles/jaxguam)"]


        MINIHAWK["MiniHawk Node<br/>(vehicles/minihawk)"]


        GAZEBO["Gazebo<br/>(External)"]


    end





    subgraph PERCEPTION["👁️ Perception"]


        MAPPER["Lidar Merger<br/>(perception/mapper)"]


        OCTOMAP["OctoMap Server<br/>(env_sim/octomap_server)"]


        VOD["Verifiable OD<br/>(perception/verifiable_od)"]


        YOLO["YOLOv5 Node<br/>(perception/yolov5)"]


    end





    subgraph PLANNING["🗺️ Planning"]


        PATH_PLANNER["Path Planner<br/>(path_planner/planner)"]


        RRT_PLANNER["RRT Planner<br/>(trajectory_planner)"]


        GROUND_STATION["Ground Station<br/>(ground_station)"]


    end





    subgraph SIM_CONTROL["⚙️ Simulation Control"]


        SIM_START["Sim Start Node<br/>(sim_control)"]


        SIM_CTRL["Sim Control Node<br/>(sim_control)"]


    end





    %% CARLA → Sensors


    CARLA_ENV -->|"📷 /carla_node/cam_*/image_raw<br/>(sensor_msgs/Image)"| YOLO


    CARLA_ENV -->|"📡 /carla_node/lidar_point_cloud_*<br/>(sensor_msgs/PointCloud2)"| MAPPER


    CARLA_ENV -->|"🔄 TF: map→vehicle→sensor<br/>(geometry_msgs/TransformStamped)"| OCTOMAP





    %% Lidar Pipeline


    MAPPER -->|"📡 /carla_node/lidar_point_cloud<br/>(PointCloud2) - merged"| VOD


    MAPPER -->|"📡 /carla_node/lidar_point_cloud<br/>(PointCloud2)"| OCTOMAP


    


    %% OctoMap Output


    OCTOMAP -->|"🗺️ /octomap_point_cloud_centers<br/>(PointCloud2)"| RRT_PLANNER





    %% Perception Output


    VOD -->|"📦 depth_clustering_bounding_box<br/>(vision_msgs/Detection3DArray)"| PATH_PLANNER


    YOLO -->|"🎯 /yolo_node/yolo_predictions<br/>(Float32MultiArray)"| PATH_PLANNER


    YOLO -->|"🎯 /yolo_node/sort_mot_predictions<br/>(Float32MultiArray)"| PATH_PLANNER





    %% Ground Station


    GROUND_STATION -->|"🎯 /target/pose<br/>(geometry_msgs/Twist)"| PATH_PLANNER


    GROUND_STATION -->|"🎯 /target/pose<br/>(geometry_msgs/Twist)"| SIM_CTRL





    %% Planners → Vehicle


    PATH_PLANNER -->|"📍 /target/waypoint<br/>(Float32MultiArray)"| JAXGUAM


    RRT_PLANNER -->|"📍 /target/waypoint<br/>(Float32MultiArray)"| JAXGUAM





    %% Vehicle Pose Feedback


    JAXGUAM -->|"📍 /jaxguam/pose<br/>(geometry_msgs/PoseStamped)"| CARLA_ENV


    JAXGUAM -->|"📍 /jaxguam/pose"| PATH_PLANNER


    JAXGUAM -->|"📍 /jaxguam/pose"| RRT_PLANNER


    JAXGUAM -->|"📍 /jaxguam/pose"| GROUND_STATION


    JAXGUAM -->|"📍 /jaxguam/pose"| SIM_CTRL


    JAXGUAM -->|"📍 /jaxguam/pose"| SIM_START


    JAXGUAM -->|"🚀 /jaxguam/velocity<br/>(geometry_msgs/Twist)"| PATH_PLANNER





    %% MiniHawk Flow


    GAZEBO -->|"📍 /minihawk_SIM/mavros/local_position/pose<br/>(PoseStamped)"| MINIHAWK


    MINIHAWK -->|"📍 /minihawk/pose<br/>(PoseStamped)"| CARLA_ENV





    %% Sim Control Flow


    SIM_START -->|"✅ /sim_start/started<br/>(std_msgs/Bool)"| CARLA_ENV


    SIM_CTRL -->|"🏁 /sim_control/target_reached<br/>(std_msgs/Bool)"| CARLA_ENV





    %% Styling


    classDef simulator fill:#e74c3c,stroke:#c0392b,color:white


    classDef vehicle fill:#3498db,stroke:#2980b9,color:white


    classDef perception fill:#9b59b6,stroke:#8e44ad,color:white


    classDef planning fill:#2ecc71,stroke:#27ae60,color:white


    classDef control fill:#f39c12,stroke:#d68910,color:white





    class CARLA_ENV simulator


    class JAXGUAM,MINIHAWK,GAZEBO vehicle


    class MAPPER,OCTOMAP,VOD,YOLO perception


    class PATH_PLANNER,RRT_PLANNER,GROUND_STATION planning


    class SIM_START,SIM_CTRL control


```
