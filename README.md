# Particle Filter Localization with AR Tags

A ROS-based particle filter implementation for mobile robot localization using AprilTag visual landmarks in a simulated Gazebo environment.

## Features

- **Multi-hypothesis sensor model** handling ambiguous observations (all tags share ID 0)
- **Real-time visualization** in RViz showing particle cloud, trajectories, and tag positions
- **Proper motion model** using standard 3-DOF odometry decomposition with Gaussian noise
- **Robust coordinate frame handling** for camera optical frame to world frame transformations
- **Docker support** for reproducible ROS/Gazebo environment

## Quick Start

### Prerequisites
- Docker installed
- X11 display support (for GUI)

### Build and Run

```bash
# Clone repository
git clone https://github.com/saidama/pf_localization.git
cd pf_localization

# Build Docker image (first time only)
./dev.sh build

# Start development container
./dev.sh start

# Open shell inside container
./dev.sh shell

# Inside the container, launch the system
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
roslaunch pf_localization bringup.launch
```

### Manual Robot Control

In the container, open a second shell:

```bash
./dev.sh shell

# Use teleop to drive the robot
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

## Project Structure

```
.
├── catkin_ws/
│   └── src/pf_localization/
│       ├── scripts/           # Python particle filter implementation
│       ├── launch/            # ROS launch files
│       ├── config/            # RViz, AprilTag, and tag map configs
│       ├── urdf/              # Robot URDF model
│       ├── worlds/            # Gazebo world definition
│       └── models/            # Gazebo AprilTag models
├── report.md                  # Comprehensive project report (PDF requirements)
├── BUGFIX_REPORT.md          # Technical debugging documentation
├── Dockerfile                # ROS Noetic + Gazebo containerization
├── dev.sh                    # Development environment helper script
└── README.md                 # This file
```

## Key Implementation Details

### Motion Model
- Standard 3-DOF odometry (delta_rot1 + delta_trans + delta_rot2)
- Gaussian noise: σ_x=0.05m, σ_y=0.05m, σ_θ=0.1rad
- Room bounds clipping to keep particles in [-3, 3]×[-2, 2] m

### Sensor Model
- Multi-hypothesis likelihood: sums over all 8 possible tag sources
- Bearing + range Gaussian: σ_bearing=0.1rad, σ_range=0.2m
- Handles duplicate-ID detections by not pruning same-ID observations

### Visualization (RViz)
- **Purple dots**: 300 particle poses
- **Green line**: Odometry-only trajectory (reference, no correction)
- **Blue line**: Filter estimate trajectory (corrected)
- **Red cubes**: Known tag positions
- **Gray boxes**: Room walls

## Expected Behavior

1. **Launch**: Gazebo window appears with simulated room and robot
2. **Initial state**: Purple particles uniformly distributed
3. **Drive robot**: Use teleop to move robot around room
4. **Convergence**: As robot observes tags, particles collapse to true location
5. **Trajectory**: Blue line follows green line but with less drift (filter correction)

## ROS Topics

| Topic | Type | Direction | Purpose |
|-------|------|-----------|---------|
| `/odom` | Odometry | In | Robot wheel encoders |
| `/camera/image_raw` | Image | In | Robot camera feed |
| `/tag_detections` | AprilTagDetectionArray | In | Detected tags |
| `/particle_cloud` | PoseArray | Out | Particle poses (visualization) |
| `/estimated_pose` | PoseStamped | Out | Filter best estimate |
| `/odom_path` | Path | Out | Odometry trajectory |
| `/filter_path` | Path | Out | Filter estimate trajectory |
| `/cmd_vel` | Twist | In | Teleop velocity commands |

## Configuration

### Tag Descriptions (`config/tags.yaml`)
```yaml
standalone_tags:
  - {id: 0, size: 0.15, name: tag_0}
```

### Known Tag Positions (`config/tag_map.yaml`)
8 AprilTags on room walls at known world coordinates (used by filter)

### Filter Parameters (`scripts/particle_filter_node.py`)
- `num_particles`: 300
- `update_rate`: 5 Hz
- Tunable noise parameters for motion and sensor models

## Troubleshooting

### "Pruning tag ID 0 because it appears more than once"
This project requires all tags to share ID 0. The detector must be configured with `remove_duplicates=false` in the launch file to allow multiple detections of ID 0 per frame.

### Particles not converging
- Verify tags are visible: check if `/tag_detections` topic has data
- Check AprilTag placement is asymmetric enough
- Verify camera calibration (in Gazebo, should be distortion-free)

### High latency or jitter
- Ensure update_rate in launch is appropriate (default 5 Hz)
- Check system CPU load with `top` inside container
- Reduce RViz marker density if needed

## Theory

The particle filter implements Bayesian recursive estimation:
1. **Prediction**: Propagate particles using odometry motion model
2. **Update**: Score particles against observations using sensor model
3. **Resample**: Concentrate mass at high-probability particles
4. **Publish**: Output weighted mean as best estimate

For multi-hypothesis handling with ambiguous observations, the likelihood sums over all possible tag identities rather than making hard assignment decisions.

## Report and Submission

See `report.md` for the full project report including:
- Simulation environment setup
- Detailed motion and sensor models
- Bayesian filtering framework
- Implementation details and tuning parameters
- Results and visualizations

## References

- Thrun, S., Burgard, W., & Fox, D. (2005). *Probabilistic Robotics*. MIT Press.
- AprilTags: https://github.com/AprilRobotics/apriltag
- ROS Noetic: http://wiki.ros.org/noetic

## Author

Saidama

## License

MIT License (or your preferred license)

---

**Repository**: [https://github.com/saidama/pf_localization](https://github.com/saidama/pf_localization)
