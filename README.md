# Autonomous Waypoint Mission with MAVSDK

A comprehensive autonomous drone flight control system using MAVSDK-Python and PX4 SITL. Features waypoint navigation, real-time safety monitoring, geofencing, and RViz visualization.

##  Features

### Core Functionality
- **Autonomous Takeoff & Landing** - Precise altitude control
- **GPS Waypoint Navigation** - Fly through predefined waypoints
- **Dynamic Mission Upload** - Modify missions on-the-fly
- **Mission Pause/Resume** - Control mission execution
- **Return-to-Launch (RTL)** - Safe emergency recovery
- **JSON Mission Format** - Easy mission definition

### Safety Features
- **Battery Monitoring** - Auto-RTL on low battery (tiered thresholds)
- **Geofence Implementation** - Stay within designated boundaries
- **No-Fly Zone Avoidance** - Restricted area detection
- **Tiered Error Handling** - Smart recovery strategies
- **Real-time Safety Monitoring** - Continuous telemetry analysis

### Advanced Features
- **Performance Logging** - Track battery, speed, accuracy metrics with Haversine distance
- **Real-time RViz Visualization** - Live 3D path display with GPS to local ENU conversion
- **Automated Performance Plots** - 2D/3D flight paths, telemetry dashboards, efficiency graphs
- **5Hz Telemetry Updates** - Smooth real-time visualization and monitoring
- **Hardware Abstraction** - Support for SITL and physical drones
- **Configurable Parameters** - JSON-based configuration

## Architecture

```
autonomous_waypoint_mission/
├── src/
│   ├── core/               # Drone control and hardware abstraction
│   │   ├── drone_interface.py      # Abstract base class
│   │   └── drone_controller.py     # MAVSDK implementation
│   ├── missions/           # Mission planning and execution
│   │   └── mission_planner.py      # JSON mission loader
│   ├── safety/             # Safety monitoring systems
│   │   ├── safety_monitor.py       # Main safety controller
│   │   ├── geofence.py             # Boundary checking
│   │   └── no_fly_zones.py         # Restricted areas
│   ├── visualization/      # RViz integration
│   │   └── rviz_publisher.py       # ROS 2 visualization
│   └── utils/              # Utilities and logging
│       └── performance_logger.py   # Metrics tracking
├── config/                 # Configuration files
│   ├── drone_config.json           # Connection & flight params
│   ├── safety_params.json          # Safety thresholds
│   └── drone_mission.rviz          # RViz visualization config
├── missions/               # Mission definitions
│   ├── simple_square.json          # Basic square pattern
│   └── complex_navigation.json     # Multi-altitude mission
├── logs/                   # Mission logs and plots
│   └── plots/                      # Auto-generated visualizations
├── main.py                 # Main application entry point
└── demo_*.py               # Demo scripts

```

## Requirements

### System Requirements
- Ubuntu 20.04+ (or compatible Linux)
- Python 3.8+
- PX4 SITL (Software-In-The-Loop simulator)
- QGroundControl (optional, for mission verification)
- ROS 2 Humble+ (optional, for RViz visualization)

### Python Dependencies
```bash
mavsdk==2.11.2
aioconsole==0.7.0
aiofiles==23.2.1
numpy>=1.24.0
matplotlib>=3.7.0
pyyaml>=6.0
colorama>=0.4.6
loguru>=0.7.0
pytest>=7.4.0
pytest-asyncio>=0.21.0

# ROS 2 Python bindings (optional, for RViz)
rclpy>=3.3.0
geometry-msgs>=4.2.0
nav-msgs>=4.2.0
visualization-msgs>=4.2.0
std-msgs>=4.2.0
```

## Installation

### 1. Clone Repository
```bash
cd ~/autonomous_waypoint_mission
```

### 2. Create Virtual Environment
```bash
python3 -m venv venv
source venv/bin/activate
```

### 3. Install Dependencies
```bash
pip install -r requirements.txt
```

### 4. Install PX4 SITL
```bash
# Clone PX4-Autopilot
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot

# Build for SITL
make px4_sitl_default

# Test SITL (should start Gazebo simulator)
make px4_sitl gazebo

# For headless mode (no GUI):
HEADLESS=1 make px4_sitl gazebo
```

### 5. Install QGroundControl (Optional)
```bash
# Download from: https://docs.qgroundcontrol.com/master/en/getting_started/download_and_install.html
wget https://d176tv9ibo4jno.cloudfront.net/latest/QGroundControl.AppImage
chmod +x QGroundControl.AppImage
./QGroundControl.AppImage
```

## Usage

### Start PX4 SITL

In a separate terminal:
```bash
cd ~/PX4-Autopilot
HEADLESS=1 make px4_sitl gazebo
```

Wait for SITL to start (you'll see "Commander: Ready for takeoff!")

### Run Simple Flight Demo

```bash
python demo_simple_flight.py
```

This demonstrates basic takeoff, hold, and landing.

### Run Mission Test

```bash
python demo_mission_test.py
```

Tests mission loading and planning without execution.

### Run Safety Monitoring Demo

```bash
python demo_safety.py
```

Demonstrates geofence and battery monitoring features.

### Run Full Mission

```bash
python main.py missions/simple_square.json
```

Or with custom configs:
```bash
python main.py missions/complex_navigation.json \
    --drone-config config/drone_config.json \
    --safety-config config/safety_params.json
```

## Creating Missions

Missions are defined in JSON format. Example:

```json
{
  "mission_name": "My Mission",
  "description": "Custom waypoint mission",
  "home_position": {
    "latitude": 47.397742,
    "longitude": 8.545594,
    "altitude": 488.0
  },
  "takeoff_altitude": 15.0,
  "waypoints": [
    {
      "latitude": 47.398742,
      "longitude": 8.545594,
      "altitude": 15.0,
      "speed": 5.0,
      "hold_time": 2.0,
      "acceptance_radius": 1.0,
      "comment": "First waypoint"
    }
  ],
  "auto_land": true
}
```

Place mission files in `missions/` directory.

## Configuration

### Drone Configuration ([config/drone_config.json](config/drone_config.json))

```json
{
  "connection": {
    "connection_string": "udp://:14540",
    "system_address": 1,
    "timeout": 30.0
  },
  "flight_parameters": {
    "default_takeoff_altitude": 10.0,
    "max_speed": 15.0,
    "default_waypoint_speed": 5.0
  }
}
```

### Safety Configuration ([config/safety_params.json](config/safety_params.json))

```json
{
  "battery_thresholds": {
    "warning_percent": 30.0,
    "critical_percent": 15.0
  },
  "geofence": {
    "enabled": true,
    "type": "circular",
    "radius": 500.0,
    "max_altitude": 120.0,
    "warning_buffer": 50.0
  },
  "auto_actions": {
    "enable_auto_rtl": true,
    "rtl_on_low_battery": true,
    "rtl_on_geofence_breach": true
  }
}
```

## Safety Features

### Tiered Error Handling

The system implements a three-tier safety approach:

1. **WARNING Level** (30% battery)
   - Log and alert
   - Continue operation
   - Monitor closely

2. **CRITICAL Level** (15% battery, geofence breach)
   - Attempt recovery
   - Initiate Return-to-Launch
   - Continue monitoring

3. **EMERGENCY Level** (GPS loss, critical failure)
   - Immediate action
   - Land immediately
   - Safety first

### Geofence

- Circular or polygonal boundaries
- Warning buffer zone (50m default)
- Auto-RTL on breach
- Real-time distance calculation

### No-Fly Zones

- Multiple restricted areas
- Severity levels (low/medium/high)
- Path intersection checking
- Collision avoidance

## Performance Analysis

After each mission, the system generates a detailed performance report:

```
MISSION PERFORMANCE REPORT
==============================================================
Mission: Simple Square Pattern
Status: ✓ COMPLETED

TIME METRICS:
  Duration: 125.3s (2.1 minutes)

NAVIGATION METRICS:
  Total Distance: 400.5m
  Waypoints: 4/4
  Average Speed: 4.8 m/s
  Max Altitude: 15.2m

BATTERY METRICS:
  Start Level: 100.0%
  End Level: 78.5%
  Battery Used: 21.5%
  Efficiency: 18.6 m/%

ACCURACY METRICS:
  Average Waypoint Error: 0.85m
  Max Waypoint Error: 1.42m

SAFETY EVENTS:
  Violations: 0
  RTL Triggered: No
==============================================================
```

Reports are saved in `logs/` directory.

### Automated Performance Plots

The system automatically generates 4 types of visualizations after each mission:

1. **2D Flight Path** (`*_path2d.png`)
   - Top-down view of the mission
   - Waypoints marked with green circles
   - Path colored by altitude
   - Start (green) and end (red) markers

2. **3D Flight Path** (`*_path3d.png`)
   - Three-dimensional trajectory
   - Interactive rotation view
   - Altitude visualization
   - Waypoint markers

3. **Telemetry Overview** (`*_telemetry.png`)
   - 4-panel dashboard:
     - Altitude vs Time
     - Ground Speed vs Time
     - Battery Level vs Time
     - Heading vs Time

4. **Performance Dashboard** (`*_dashboard.png`)
   - Comprehensive mission summary
   - Key metrics and statistics
   - Efficiency analysis
   - Safety events log

All plots are saved in `logs/plots/` directory with timestamps.

## RViz Visualization

Real-time 3D visualization with GPS to local ENU coordinate conversion.

### Starting RViz Visualization

**Terminal 1** - Start PX4 SITL:
```bash
cd ~/PX4-Autopilot
HEADLESS=1 make px4_sitl gazebo
```

**Terminal 2** - Start RViz:
```bash
cd ~/autonomous_waypoint_mission
source /opt/ros/humble/setup.bash
rviz2 -d config/drone_mission.rviz
```

**Terminal 3** - Run mission:
```bash
cd ~/autonomous_waypoint_mission
source venv/bin/activate
python main.py missions/simple_square.json
```

### Features
- **Real-time path tracking** at 5Hz update rate
- **GPS to local ENU conversion** - Converts GPS coordinates to local East-North-Up frame
- **7 visualization topics:**
  - `/drone/position` - Current drone position (PoseStamped)
  - `/drone/path` - Complete flight path (Path)
  - `/drone/path_marker` - Continuous line visualization (Marker LINE_STRIP)
  - `/drone/marker` - Current drone position sphere
  - `/drone/waypoints` - Mission waypoints (MarkerArray)
  - `/drone/geofence` - Boundary visualization (Marker)
  - `/drone/no_fly_zones` - Restricted areas (MarkerArray)

### Coordinate System
- **Origin**: Home position (takeoff location)
- **Frame**: Local ENU (East-North-Up)
- **Conversion**: Uses Haversine formula with Earth radius 6371000m
- **Units**: Meters for X, Y, Z

3. Run mission with RViz publisher enabled (automatic)

## Testing

Run unit tests:
```bash
pytest tests/
```

Run with coverage:
```bash
pytest --cov=src tests/
```

## Troubleshooting

### SITL won't start
```bash
# Clean build
cd ~/PX4-Autopilot
make clean
make distclean
make px4_sitl_default
```

### Connection timeout
- Check SITL is running
- Verify UDP port 14540 is not blocked
- Check connection string in config

### MAVSDK import error
```bash
pip install --upgrade mavsdk
```

### ROS 2 not found
RViz visualization is optional. System works without ROS 2.

## API Documentation

### DroneInterface

Abstract base class providing hardware abstraction:

```python
from src.core.drone_interface import DroneInterface, ConnectionConfig

config = ConnectionConfig(connection_string="udp://:14540")
drone = MAVSDKDroneController(config)

await drone.connect()
await drone.arm()
await drone.takeoff(10.0)
await drone.goto_location(waypoint)
await drone.land()
```

### MissionPlanner

Load and execute missions:

```python
from src.missions.mission_planner import MissionPlanner

planner = MissionPlanner(drone)
planner.load_mission_from_file("missions/my_mission.json")
await planner.execute_mission(auto_land=True)
```

### SafetyMonitor

Monitor safety parameters:

```python
from src.safety.safety_monitor import SafetyMonitor

monitor = SafetyMonitor(
    drone=drone,
    battery_warning_threshold=30.0,
    enable_auto_rtl=True
)
await monitor.start_monitoring()
```

## Future Enhancements

- [ ] Wind simulation and compensation
- [ ] Dynamic mission replanning
- [ ] Obstacle detection and avoidance
- [ ] Multi-drone coordination
- [ ] Computer vision integration
- [ ] Advanced path optimization
- [ ] Swarm behavior support

## License

MIT License - See LICENSE file for details

## Contributing

Contributions welcome! Please:
1. Fork the repository
2. Create a feature branch
3. Make your changes
4. Submit a pull request

## Support

For issues and questions:
- Create an issue on GitHub
- Check existing documentation
- Review demo scripts for examples

## Acknowledgments

- PX4 Development Team
- MAVSDK Contributors
- ROS 2 Community
- QGroundControl Team

---

**Note**: This project is designed for simulation and educational purposes. Always follow local regulations and safety guidelines when operating real drones.
