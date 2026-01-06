Quick Start Guide

Get Up and Running in 5 Minutes

### Prerequisites Check
```bash
# Check Python version (need 3.8+)
python3 --version

# Check if git is installed
git --version
```

### Step 1: Install Dependencies (2 min)

```bash
cd ~/autonomous_waypoint_mission

# Activate virtual environment
source venv/bin/activate

# Install Python packages
pip install -r requirements.txt
```

### Step 2: Install PX4 SITL (3 min - if not already installed)

```bash
# Clone PX4 (only needed once)
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive

# Build SITL
cd PX4-Autopilot
make px4_sitl_default

# This will take a few minutes on first build
```

### Step 3: Start PX4 Simulator

**Terminal 1** - Start SITL:
```bash
cd ~/PX4-Autopilot
HEADLESS=1 make px4_sitl gazebo
```

Wait for the message: `INFO [commander] Ready for takeoff!`

### Step 4: Run Your First Mission

**Terminal 2** - Run demo:
```bash
cd ~/autonomous_waypoint_mission
source venv/bin/activate

# Simple flight test (takeoff, hover, land)
python demo_simple_flight.py
```

Expected output:
```
12:34:56 | INFO     | Connecting to drone...
12:34:58 | INFO     | ✓ Drone connected!
12:35:00 | INFO     | Arming...
12:35:01 | INFO     | ✓ Drone armed
12:35:02 | INFO     | Taking off to 10m...
12:35:15 | INFO     | ✓ Takeoff complete at 10.0m
12:35:25 | INFO     | Landing...
12:35:35 | INFO     | ✓ Landing complete
12:35:36 | INFO     | ✓ Demo complete!
```

### Step 5: Run a Full Waypoint Mission

```bash
python main.py missions/simple_square.json
```

This will:
1. Connect to drone
2. Load mission waypoints
3. Arm and takeoff
4. Fly through 4 waypoints in a square pattern
5. Land automatically
6. Generate performance report
7. Create 4 automated plots (2D/3D paths, telemetry, dashboard)

### Step 6: Enable RViz Visualization (Optional)

For real-time 3D visualization:

**Terminal 3** - Start RViz:
```bash
cd ~/autonomous_waypoint_mission
source /opt/ros/humble/setup.bash
rviz2 -d config/drone_mission.rviz
```

You'll see:
- Real-time drone path at 5Hz
- Waypoint markers
- Geofence boundaries
- Live position updates

**Note**: Requires ROS 2 Humble or later installed.

## What to Try Next

### View Performance Plots
After running a mission, check the generated visualizations:
```bash
ls -lh logs/plots/
```

You'll find:
- 2D flight path (top-down view)
- 3D trajectory visualization
- Telemetry dashboard (altitude, speed, battery, heading)
- Performance summary dashboard

### Test Mission Planning
```bash
python demo_mission_test.py
```

### Test Safety Features
```bash
python demo_safety.py
```

### Run Complex Mission
```bash
python main.py missions/complex_navigation.json
```

### Create Your Own Mission

1. Copy an example mission:
```bash
cp missions/simple_square.json missions/my_mission.json
```

2. Edit waypoints in `missions/my_mission.json`

3. Run your mission:
```bash
python main.py missions/my_mission.json
```

## Troubleshooting

### "Connection timeout"
- Make sure PX4 SITL is running in another terminal
- Check that you see "Ready for takeoff!" in SITL output

### "Module not found"
```bash
source venv/bin/activate
pip install -r requirements.txt
```

### SITL won't start
```bash
cd ~/PX4-Autopilot
make clean
make px4_sitl_default
```

### Port already in use
```bash
# Kill existing PX4 processes
pkill px4
pkill gazebo
```

## Next Steps

- Read the full [README.md](README.md)
- Explore [configuration files](config/)
- Check [example missions](missions/)
- Review the [architecture](README.md#architecture)

## Learning Path

1. Run simple flight demo
2. Run waypoint mission  
3. View performance plots in `logs/plots/`
4. Enable RViz visualization
5. Understand JSON mission format
6. Modify safety parameters
7. Create custom missions
8. Test geofencing
9. Analyze performance reports
10. Deploy to physical drone (advanced)

## Tips

- Always start SITL before running Python scripts
- Check logs in `logs/` directory for detailed information
- View auto-generated plots in `logs/plots/` after each mission
- Start RViz for real-time 3D visualization
- Use `--help` flag for command options: `python main.py --help`
- Monitor battery and position in real-time
- Test in SITL before real hardware

## Need Help?

- Check the [README.md](README.md) for detailed documentation
- Review demo scripts for code examples
- Check logs for error messages
- Ensure all prerequisites are installed

---

Happy Flying! 
