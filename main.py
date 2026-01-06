#!/usr/bin/env python3
"""
Main Application - Autonomous Waypoint Mission with MAVSDK
Entry point for running waypoint missions with full safety monitoring
"""

import asyncio
import json
import sys
import argparse
from pathlib import Path
from loguru import logger

# Configure logger
logger.remove()
logger.add(
    sys.stdout,
    format="<green>{time:HH:mm:ss}</green> | <level>{level: <8}</level> | <level>{message}</level>",
    level="INFO",
)
logger.add("logs/mission_{time}.log", rotation="10 MB")

from src.core.drone_controller import MAVSDKDroneController
from src.core.drone_interface import ConnectionConfig, Position
from src.missions.mission_planner import MissionPlanner
from src.safety.safety_monitor import SafetyMonitor
from src.safety.geofence import Geofence
from src.safety.no_fly_zones import NoFlyZoneManager
from src.visualization.rviz_publisher import RVizPublisher
from src.utils.performance_logger import PerformanceLogger


class AutonomousMissionController:
    """Main controller for autonomous missions"""

    def __init__(
        self,
        drone_config_path: str = "config/drone_config.json",
        safety_config_path: str = "config/safety_params.json",
    ):
        # Load configurations
        self.drone_config = self._load_json(drone_config_path)
        self.safety_config = self._load_json(safety_config_path)

        # Initialize components
        self.drone = None
        self.mission_planner = None
        self.safety_monitor = None
        self.visualizer = None
        self.perf_logger = PerformanceLogger()

    def _load_json(self, filepath: str) -> dict:
        """Load JSON configuration file"""
        try:
            with open(filepath, "r") as f:
                return json.load(f)
        except Exception as e:
            logger.error(f"Failed to load {filepath}: {e}")
            return {}

    async def initialize(self):
        """Initialize all components"""
        logger.info("Initializing Autonomous Mission Controller...")

        # Create connection config
        conn_config = ConnectionConfig(
            connection_string=self.drone_config["connection"]["connection_string"],
            system_address=self.drone_config["connection"]["system_address"],
            timeout=self.drone_config["connection"]["timeout"],
        )

        # Initialize drone controller
        logger.info("Initializing drone controller...")
        self.drone = MAVSDKDroneController(conn_config)

        # Connect to drone
        if not await self.drone.connect():
            logger.error("Failed to connect to drone")
            return False

        # Initialize mission planner
        self.mission_planner = MissionPlanner(self.drone)

        # Initialize geofence if enabled
        geofence = None
        if self.safety_config.get("geofence", {}).get("enabled", False):
            geofence_cfg = self.safety_config["geofence"]
            center = Position(
                geofence_cfg["center"]["latitude"],
                geofence_cfg["center"]["longitude"],
                geofence_cfg["center"]["altitude"],
            )
            geofence = Geofence.create_circular(
                center=center,
                radius=geofence_cfg["radius"],
                max_altitude=geofence_cfg["max_altitude"],
                warning_buffer=geofence_cfg["warning_buffer"],
            )
            logger.info("✓ Geofence configured")

        # Initialize no-fly zones if enabled
        nfz_manager = None
        if self.safety_config.get("no_fly_zones", {}).get("enabled", False):
            nfz_manager = NoFlyZoneManager()

            for zone_cfg in self.safety_config["no_fly_zones"]["zones"]:
                center = Position(
                    zone_cfg["center"]["latitude"],
                    zone_cfg["center"]["longitude"],
                    zone_cfg["center"]["altitude"],
                )
                nfz_manager.add_circular_zone(
                    name=zone_cfg["name"],
                    center=center,
                    radius=zone_cfg["radius"],
                    description=zone_cfg["description"],
                    severity=zone_cfg["severity"],
                )

            logger.info(f"✓ {nfz_manager.get_zone_count()} no-fly zones configured")

        # Initialize safety monitor
        battery_cfg = self.safety_config["battery_thresholds"]
        self.safety_monitor = SafetyMonitor(
            drone=self.drone,
            battery_warning_threshold=battery_cfg["warning_percent"],
            battery_critical_threshold=battery_cfg["critical_percent"],
            geofence=geofence,
            no_fly_zone_manager=nfz_manager,
            enable_auto_rtl=self.safety_config["auto_actions"]["enable_auto_rtl"],
        )

        # Initialize RViz visualization (optional)
        self.visualizer = RVizPublisher()
        self.visualizer.initialize()

        logger.info("✓ All components initialized")
        return True

    async def run_mission(self, mission_file: str):
        """
        Run a mission from JSON file.

        Args:
            mission_file: Path to mission JSON file
        """
        logger.info(f"Loading mission: {mission_file}")

        # Load mission
        if not self.mission_planner.load_mission_from_file(mission_file):
            logger.error("Failed to load mission")
            return False

        mission_info = self.mission_planner.get_mission_info()
        logger.info(f"Mission: {mission_info['name']}")
        logger.info(f"Waypoints: {mission_info['waypoint_count']}")

        # Start performance logging
        self.perf_logger.start_mission(
            mission_info["name"], mission_info["waypoint_count"]
        )

        # Publish waypoints to RViz
        if self.visualizer.enabled:
            # Set home position for local coordinate conversion
            home = await self.drone.get_home_position()
            if home:
                self.visualizer.set_home_position(home)
            self.visualizer.publish_waypoints(self.mission_planner.waypoints)

        # Start safety monitoring
        monitoring_task = asyncio.create_task(
            self.safety_monitor.start_monitoring(interval=1.0)
        )

        # Arm and takeoff
        logger.info("Arming drone...")
        if not await self.drone.arm():
            logger.error("Failed to arm")
            return False

        # Get takeoff altitude from mission or config
        takeoff_alt = self.drone_config["flight_parameters"]["default_takeoff_altitude"]
        if self.mission_planner.current_mission:
            takeoff_alt = self.mission_planner.current_mission.get(
                "takeoff_altitude", takeoff_alt
            )

        logger.info(f"Taking off to {takeoff_alt}m...")
        if not await self.drone.takeoff(takeoff_alt):
            logger.error("Takeoff failed")
            return False

        # Execute mission
        logger.info("Starting mission execution...")

        # Start telemetry monitoring
        telemetry_task = asyncio.create_task(self._monitor_telemetry())

        # Run mission
        success = await self.mission_planner.execute_mission(auto_land=True)

        # Stop monitoring
        self.safety_monitor.stop_monitoring()

        # Wait for tasks to complete
        monitoring_task.cancel()
        telemetry_task.cancel()

        try:
            await monitoring_task
        except asyncio.CancelledError:
            pass

        try:
            await telemetry_task
        except asyncio.CancelledError:
            pass

        # Generate performance report
        metrics = self.perf_logger.end_mission(
            completed=success, failure_reason="" if success else "Mission failed"
        )

        report = self.perf_logger.generate_report(metrics)
        logger.info(f"\n{report}")

        return success

    async def _monitor_telemetry(self):
        """Monitor and log telemetry during mission"""
        last_waypoint = -1
        iteration = 0

        while True:
            try:
                iteration += 1
                telemetry = await self.drone.get_telemetry()

                # Log telemetry
                self.perf_logger.log_telemetry(
                    {
                        "position_lat": telemetry.position.latitude,
                        "position_lon": telemetry.position.longitude,
                        "position_alt": telemetry.position.altitude,
                        "altitude_relative": telemetry.altitude_relative,
                        "battery_percent": telemetry.battery_percent,
                        "ground_speed": telemetry.ground_speed,
                        "heading": telemetry.heading,
                    }
                )

                # Track waypoint progress
                try:
                    current_waypoint = await self.drone.get_mission_progress()
                    # When current_waypoint advances, the previous waypoint was completed
                    # current_waypoint=1 means waypoint 0 was completed and now heading to 1
                    if current_waypoint > last_waypoint:
                        # Log all waypoints that were completed since last check
                        for wp_idx in range(max(0, last_waypoint), current_waypoint):
                            waypoint_error = (
                                0.0  # Simplified - actual error would need calculation
                            )
                            self.perf_logger.log_waypoint_reached(
                                wp_idx, waypoint_error
                            )
                        last_waypoint = current_waypoint
                except Exception:
                    pass  # Mission progress may not be available

                # Publish to RViz
                if self.visualizer.enabled:
                    self.visualizer.publish_position(telemetry)
                    self.visualizer.spin_once()
                elif iteration % 50 == 0:  # Log every 10 seconds if visualizer disabled
                    logger.warning(f"Visualizer disabled at iteration {iteration}")

                await asyncio.sleep(0.2)  # Update 5 times per second for smoother path

            except Exception as e:
                logger.error(f"Telemetry monitoring error: {e}")
                break

    async def shutdown(self):
        """Shutdown all components"""
        logger.info("Shutting down...")

        if self.drone:
            await self.drone.disconnect()

        if self.visualizer:
            self.visualizer.shutdown()

        logger.info("✓ Shutdown complete")


async def main():
    """Main entry point"""
    parser = argparse.ArgumentParser(
        description="Autonomous Waypoint Mission with MAVSDK"
    )
    parser.add_argument("mission", type=str, help="Path to mission JSON file")
    parser.add_argument(
        "--drone-config",
        default="config/drone_config.json",
        help="Path to drone configuration file",
    )
    parser.add_argument(
        "--safety-config",
        default="config/safety_params.json",
        help="Path to safety parameters file",
    )

    args = parser.parse_args()

    # Check if mission file exists
    if not Path(args.mission).exists():
        logger.error(f"Mission file not found: {args.mission}")
        return 1

    # Create controller
    controller = AutonomousMissionController(
        drone_config_path=args.drone_config, safety_config_path=args.safety_config
    )

    try:
        # Initialize
        if not await controller.initialize():
            logger.error("Initialization failed")
            return 1

        # Run mission
        success = await controller.run_mission(args.mission)

        # Shutdown
        await controller.shutdown()

        return 0 if success else 1

    except KeyboardInterrupt:
        logger.warning("Interrupted by user")
        await controller.shutdown()
        return 1
    except Exception as e:
        logger.exception(f"Unexpected error: {e}")
        await controller.shutdown()
        return 1


if __name__ == "__main__":
    exit_code = asyncio.run(main())
    sys.exit(exit_code)
