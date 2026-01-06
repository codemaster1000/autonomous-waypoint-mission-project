"""
MAVSDK-based Drone Controller Implementation
Implements DroneInterface for PX4 drones (SITL and physical)
"""

import asyncio
from typing import List, Optional
from loguru import logger
from mavsdk import System
from mavsdk.mission import MissionItem, MissionPlan
from mavsdk.action import ActionError
from mavsdk.mission import MissionError

from .drone_interface import (
    DroneInterface,
    ConnectionConfig,
    DroneState,
    Position,
    Waypoint,
    TelemetryData,
)


class MAVSDKDroneController(DroneInterface):
    """
    MAVSDK implementation of DroneInterface.
    Supports PX4 drones in both SITL and physical configurations.
    """

    def __init__(self, config: ConnectionConfig):
        super().__init__(config)
        self.drone = System()
        self._is_connected = False
        self._mission_progress = 0
        self._current_mission: List[Waypoint] = []

    async def connect(self) -> bool:
        """Connect to the drone via MAVSDK"""
        try:
            logger.info(f"Connecting to drone at {self.config.connection_string}")
            await self.drone.connect(system_address=self.config.connection_string)

            # Wait for drone to be discovered
            logger.info("Waiting for drone to be discovered...")
            async for state in self.drone.core.connection_state():
                if state.is_connected:
                    logger.info("✓ Drone connected!")
                    self._is_connected = True
                    self.state = DroneState.CONNECTED

                    # Get and store home position
                    await self._wait_for_position()
                    return True

        except Exception as e:
            logger.error(f"Connection failed: {e}")
            self.state = DroneState.ERROR
            return False

    async def _wait_for_position(self, timeout: float = 30.0):
        """Wait for valid GPS position"""
        logger.info("Waiting for GPS position...")
        start_time = asyncio.get_event_loop().time()

        async for position in self.drone.telemetry.position():
            if position.latitude_deg != 0 and position.longitude_deg != 0:
                self._home_position = Position(
                    position.latitude_deg,
                    position.longitude_deg,
                    position.absolute_altitude_m,
                )
                logger.info(f"✓ Home position set: {self._home_position}")
                return

            if asyncio.get_event_loop().time() - start_time > timeout:
                logger.warning("GPS position timeout")
                break

    async def disconnect(self) -> None:
        """Disconnect from the drone"""
        logger.info("Disconnecting from drone")
        self._is_connected = False
        self.state = DroneState.DISCONNECTED

    async def arm(self) -> bool:
        """Arm the drone"""
        try:
            logger.info("Arming drone...")
            await self.drone.action.arm()
            self.state = DroneState.ARMED
            logger.info("✓ Drone armed")
            return True
        except ActionError as e:
            logger.error(f"Arming failed: {e}")
            return False

    async def disarm(self) -> bool:
        """Disarm the drone"""
        try:
            logger.info("Disarming drone...")
            await self.drone.action.disarm()
            self.state = DroneState.DISARMED
            logger.info("✓ Drone disarmed")
            return True
        except ActionError as e:
            logger.error(f"Disarming failed: {e}")
            return False

    async def takeoff(self, altitude: float) -> bool:
        """
        Takeoff to specified altitude.

        Args:
            altitude: Target altitude in meters (relative to home)
        """
        try:
            logger.info(f"Taking off to {altitude}m...")
            self.state = DroneState.TAKING_OFF

            # Set takeoff altitude
            await self.drone.action.set_takeoff_altitude(altitude)

            # Execute takeoff
            await self.drone.action.takeoff()

            # Wait for altitude to be reached
            await self._wait_for_altitude(altitude, tolerance=0.5)

            self.state = DroneState.IN_FLIGHT
            logger.info(f"✓ Takeoff complete at {altitude}m")
            return True

        except ActionError as e:
            logger.error(f"Takeoff failed: {e}")
            self.state = DroneState.ERROR
            return False

    async def _wait_for_altitude(self, target_altitude: float, tolerance: float = 0.5):
        """Wait until drone reaches target altitude"""
        async for position in self.drone.telemetry.position():
            current_altitude = position.relative_altitude_m
            if abs(current_altitude - target_altitude) < tolerance:
                logger.info(f"Reached target altitude: {current_altitude:.1f}m")
                return

    async def land(self) -> bool:
        """Land at current position"""
        try:
            logger.info("Landing...")
            self.state = DroneState.LANDING
            await self.drone.action.land()

            # Wait for landing to complete
            async for in_air in self.drone.telemetry.in_air():
                if not in_air:
                    logger.info("✓ Landing complete")
                    self.state = DroneState.DISARMED
                    return True

        except ActionError as e:
            logger.error(f"Landing failed: {e}")
            self.state = DroneState.ERROR
            return False

    async def return_to_launch(self) -> bool:
        """Return to launch position and land"""
        try:
            logger.info("Returning to launch...")
            self.state = DroneState.RETURNING
            await self.drone.action.return_to_launch()
            logger.info("✓ RTL initiated")
            return True
        except ActionError as e:
            logger.error(f"RTL failed: {e}")
            self.state = DroneState.ERROR
            return False

    async def goto_location(self, waypoint: Waypoint) -> bool:
        """
        Fly to a specific GPS location.

        Args:
            waypoint: Target waypoint
        """
        try:
            logger.info(f"Flying to waypoint: {waypoint.to_position()}")

            await self.drone.action.goto_location(
                waypoint.latitude,
                waypoint.longitude,
                waypoint.altitude,
                0,  # yaw angle (0 = north)
            )

            logger.info("✓ Goto command accepted")
            return True

        except ActionError as e:
            logger.error(f"Goto location failed: {e}")
            return False

    async def upload_mission(self, waypoints: List[Waypoint]) -> bool:
        """
        Upload a mission plan to the drone.

        Args:
            waypoints: List of waypoints to fly through
        """
        try:
            logger.info(f"Uploading mission with {len(waypoints)} waypoints...")

            # Convert waypoints to MAVSDK mission items
            mission_items = []
            for i, wp in enumerate(waypoints):
                is_fly_through = wp.hold_time == 0.0

                item = MissionItem(
                    wp.latitude,
                    wp.longitude,
                    wp.altitude,
                    wp.speed,
                    is_fly_through,  # Only fly through if no hold time
                    float("nan"),  # gimbal pitch
                    float("nan"),  # gimbal yaw
                    MissionItem.CameraAction.NONE,
                    wp.hold_time,
                    wp.acceptance_radius,
                    float("nan"),  # yaw angle
                    float("nan"),  # camera photo interval
                    float("nan"),  # camera_photo_distance_m
                    MissionItem.VehicleAction.NONE,  # vehicle_action
                )
                mission_items.append(item)

            # Create mission plan
            mission_plan = MissionPlan(mission_items)

            # Upload to drone
            await self.drone.mission.upload_mission(mission_plan)

            self._current_mission = waypoints
            logger.info("✓ Mission uploaded successfully")
            return True

        except MissionError as e:
            logger.error(f"Mission upload failed: {e}")
            return False

    async def start_mission(self) -> bool:
        """Start executing uploaded mission"""
        try:
            logger.info("Starting mission...")

            # Set mission item to first waypoint to ensure mission is ready
            await self.drone.mission.set_current_mission_item(0)

            # Small delay to allow mode transition
            await asyncio.sleep(0.5)

            # Retry logic for mission start (PX4 sometimes needs multiple attempts)
            max_retries = 3
            for attempt in range(max_retries):
                try:
                    await self.drone.mission.start_mission()
                    self.state = DroneState.MISSION_ACTIVE
                    logger.info("✓ Mission started")
                    return True
                except MissionError as e:
                    if attempt < max_retries - 1:
                        logger.warning(
                            f"Mission start attempt {attempt + 1} failed, retrying..."
                        )
                        await asyncio.sleep(1.0)
                    else:
                        raise e

            return False
        except MissionError as e:
            logger.error(f"Mission start failed: {e}")
            return False

    async def pause_mission(self) -> bool:
        """Pause current mission"""
        try:
            logger.info("Pausing mission...")
            await self.drone.mission.pause_mission()
            self.state = DroneState.MISSION_PAUSED
            logger.info("✓ Mission paused")
            return True
        except MissionError as e:
            logger.error(f"Mission pause failed: {e}")
            return False

    async def resume_mission(self) -> bool:
        """Resume paused mission"""
        try:
            logger.info("Resuming mission...")
            await self.drone.mission.start_mission()
            self.state = DroneState.MISSION_ACTIVE
            logger.info("✓ Mission resumed")
            return True
        except MissionError as e:
            logger.error(f"Mission resume failed: {e}")
            return False

    async def clear_mission(self) -> bool:
        """Clear uploaded mission from drone"""
        try:
            logger.info("Clearing mission...")
            await self.drone.mission.clear_mission()
            self._current_mission = []
            logger.info("✓ Mission cleared")
            return True
        except MissionError as e:
            logger.error(f"Mission clear failed: {e}")
            return False

    async def get_telemetry(self) -> TelemetryData:
        """Get current drone telemetry data"""
        # Get position
        position_data = None
        async for pos in self.drone.telemetry.position():
            position_data = pos
            break

        # Get battery
        battery_data = None
        async for bat in self.drone.telemetry.battery():
            battery_data = bat
            break

        # Get velocity
        velocity_data = None
        async for vel in self.drone.telemetry.velocity_ned():
            velocity_data = vel
            break

        # Get heading
        heading_data = None
        async for hdg in self.drone.telemetry.heading():
            heading_data = hdg
            break

        # Get armed state
        armed = False
        async for is_armed in self.drone.telemetry.armed():
            armed = is_armed
            break

        # Get in_air state
        in_air = False
        async for is_in_air in self.drone.telemetry.in_air():
            in_air = is_in_air
            break

        # Calculate ground speed from NED velocity
        ground_speed = 0.0
        if velocity_data:
            ground_speed = (
                velocity_data.north_m_s**2 + velocity_data.east_m_s**2
            ) ** 0.5

        return TelemetryData(
            position=Position(
                position_data.latitude_deg if position_data else 0.0,
                position_data.longitude_deg if position_data else 0.0,
                position_data.absolute_altitude_m if position_data else 0.0,
            ),
            battery_voltage=battery_data.voltage_v if battery_data else 0.0,
            battery_percent=battery_data.remaining_percent if battery_data else 0.0,
            ground_speed=ground_speed,
            heading=heading_data.heading_deg if heading_data else 0.0,
            is_armed=armed,
            is_in_air=in_air,
            altitude_relative=(
                position_data.relative_altitude_m if position_data else 0.0
            ),
        )

    async def get_home_position(self) -> Position:
        """Get the home position (launch location)"""
        if self._home_position:
            return self._home_position

        # If not cached, get current position as fallback
        async for position in self.drone.telemetry.position():
            return Position(
                position.latitude_deg,
                position.longitude_deg,
                position.absolute_altitude_m,
            )

    async def set_max_speed(self, speed: float) -> bool:
        """
        Set maximum flight speed.

        Args:
            speed: Maximum speed in m/s
        """
        try:
            logger.info(f"Setting max speed to {speed} m/s")
            await self.drone.action.set_maximum_speed(speed)
            logger.info("✓ Max speed set")
            return True
        except ActionError as e:
            logger.error(f"Set max speed failed: {e}")
            return False

    async def get_mission_progress(self) -> int:
        """Get current mission progress (waypoint index)"""
        async for progress in self.drone.mission.mission_progress():
            return progress.current
        return 0
