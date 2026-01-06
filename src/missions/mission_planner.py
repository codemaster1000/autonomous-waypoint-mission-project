"""
Mission Planner - Load, parse, and manage JSON mission files
Handles dynamic mission upload, modification, and execution
"""

import json
import asyncio
from typing import List, Dict, Optional, Any
from pathlib import Path
from dataclasses import asdict
from loguru import logger

from ..core.drone_interface import DroneInterface, Waypoint, Position


class MissionPlanner:
    """
    Manages mission loading, parsing, and execution.
    Supports JSON mission file format.
    """

    def __init__(self, drone: DroneInterface):
        self.drone = drone
        self.current_mission: Optional[Dict[str, Any]] = None
        self.waypoints: List[Waypoint] = []
        self._is_executing = False
        self._is_paused = False

    def load_mission_from_file(self, filepath: str) -> bool:
        """
        Load mission from JSON file.

        Args:
            filepath: Path to mission JSON file

        Returns:
            bool: True if mission loaded successfully
        """
        try:
            path = Path(filepath)
            if not path.exists():
                logger.error(f"Mission file not found: {filepath}")
                return False

            logger.info(f"Loading mission from {filepath}")

            with open(path, "r") as f:
                mission_data = json.load(f)

            # Validate mission format
            if not self._validate_mission(mission_data):
                logger.error("Mission validation failed")
                return False

            self.current_mission = mission_data
            self.waypoints = self._parse_waypoints(mission_data["waypoints"])

            logger.info(f"✓ Mission loaded: {len(self.waypoints)} waypoints")
            return True

        except json.JSONDecodeError as e:
            logger.error(f"Invalid JSON format: {e}")
            return False
        except Exception as e:
            logger.error(f"Failed to load mission: {e}")
            return False

    def load_mission_from_dict(self, mission_data: Dict[str, Any]) -> bool:
        """
        Load mission from dictionary.

        Args:
            mission_data: Mission data dictionary

        Returns:
            bool: True if mission loaded successfully
        """
        try:
            if not self._validate_mission(mission_data):
                logger.error("Mission validation failed")
                return False

            self.current_mission = mission_data
            self.waypoints = self._parse_waypoints(mission_data["waypoints"])

            logger.info(f"✓ Mission loaded: {len(self.waypoints)} waypoints")
            return True

        except Exception as e:
            logger.error(f"Failed to load mission: {e}")
            return False

    def _validate_mission(self, mission_data: Dict[str, Any]) -> bool:
        """Validate mission JSON structure"""
        required_fields = ["mission_name", "waypoints"]

        for field in required_fields:
            if field not in mission_data:
                logger.error(f"Missing required field: {field}")
                return False

        if not isinstance(mission_data["waypoints"], list):
            logger.error("Waypoints must be a list")
            return False

        if len(mission_data["waypoints"]) == 0:
            logger.error("Mission must have at least one waypoint")
            return False

        # Validate each waypoint
        for i, wp in enumerate(mission_data["waypoints"]):
            if not self._validate_waypoint(wp, i):
                return False

        return True

    def _validate_waypoint(self, waypoint: Dict[str, Any], index: int) -> bool:
        """Validate individual waypoint structure"""
        required_fields = ["latitude", "longitude", "altitude"]

        for field in required_fields:
            if field not in waypoint:
                logger.error(f"Waypoint {index}: Missing required field '{field}'")
                return False

        # Validate coordinate ranges
        lat = waypoint["latitude"]
        lon = waypoint["longitude"]
        alt = waypoint["altitude"]

        if not (-90 <= lat <= 90):
            logger.error(f"Waypoint {index}: Invalid latitude {lat}")
            return False

        if not (-180 <= lon <= 180):
            logger.error(f"Waypoint {index}: Invalid longitude {lon}")
            return False

        if alt < 0:
            logger.error(f"Waypoint {index}: Invalid altitude {alt}")
            return False

        return True

    def _parse_waypoints(self, waypoint_data: List[Dict[str, Any]]) -> List[Waypoint]:
        """Parse waypoint data into Waypoint objects"""
        waypoints = []

        for i, wp_dict in enumerate(waypoint_data):
            waypoint = Waypoint(
                latitude=wp_dict["latitude"],
                longitude=wp_dict["longitude"],
                altitude=wp_dict["altitude"],
                speed=wp_dict.get("speed", 5.0),
                hold_time=wp_dict.get("hold_time", 0.0),
                acceptance_radius=wp_dict.get("acceptance_radius", 1.0),
            )
            waypoints.append(waypoint)
            logger.debug(f"Waypoint {i}: {waypoint.to_position()}")

        return waypoints

    async def upload_mission(self) -> bool:
        """
        Upload current mission to drone.

        Returns:
            bool: True if upload successful
        """
        if not self.waypoints:
            logger.error("No mission loaded")
            return False

        return await self.drone.upload_mission(self.waypoints)

    async def execute_mission(self, auto_land: bool = True) -> bool:
        """
        Execute the loaded mission.

        Args:
            auto_land: Whether to automatically land after mission completion

        Returns:
            bool: True if mission completed successfully
        """
        if not self.waypoints:
            logger.error("No mission to execute")
            return False

        try:
            self._is_executing = True
            self._is_paused = False

            # Upload mission
            logger.info("Uploading mission to drone...")
            if not await self.upload_mission():
                logger.error("Failed to upload mission")
                return False

            # Start mission
            logger.info("Starting mission execution...")
            if not await self.drone.start_mission():
                logger.error("Failed to start mission")
                return False

            # Monitor mission progress
            await self._monitor_mission_progress()

            logger.info("✓ Mission completed!")

            # Check mission config for auto_rtl or auto_land
            if self.current_mission:
                auto_rtl = self.current_mission.get("auto_rtl_on_completion", False)
                auto_land_from_mission = self.current_mission.get(
                    "auto_land", auto_land
                )

                if auto_rtl:
                    logger.info("Mission configured for RTL - returning to launch...")
                    await self.drone.return_to_launch()
                    # Wait for RTL to complete (drone lands at home)
                    await asyncio.sleep(5)  # Give time for RTL to initiate
                    await self._wait_for_landing()
                elif auto_land_from_mission:
                    logger.info("Auto-landing at current position...")
                    await self.drone.land()
            elif auto_land:
                logger.info("Auto-landing...")
                await self.drone.land()

            self._is_executing = False
            return True

        except Exception as e:
            logger.error(f"Mission execution failed: {e}")
            self._is_executing = False
            return False

    async def _wait_for_landing(self):
        """Wait for drone to land"""
        logger.info("Waiting for landing to complete...")
        while True:
            telemetry = await self.drone.get_telemetry()
            if not telemetry.is_in_air:
                logger.info("✓ Landed")
                break
            await asyncio.sleep(1)

    async def _monitor_mission_progress(self):
        """Monitor mission execution progress"""
        last_waypoint = -1

        while self._is_executing and not self._is_paused:
            await asyncio.sleep(1)

            # Get current mission progress
            try:
                current_waypoint = await self.drone.get_mission_progress()

                # Log progress when waypoint changes
                if current_waypoint != last_waypoint and current_waypoint > 0:
                    logger.info(
                        f"Mission progress: waypoint {current_waypoint}/{len(self.waypoints)}"
                    )
                    last_waypoint = current_waypoint

                # Check if mission complete (reached last waypoint)
                # PX4 mission progress goes to len(waypoints) when complete
                if current_waypoint >= len(self.waypoints):
                    logger.info("All waypoints reached - mission complete")
                    break

            except Exception as e:
                logger.debug(f"Could not get mission progress: {e}")

            # Fallback: check if landed
            telemetry = await self.drone.get_telemetry()
            if not telemetry.is_in_air:
                logger.info("Drone landed - mission complete")
                break

    async def pause_mission(self) -> bool:
        """
        Pause mission execution.

        Returns:
            bool: True if pause successful
        """
        if not self._is_executing:
            logger.warning("No mission is executing")
            return False

        success = await self.drone.pause_mission()
        if success:
            self._is_paused = True
            logger.info("Mission paused")
        return success

    async def resume_mission(self) -> bool:
        """
        Resume paused mission.

        Returns:
            bool: True if resume successful
        """
        if not self._is_paused:
            logger.warning("Mission is not paused")
            return False

        success = await self.drone.resume_mission()
        if success:
            self._is_paused = False
            logger.info("Mission resumed")
        return success

    async def abort_mission(self) -> bool:
        """
        Abort current mission and return to launch.

        Returns:
            bool: True if abort successful
        """
        logger.warning("Aborting mission - returning to launch")
        self._is_executing = False
        self._is_paused = False
        return await self.drone.return_to_launch()

    def modify_waypoint(self, index: int, waypoint: Waypoint) -> bool:
        """
        Modify a waypoint in the current mission.

        Args:
            index: Waypoint index to modify
            waypoint: New waypoint data

        Returns:
            bool: True if modification successful
        """
        if not self.waypoints:
            logger.error("No mission loaded")
            return False

        if index < 0 or index >= len(self.waypoints):
            logger.error(f"Invalid waypoint index: {index}")
            return False

        self.waypoints[index] = waypoint
        logger.info(f"Modified waypoint {index}: {waypoint.to_position()}")

        # Update mission data if it exists
        if self.current_mission:
            self.current_mission["waypoints"][index] = {
                "latitude": waypoint.latitude,
                "longitude": waypoint.longitude,
                "altitude": waypoint.altitude,
                "speed": waypoint.speed,
                "hold_time": waypoint.hold_time,
                "acceptance_radius": waypoint.acceptance_radius,
            }

        return True

    def add_waypoint(self, waypoint: Waypoint, index: Optional[int] = None) -> bool:
        """
        Add a new waypoint to the mission.

        Args:
            waypoint: Waypoint to add
            index: Position to insert (None = append to end)

        Returns:
            bool: True if addition successful
        """
        if index is None:
            self.waypoints.append(waypoint)
            logger.info(f"Added waypoint at end: {waypoint.to_position()}")
        else:
            if index < 0 or index > len(self.waypoints):
                logger.error(f"Invalid waypoint index: {index}")
                return False
            self.waypoints.insert(index, waypoint)
            logger.info(f"Inserted waypoint at {index}: {waypoint.to_position()}")

        return True

    def remove_waypoint(self, index: int) -> bool:
        """
        Remove a waypoint from the mission.

        Args:
            index: Waypoint index to remove

        Returns:
            bool: True if removal successful
        """
        if not self.waypoints:
            logger.error("No mission loaded")
            return False

        if index < 0 or index >= len(self.waypoints):
            logger.error(f"Invalid waypoint index: {index}")
            return False

        removed = self.waypoints.pop(index)
        logger.info(f"Removed waypoint {index}: {removed.to_position()}")
        return True

    def save_mission(self, filepath: str) -> bool:
        """
        Save current mission to JSON file.

        Args:
            filepath: Path to save mission file

        Returns:
            bool: True if save successful
        """
        if not self.current_mission:
            logger.error("No mission to save")
            return False

        try:
            # Update waypoints in mission data
            self.current_mission["waypoints"] = [
                {
                    "latitude": wp.latitude,
                    "longitude": wp.longitude,
                    "altitude": wp.altitude,
                    "speed": wp.speed,
                    "hold_time": wp.hold_time,
                    "acceptance_radius": wp.acceptance_radius,
                }
                for wp in self.waypoints
            ]

            # Save to file
            path = Path(filepath)
            path.parent.mkdir(parents=True, exist_ok=True)

            with open(path, "w") as f:
                json.dump(self.current_mission, f, indent=2)

            logger.info(f"✓ Mission saved to {filepath}")
            return True

        except Exception as e:
            logger.error(f"Failed to save mission: {e}")
            return False

    def get_mission_info(self) -> Dict[str, Any]:
        """Get information about current mission"""
        if not self.current_mission:
            return {}

        return {
            "name": self.current_mission.get("mission_name", "Unknown"),
            "description": self.current_mission.get("description", ""),
            "waypoint_count": len(self.waypoints),
            "is_executing": self._is_executing,
            "is_paused": self._is_paused,
            "waypoints": [
                {
                    "index": i,
                    "position": str(wp.to_position()),
                    "speed": wp.speed,
                    "hold_time": wp.hold_time,
                }
                for i, wp in enumerate(self.waypoints)
            ],
        }
