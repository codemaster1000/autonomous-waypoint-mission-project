#!/usr/bin/env python3
"""
Mission testing demo - Test mission loading and execution
"""

import asyncio
import sys
from loguru import logger

logger.remove()
logger.add(sys.stdout, format="<green>{time:HH:mm:ss}</green> | <level>{level: <8}</level> | <level>{message}</level>")

from src.core.drone_controller import MAVSDKDroneController
from src.core.drone_interface import ConnectionConfig
from src.missions.mission_planner import MissionPlanner


async def mission_test_demo():
    """Test mission loading and planning"""
    
    # Configuration
    config = ConnectionConfig(
        connection_string="udp://:14540",
        system_address=1
    )
    
    # Create drone controller
    drone = MAVSDKDroneController(config)
    
    try:
        # Connect
        logger.info("Connecting to drone...")
        if not await drone.connect():
            logger.error("Connection failed")
            return
        
        # Create mission planner
        planner = MissionPlanner(drone)
        
        # Load mission
        logger.info("Loading mission...")
        if not planner.load_mission_from_file("missions/simple_square.json"):
            logger.error("Failed to load mission")
            return
        
        # Display mission info
        info = planner.get_mission_info()
        logger.info(f"Mission: {info['name']}")
        logger.info(f"Waypoints: {info['waypoint_count']}")
        for wp_info in info['waypoints']:
            logger.info(f"  WP{wp_info['index']}: {wp_info['position']}")
        
        # Upload mission
        logger.info("Uploading mission...")
        if not await planner.upload_mission():
            logger.error("Mission upload failed")
            return
        
        logger.info("✓ Mission loaded and uploaded successfully!")
        
    except Exception as e:
        logger.exception(f"Error: {e}")
    finally:
        await drone.disconnect()


if __name__ == "__main__":
    asyncio.run(mission_test_demo())
