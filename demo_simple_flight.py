#!/usr/bin/env python3
"""
Simple demo mission - Basic takeoff, hold, and land
"""

import asyncio
import sys
from loguru import logger

logger.remove()
logger.add(sys.stdout, format="<green>{time:HH:mm:ss}</green> | <level>{level: <8}</level> | <level>{message}</level>")

from src.core.drone_controller import MAVSDKDroneController
from src.core.drone_interface import ConnectionConfig


async def simple_flight_demo():
    """Simple flight demonstration"""
    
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
        
        # Arm
        logger.info("Arming...")
        if not await drone.arm():
            logger.error("Arming failed")
            return
        
        # Takeoff
        logger.info("Taking off to 10m...")
        if not await drone.takeoff(10.0):
            logger.error("Takeoff failed")
            return
        
        # Hold position
        logger.info("Holding position for 10 seconds...")
        await asyncio.sleep(10)
        
        # Land
        logger.info("Landing...")
        if not await drone.land():
            logger.error("Landing failed")
            return
        
        logger.info("✓ Demo complete!")
        
    except Exception as e:
        logger.exception(f"Error: {e}")
    finally:
        await drone.disconnect()


if __name__ == "__main__":
    asyncio.run(simple_flight_demo())
