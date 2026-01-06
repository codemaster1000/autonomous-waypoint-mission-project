#!/usr/bin/env python3
"""
Safety monitoring demo - Test geofence and battery monitoring
"""

import asyncio
import sys
from loguru import logger

logger.remove()
logger.add(sys.stdout, format="<green>{time:HH:mm:ss}</green> | <level>{level: <8}</level> | <level>{message}</level>")

from src.core.drone_controller import MAVSDKDroneController
from src.core.drone_interface import ConnectionConfig, Position
from src.safety.safety_monitor import SafetyMonitor
from src.safety.geofence import Geofence


async def safety_monitoring_demo():
    """Demonstrate safety monitoring features"""
    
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
        
        # Create geofence (500m radius around home)
        home = await drone.get_home_position()
        geofence = Geofence.create_circular(
            center=home,
            radius=500.0,
            max_altitude=120.0,
            warning_buffer=50.0
        )
        
        # Create safety monitor
        safety = SafetyMonitor(
            drone=drone,
            battery_warning_threshold=30.0,
            battery_critical_threshold=15.0,
            geofence=geofence,
            enable_auto_rtl=True
        )
        
        logger.info("Starting safety monitoring...")
        
        # Start monitoring task
        monitor_task = asyncio.create_task(safety.start_monitoring(interval=2.0))
        
        # Monitor for 30 seconds
        for i in range(15):
            telemetry = await drone.get_telemetry()
            
            logger.info(
                f"Position: {telemetry.position.latitude:.6f}, "
                f"{telemetry.position.longitude:.6f}, "
                f"{telemetry.altitude_relative:.1f}m | "
                f"Battery: {telemetry.battery_percent:.1f}%"
            )
            
            # Check if inside geofence (only when in air)
            if telemetry.is_in_air:
                inside = geofence.is_inside(telemetry.position)
                distance = geofence.distance_to_boundary(telemetry.position)
                
                logger.info(
                    f"Geofence: {'INSIDE' if inside else 'OUTSIDE'} "
                    f"(distance to boundary: {distance:.1f}m)"
                )
            else:
                logger.info("Geofence: N/A (on ground)")
            
            await asyncio.sleep(2)
        
        # Stop monitoring
        safety.stop_monitoring()
        monitor_task.cancel()
        
        try:
            await monitor_task
        except asyncio.CancelledError:
            pass
        
        # Display safety status
        status = safety.get_safety_status()
        logger.info(f"\nSafety Status:")
        logger.info(f"  Level: {status['safety_level']}")
        logger.info(f"  Violations: {len(status['violations'])}")
        for violation in status['violations']:
            logger.info(f"    - {violation}")
        
        logger.info("✓ Safety monitoring demo complete!")
        
    except Exception as e:
        logger.exception(f"Error: {e}")
    finally:
        await drone.disconnect()


if __name__ == "__main__":
    asyncio.run(safety_monitoring_demo())
