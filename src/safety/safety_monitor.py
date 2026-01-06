"""
Safety Monitor - Battery monitoring, auto-RTL, geofence validation
Implements tiered error handling strategy
"""

import asyncio
from typing import Optional, Callable, List
from enum import Enum
from loguru import logger

from ..core.drone_interface import DroneInterface, TelemetryData, Position
from .geofence import Geofence
from .no_fly_zones import NoFlyZoneManager


class SafetyLevel(Enum):
    """Safety alert levels for tiered error handling"""
    NORMAL = "normal"
    WARNING = "warning"  # Retry/recover
    CRITICAL = "critical"  # Immediate RTL
    EMERGENCY = "emergency"  # Land immediately


class SafetyViolation(Enum):
    """Types of safety violations"""
    LOW_BATTERY_WARNING = "low_battery_warning"
    LOW_BATTERY_CRITICAL = "low_battery_critical"
    GEOFENCE_WARNING = "geofence_warning"
    GEOFENCE_BREACH = "geofence_breach"
    NO_FLY_ZONE_WARNING = "no_fly_zone_warning"
    NO_FLY_ZONE_BREACH = "no_fly_zone_breach"
    CONNECTION_LOSS = "connection_loss"
    GPS_LOSS = "gps_loss"


class SafetyMonitor:
    """
    Monitors drone safety parameters and takes appropriate actions.
    Implements tiered error handling:
    - WARNING: Log and alert, continue operation
    - CRITICAL: Attempt recovery (RTL)
    - EMERGENCY: Immediate action (land now)
    """
    
    def __init__(
        self,
        drone: DroneInterface,
        battery_warning_threshold: float = 30.0,  # percent
        battery_critical_threshold: float = 15.0,  # percent
        geofence: Optional[Geofence] = None,
        no_fly_zone_manager: Optional[NoFlyZoneManager] = None,
        enable_auto_rtl: bool = True
    ):
        self.drone = drone
        self.battery_warning_threshold = battery_warning_threshold
        self.battery_critical_threshold = battery_critical_threshold
        self.geofence = geofence
        self.no_fly_zone_manager = no_fly_zone_manager
        self.enable_auto_rtl = enable_auto_rtl
        
        self._monitoring = False
        self._safety_level = SafetyLevel.NORMAL
        self._violations: List[SafetyViolation] = []
        self._callbacks = {}
        
        # State tracking for smart recovery
        self._battery_warning_triggered = False
        self._battery_critical_triggered = False
        self._geofence_warning_triggered = False
        self._rtl_initiated = False
        
        # Takeoff grace period tracking
        self._takeoff_time = None
        self._takeoff_grace_period = 5.0  # seconds
        
    def register_callback(
        self,
        violation: SafetyViolation,
        callback: Callable[[TelemetryData], None]
    ):
        """
        Register callback for specific safety violation.
        
        Args:
            violation: Type of violation to monitor
            callback: Function to call when violation occurs
        """
        self._callbacks[violation] = callback
        logger.info(f"Registered callback for {violation.value}")
    
    async def start_monitoring(self, interval: float = 1.0):
        """
        Start continuous safety monitoring.
        
        Args:
            interval: Monitoring interval in seconds
        """
        if self._monitoring:
            logger.warning("Safety monitoring already active")
            return
        
        self._monitoring = True
        logger.info("🛡️  Safety monitoring started")
        
        try:
            while self._monitoring:
                await self._check_all_safety_parameters()
                await asyncio.sleep(interval)
        except Exception as e:
            logger.error(f"Safety monitoring error: {e}")
            self._monitoring = False
    
    def stop_monitoring(self):
        """Stop safety monitoring"""
        self._monitoring = False
        logger.info("Safety monitoring stopped")
    
    async def _check_all_safety_parameters(self):
        """Check all safety parameters"""
        telemetry = await self.drone.get_telemetry()
        
        # Track takeoff for grace period
        if telemetry.is_in_air and self._takeoff_time is None:
            self._takeoff_time = asyncio.get_event_loop().time()
            logger.debug("Takeoff detected, starting grace period for geofence checks")
        elif not telemetry.is_in_air:
            self._takeoff_time = None  # Reset when landed
        
        # Check battery level
        await self._check_battery(telemetry)
        
        # Check geofence
        if self.geofence:
            await self._check_geofence(telemetry)
        
        # Check no-fly zones
        if self.no_fly_zone_manager:
            await self._check_no_fly_zones(telemetry)
        
        # Check GPS quality
        await self._check_gps(telemetry)
    
    async def _check_battery(self, telemetry: TelemetryData):
        """
        Check battery level and take appropriate action.
        Tiered approach:
        - WARNING (30%): Alert and log
        - CRITICAL (15%): Auto-RTL
        """
        battery_percent = telemetry.battery_percent
        
        # Critical battery level
        if battery_percent <= self.battery_critical_threshold:
            if not self._battery_critical_triggered:
                self._battery_critical_triggered = True
                self._safety_level = SafetyLevel.CRITICAL
                
                logger.critical(
                    f"🔋 CRITICAL BATTERY: {battery_percent:.1f}% "
                    f"(threshold: {self.battery_critical_threshold}%)"
                )
                
                # Add violation
                self._violations.append(SafetyViolation.LOW_BATTERY_CRITICAL)
                
                # Trigger callback if registered
                if SafetyViolation.LOW_BATTERY_CRITICAL in self._callbacks:
                    self._callbacks[SafetyViolation.LOW_BATTERY_CRITICAL](telemetry)
                
                # Auto-RTL if enabled
                if self.enable_auto_rtl and not self._rtl_initiated:
                    await self._initiate_emergency_rtl("Critical battery level")
        
        # Warning battery level
        elif battery_percent <= self.battery_warning_threshold:
            if not self._battery_warning_triggered:
                self._battery_warning_triggered = True
                self._safety_level = SafetyLevel.WARNING
                
                logger.warning(
                    f"🔋 LOW BATTERY WARNING: {battery_percent:.1f}% "
                    f"(threshold: {self.battery_warning_threshold}%)"
                )
                
                # Add violation
                self._violations.append(SafetyViolation.LOW_BATTERY_WARNING)
                
                # Trigger callback if registered
                if SafetyViolation.LOW_BATTERY_WARNING in self._callbacks:
                    self._callbacks[SafetyViolation.LOW_BATTERY_WARNING](telemetry)
        
        else:
            # Reset battery warnings if level recovers (e.g., after battery swap in SITL)
            if self._battery_warning_triggered and battery_percent > self.battery_warning_threshold + 5:
                self._battery_warning_triggered = False
                logger.info("Battery level recovered")
    
    async def _check_geofence(self, telemetry: TelemetryData):
        """
        Check if drone is within geofence boundaries.
        Tiered approach:
        - WARNING: Approaching boundary (buffer zone)
        - CRITICAL: Boundary breach - RTL
        """
        
        if not telemetry.is_in_air:
            return
        
        # Grace period after takeoff to allow telemetry to stabilize
        if self._takeoff_time is not None:
            time_since_takeoff = asyncio.get_event_loop().time() - self._takeoff_time
            if time_since_takeoff < self._takeoff_grace_period:
                return  # Skip geofence checks during grace period
        
        position = telemetry.position
        
        # Check if outside geofence
        if not self.geofence.is_inside(position):
            self._safety_level = SafetyLevel.CRITICAL
            
            logger.critical(
                f"🚨 GEOFENCE BREACH at {position}"
            )
            
            # Add violation
            self._violations.append(SafetyViolation.GEOFENCE_BREACH)
            
            # Trigger callback
            if SafetyViolation.GEOFENCE_BREACH in self._callbacks:
                self._callbacks[SafetyViolation.GEOFENCE_BREACH](telemetry)
            
            # Auto-RTL
            if self.enable_auto_rtl and not self._rtl_initiated:
                await self._initiate_emergency_rtl("Geofence breach")
        
        # Check if approaching geofence (warning zone)
        elif self.geofence.is_in_warning_zone(position):
            if not self._geofence_warning_triggered:
                self._geofence_warning_triggered = True
                self._safety_level = SafetyLevel.WARNING
                
                distance = self.geofence.distance_to_boundary(position)
                logger.warning(
                    f"⚠️  GEOFENCE WARNING: {distance:.1f}m from boundary"
                )
                
                # Add violation
                self._violations.append(SafetyViolation.GEOFENCE_WARNING)
                
                # Trigger callback
                if SafetyViolation.GEOFENCE_WARNING in self._callbacks:
                    self._callbacks[SafetyViolation.GEOFENCE_WARNING](telemetry)
        else:
            # Reset warning if back inside safe zone
            if self._geofence_warning_triggered:
                self._geofence_warning_triggered = False
                logger.info("Returned to safe geofence zone")
    
    async def _check_no_fly_zones(self, telemetry: TelemetryData):
        """
        Check if drone is approaching or inside no-fly zones.
        Tiered approach:
        - WARNING: Approaching no-fly zone
        - CRITICAL: Inside no-fly zone - RTL
        """
        position = telemetry.position
        
        # Check if inside any no-fly zone
        if self.no_fly_zone_manager.is_inside_no_fly_zone(position):
            self._safety_level = SafetyLevel.CRITICAL
            
            logger.critical(
                f"🚨 NO-FLY ZONE BREACH at {position}"
            )
            
            # Add violation
            self._violations.append(SafetyViolation.NO_FLY_ZONE_BREACH)
            
            # Trigger callback
            if SafetyViolation.NO_FLY_ZONE_BREACH in self._callbacks:
                self._callbacks[SafetyViolation.NO_FLY_ZONE_BREACH](telemetry)
            
            # Auto-RTL
            if self.enable_auto_rtl and not self._rtl_initiated:
                await self._initiate_emergency_rtl("No-fly zone breach")
        
        # Check if approaching no-fly zone
        else:
            distance = self.no_fly_zone_manager.distance_to_nearest_zone(position)
            if distance is not None and distance < 50:  # 50m warning distance
                logger.warning(
                    f"⚠️  NO-FLY ZONE WARNING: {distance:.1f}m from restricted area"
                )
                
                # Add violation
                self._violations.append(SafetyViolation.NO_FLY_ZONE_WARNING)
                
                # Trigger callback
                if SafetyViolation.NO_FLY_ZONE_WARNING in self._callbacks:
                    self._callbacks[SafetyViolation.NO_FLY_ZONE_WARNING](telemetry)
    
    async def _check_gps(self, telemetry: TelemetryData):
        """Check GPS signal quality"""
        # Check if position is valid
        if telemetry.position.latitude == 0 and telemetry.position.longitude == 0:
            logger.error("⚠️  GPS SIGNAL LOST")
            self._violations.append(SafetyViolation.GPS_LOSS)
            
            # Trigger callback
            if SafetyViolation.GPS_LOSS in self._callbacks:
                self._callbacks[SafetyViolation.GPS_LOSS](telemetry)
    
    async def _initiate_emergency_rtl(self, reason: str):
        """
        Initiate emergency Return-To-Launch.
        
        Args:
            reason: Reason for emergency RTL
        """
        if self._rtl_initiated:
            return
        
        self._rtl_initiated = True
        logger.critical(f"🚨 INITIATING EMERGENCY RTL: {reason}")
        
        try:
            success = await self.drone.return_to_launch()
            if success:
                logger.info("✓ Emergency RTL initiated successfully")
            else:
                logger.error("✗ Emergency RTL failed!")
        except Exception as e:
            logger.error(f"Emergency RTL exception: {e}")
    
    def get_safety_status(self) -> dict:
        """Get current safety status"""
        return {
            'monitoring_active': self._monitoring,
            'safety_level': self._safety_level.value,
            'violations': [v.value for v in self._violations],
            'rtl_initiated': self._rtl_initiated,
            'battery_warning_threshold': self.battery_warning_threshold,
            'battery_critical_threshold': self.battery_critical_threshold,
            'auto_rtl_enabled': self.enable_auto_rtl
        }
    
    def clear_violations(self):
        """Clear all recorded violations"""
        self._violations.clear()
        logger.info("Safety violations cleared")
    
    def reset_safety_state(self):
        """Reset all safety state flags"""
        self._battery_warning_triggered = False
        self._battery_critical_triggered = False
        self._geofence_warning_triggered = False
        self._rtl_initiated = False
        self._safety_level = SafetyLevel.NORMAL
        self._violations.clear()
        logger.info("Safety state reset")
