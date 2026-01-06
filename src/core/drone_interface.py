"""
Hardware Abstraction Layer for Drone Operations
Supports both SITL simulation and physical drones
"""

from abc import ABC, abstractmethod
from typing import List, Tuple, Optional
from dataclasses import dataclass
from enum import Enum


class DroneState(Enum):
    """Drone operational states"""
    DISCONNECTED = "disconnected"
    CONNECTED = "connected"
    ARMED = "armed"
    DISARMED = "disarmed"
    TAKING_OFF = "taking_off"
    IN_FLIGHT = "in_flight"
    LANDING = "landing"
    MISSION_ACTIVE = "mission_active"
    MISSION_PAUSED = "mission_paused"
    RETURNING = "returning"
    ERROR = "error"


@dataclass
class Position:
    """GPS position representation"""
    latitude: float  # degrees
    longitude: float  # degrees
    altitude: float  # meters (absolute altitude MSL)
    
    def __str__(self):
        return f"({self.latitude:.6f}, {self.longitude:.6f}, {self.altitude:.1f}m)"


@dataclass
class Waypoint:
    """Mission waypoint representation"""
    latitude: float
    longitude: float
    altitude: float  # meters (relative to home)
    speed: float = 5.0  # m/s
    hold_time: float = 0.0  # seconds
    acceptance_radius: float = 1.0  # meters
    
    def to_position(self) -> Position:
        """Convert to Position object"""
        return Position(self.latitude, self.longitude, self.altitude)


@dataclass
class TelemetryData:
    """Current drone telemetry"""
    position: Position
    battery_voltage: float  # volts
    battery_percent: float  # 0-100
    ground_speed: float  # m/s
    heading: float  # degrees
    is_armed: bool
    is_in_air: bool
    altitude_relative: float  # meters (relative to home)


@dataclass
class ConnectionConfig:
    """Connection configuration for different drone types"""
    connection_string: str
    system_address: int = 1
    component_id: int = 1
    timeout: float = 30.0  # seconds


class DroneInterface(ABC):
    """
    Abstract base class for drone control operations.
    Provides hardware abstraction for SITL and physical drones.
    """
    
    def __init__(self, config: ConnectionConfig):
        self.config = config
        self.state = DroneState.DISCONNECTED
        self._home_position: Optional[Position] = None
    
    @abstractmethod
    async def connect(self) -> bool:
        """
        Connect to the drone.
        
        Returns:
            bool: True if connection successful
        """
        pass
    
    @abstractmethod
    async def disconnect(self) -> None:
        """Disconnect from the drone"""
        pass
    
    @abstractmethod
    async def arm(self) -> bool:
        """
        Arm the drone motors.
        
        Returns:
            bool: True if arming successful
        """
        pass
    
    @abstractmethod
    async def disarm(self) -> bool:
        """
        Disarm the drone motors.
        
        Returns:
            bool: True if disarming successful
        """
        pass
    
    @abstractmethod
    async def takeoff(self, altitude: float) -> bool:
        """
        Takeoff to specified altitude.
        
        Args:
            altitude: Target altitude in meters (relative to home)
            
        Returns:
            bool: True if takeoff successful
        """
        pass
    
    @abstractmethod
    async def land(self) -> bool:
        """
        Land at current position.
        
        Returns:
            bool: True if landing successful
        """
        pass
    
    @abstractmethod
    async def return_to_launch(self) -> bool:
        """
        Return to launch position and land.
        
        Returns:
            bool: True if RTL initiated successfully
        """
        pass
    
    @abstractmethod
    async def goto_location(self, waypoint: Waypoint) -> bool:
        """
        Fly to a specific GPS location.
        
        Args:
            waypoint: Target waypoint
            
        Returns:
            bool: True if command accepted
        """
        pass
    
    @abstractmethod
    async def upload_mission(self, waypoints: List[Waypoint]) -> bool:
        """
        Upload a mission plan to the drone.
        
        Args:
            waypoints: List of waypoints to fly through
            
        Returns:
            bool: True if upload successful
        """
        pass
    
    @abstractmethod
    async def start_mission(self) -> bool:
        """
        Start executing uploaded mission.
        
        Returns:
            bool: True if mission started
        """
        pass
    
    @abstractmethod
    async def pause_mission(self) -> bool:
        """
        Pause current mission execution.
        
        Returns:
            bool: True if mission paused
        """
        pass
    
    @abstractmethod
    async def resume_mission(self) -> bool:
        """
        Resume paused mission.
        
        Returns:
            bool: True if mission resumed
        """
        pass
    
    @abstractmethod
    async def clear_mission(self) -> bool:
        """
        Clear uploaded mission from drone.
        
        Returns:
            bool: True if mission cleared
        """
        pass
    
    @abstractmethod
    async def get_telemetry(self) -> TelemetryData:
        """
        Get current drone telemetry data.
        
        Returns:
            TelemetryData: Current telemetry information
        """
        pass
    
    @abstractmethod
    async def get_home_position(self) -> Position:
        """
        Get the home position (launch location).
        
        Returns:
            Position: Home position coordinates
        """
        pass
    
    @abstractmethod
    async def set_max_speed(self, speed: float) -> bool:
        """
        Set maximum flight speed.
        
        Args:
            speed: Maximum speed in m/s
            
        Returns:
            bool: True if speed set successfully
        """
        pass
    
    def get_state(self) -> DroneState:
        """Get current drone state"""
        return self.state
    
    def is_connected(self) -> bool:
        """Check if drone is connected"""
        return self.state != DroneState.DISCONNECTED
    
    def is_ready_for_flight(self) -> bool:
        """Check if drone is ready for flight operations"""
        return self.state in [
            DroneState.ARMED,
            DroneState.IN_FLIGHT,
            DroneState.MISSION_ACTIVE
        ]
