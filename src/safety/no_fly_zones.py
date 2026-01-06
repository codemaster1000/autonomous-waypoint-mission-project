"""
No-Fly Zones - Define and check restricted airspace areas
"""

from typing import List, Optional, Tuple
from dataclasses import dataclass
from loguru import logger

from ..core.drone_interface import Position
from .geofence import Geofence, GeofenceType


@dataclass
class NoFlyZone:
    """
    Represents a restricted airspace area.
    """
    name: str
    description: str
    geofence: Geofence
    severity: str = "high"  # low, medium, high
    
    def is_inside(self, position: Position) -> bool:
        """Check if position is inside no-fly zone"""
        return self.geofence.is_inside(position)
    
    def distance_to_zone(self, position: Position) -> float:
        """Calculate distance to no-fly zone boundary"""
        # For no-fly zones, we want distance from outside
        # Negative distance means inside (bad)
        return -self.geofence.distance_to_boundary(position)


class NoFlyZoneManager:
    """
    Manages multiple no-fly zones and checks for violations.
    """
    
    def __init__(self):
        self.zones: List[NoFlyZone] = []
        
    def add_zone(self, zone: NoFlyZone):
        """
        Add a no-fly zone.
        
        Args:
            zone: NoFlyZone to add
        """
        self.zones.append(zone)
        logger.info(f"Added no-fly zone: {zone.name} ({zone.severity} severity)")
    
    def add_circular_zone(
        self,
        name: str,
        center: Position,
        radius: float,
        description: str = "",
        severity: str = "high"
    ):
        """
        Add a circular no-fly zone.
        
        Args:
            name: Zone identifier
            center: Center point
            radius: Radius in meters
            description: Zone description
            severity: Severity level (low/medium/high)
        """
        geofence = Geofence.create_circular(
            center=center,
            radius=radius,
            max_altitude=1000.0  # No altitude restriction for no-fly zones
        )
        
        zone = NoFlyZone(
            name=name,
            description=description,
            geofence=geofence,
            severity=severity
        )
        
        self.add_zone(zone)
    
    def add_polygon_zone(
        self,
        name: str,
        vertices: List[Position],
        description: str = "",
        severity: str = "high"
    ):
        """
        Add a polygonal no-fly zone.
        
        Args:
            name: Zone identifier
            vertices: Polygon vertices
            description: Zone description
            severity: Severity level (low/medium/high)
        """
        geofence = Geofence.create_polygon(
            vertices=vertices,
            max_altitude=1000.0
        )
        
        zone = NoFlyZone(
            name=name,
            description=description,
            geofence=geofence,
            severity=severity
        )
        
        self.add_zone(zone)
    
    def remove_zone(self, name: str) -> bool:
        """
        Remove a no-fly zone by name.
        
        Args:
            name: Zone identifier
            
        Returns:
            bool: True if zone was removed
        """
        for i, zone in enumerate(self.zones):
            if zone.name == name:
                self.zones.pop(i)
                logger.info(f"Removed no-fly zone: {name}")
                return True
        
        logger.warning(f"No-fly zone not found: {name}")
        return False
    
    def is_inside_no_fly_zone(self, position: Position) -> bool:
        """
        Check if position is inside any no-fly zone.
        
        Args:
            position: Position to check
            
        Returns:
            bool: True if inside any no-fly zone
        """
        for zone in self.zones:
            if zone.is_inside(position):
                logger.warning(
                    f"Position {position} is inside no-fly zone: {zone.name}"
                )
                return True
        
        return False
    
    def get_violated_zones(self, position: Position) -> List[NoFlyZone]:
        """
        Get list of no-fly zones that contain the position.
        
        Args:
            position: Position to check
            
        Returns:
            List[NoFlyZone]: Zones containing the position
        """
        violated = []
        for zone in self.zones:
            if zone.is_inside(position):
                violated.append(zone)
        
        return violated
    
    def distance_to_nearest_zone(self, position: Position) -> Optional[float]:
        """
        Calculate distance to nearest no-fly zone.
        
        Args:
            position: Position to check
            
        Returns:
            Optional[float]: Distance in meters, or None if no zones exist
        """
        if not self.zones:
            return None
        
        min_distance = float('inf')
        
        for zone in self.zones:
            distance = zone.distance_to_zone(position)
            if distance >= 0:  # Only consider positive distances (outside zone)
                min_distance = min(min_distance, distance)
        
        return min_distance if min_distance != float('inf') else None
    
    def is_path_clear(
        self,
        start: Position,
        end: Position,
        num_samples: int = 20
    ) -> Tuple[bool, Optional[str]]:
        """
        Check if a path between two points intersects any no-fly zones.
        
        Args:
            start: Start position
            end: End position
            num_samples: Number of points to sample along path
            
        Returns:
            Tuple[bool, Optional[str]]: (is_clear, violated_zone_name)
        """
        # Sample points along the path
        for i in range(num_samples + 1):
            t = i / num_samples
            
            # Linear interpolation
            lat = start.latitude + t * (end.latitude - start.latitude)
            lon = start.longitude + t * (end.longitude - start.longitude)
            alt = start.altitude + t * (end.altitude - start.altitude)
            
            sample_pos = Position(lat, lon, alt)
            
            # Check if sample point is in any no-fly zone
            for zone in self.zones:
                if zone.is_inside(sample_pos):
                    logger.warning(
                        f"Path intersects no-fly zone: {zone.name} "
                        f"at sample {i}/{num_samples}"
                    )
                    return False, zone.name
        
        return True, None
    
    def get_zones_info(self) -> List[dict]:
        """Get information about all no-fly zones"""
        return [
            {
                'name': zone.name,
                'description': zone.description,
                'severity': zone.severity,
                'geofence': zone.geofence.get_info()
            }
            for zone in self.zones
        ]
    
    def clear_all_zones(self):
        """Remove all no-fly zones"""
        self.zones.clear()
        logger.info("All no-fly zones cleared")
    
    def get_zone_count(self) -> int:
        """Get number of defined no-fly zones"""
        return len(self.zones)
