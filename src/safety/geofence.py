"""
Geofence - Define and check geographic boundaries
Supports circular and polygonal geofences
"""

import math
from typing import List, Tuple, Optional
from enum import Enum
from loguru import logger

from ..core.drone_interface import Position


class GeofenceType(Enum):
    """Types of geofence shapes"""
    CIRCULAR = "circular"
    POLYGON = "polygon"


class Geofence:
    """
    Define and check geographic boundaries for drone operations.
    Prevents drone from flying outside designated area.
    """
    
    def __init__(
        self,
        geofence_type: GeofenceType,
        max_altitude: float = 120.0,  # meters
        min_altitude: float = 0.0,
        warning_buffer: float = 10.0  # meters inside boundary
    ):
        self.geofence_type = geofence_type
        self.max_altitude = max_altitude
        self.min_altitude = min_altitude
        self.warning_buffer = warning_buffer
        
        # Type-specific parameters
        self.center: Optional[Position] = None
        self.radius: Optional[float] = None
        self.vertices: List[Position] = []
    
    @classmethod
    def create_circular(
        cls,
        center: Position,
        radius: float,
        max_altitude: float = 120.0,
        warning_buffer: float = 10.0
    ) -> 'Geofence':
        """
        Create a circular geofence.
        
        Args:
            center: Center point of the circle
            radius: Radius in meters
            max_altitude: Maximum altitude in meters
            warning_buffer: Warning zone buffer in meters
            
        Returns:
            Geofence: Circular geofence instance
        """
        fence = cls(GeofenceType.CIRCULAR, max_altitude, 0.0, warning_buffer)
        fence.center = center
        fence.radius = radius
        
        logger.info(
            f"Created circular geofence: center={center}, "
            f"radius={radius}m, max_alt={max_altitude}m"
        )
        return fence
    
    @classmethod
    def create_polygon(
        cls,
        vertices: List[Position],
        max_altitude: float = 120.0,
        warning_buffer: float = 10.0
    ) -> 'Geofence':
        """
        Create a polygonal geofence.
        
        Args:
            vertices: List of vertices defining the polygon
            max_altitude: Maximum altitude in meters
            warning_buffer: Warning zone buffer in meters
            
        Returns:
            Geofence: Polygonal geofence instance
        """
        if len(vertices) < 3:
            raise ValueError("Polygon must have at least 3 vertices")
        
        fence = cls(GeofenceType.POLYGON, max_altitude, 0.0, warning_buffer)
        fence.vertices = vertices
        
        logger.info(
            f"Created polygonal geofence: {len(vertices)} vertices, "
            f"max_alt={max_altitude}m"
        )
        return fence
    
    def is_inside(self, position: Position) -> bool:
        """
        Check if position is inside geofence.
        
        Args:
            position: Position to check
            
        Returns:
            bool: True if inside geofence
        """
        # Check altitude bounds
        # For geofence checks, we need to use relative altitude, not MSL altitude
        # The geofence max_altitude is relative to ground, but position.altitude is MSL
        altitude_to_check = position.altitude
    
        # Calculate relative altitude by subtracting center altitude (ground level MSL)
        if self.center and self.geofence_type == GeofenceType.CIRCULAR:
            altitude_to_check = position.altitude - self.center.altitude
    
        if not (self.min_altitude <= altitude_to_check <= self.max_altitude):
            return False
    
        # Check horizontal bounds
        if self.geofence_type == GeofenceType.CIRCULAR:
            return self._is_inside_circle(position)
        elif self.geofence_type == GeofenceType.POLYGON:
            return self._is_inside_polygon(position)
    
        return False
    
    def is_in_warning_zone(self, position: Position) -> bool:
        """
        Check if position is in warning zone (near boundary).
        
        Args:
            position: Position to check
            
        Returns:
            bool: True if in warning zone
        """
        distance = self.distance_to_boundary(position)
        return 0 < distance <= self.warning_buffer
    
    def distance_to_boundary(self, position: Position) -> float:
        """
        Calculate distance from position to nearest boundary.
        
        Args:
            position: Position to check
            
        Returns:
            float: Distance to boundary in meters (negative if outside)
        """
        if self.geofence_type == GeofenceType.CIRCULAR:
            return self._distance_to_circle_boundary(position)
        elif self.geofence_type == GeofenceType.POLYGON:
            return self._distance_to_polygon_boundary(position)
        
        return 0.0
    
    def _is_inside_circle(self, position: Position) -> bool:
        """Check if position is inside circular geofence"""
        if not self.center or not self.radius:
            return False
        
        distance = self._haversine_distance(
            self.center.latitude, self.center.longitude,
            position.latitude, position.longitude
        )
        
        return distance <= self.radius
    
    def _distance_to_circle_boundary(self, position: Position) -> float:
        """Calculate distance to circular boundary"""
        if not self.center or not self.radius:
            return 0.0
        
        distance_to_center = self._haversine_distance(
            self.center.latitude, self.center.longitude,
            position.latitude, position.longitude
        )
        
        # Positive if inside, negative if outside
        return self.radius - distance_to_center
    
    def _is_inside_polygon(self, position: Position) -> bool:
        """
        Check if position is inside polygon using ray casting algorithm.
        """
        if len(self.vertices) < 3:
            return False
        
        x, y = position.latitude, position.longitude
        inside = False
        
        j = len(self.vertices) - 1
        for i in range(len(self.vertices)):
            xi, yi = self.vertices[i].latitude, self.vertices[i].longitude
            xj, yj = self.vertices[j].latitude, self.vertices[j].longitude
            
            if ((yi > y) != (yj > y)) and \
               (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
                inside = not inside
            
            j = i
        
        return inside
    
    def _distance_to_polygon_boundary(self, position: Position) -> float:
        """
        Calculate minimum distance to polygon boundary.
        Simplified version - returns approximate distance.
        """
        if len(self.vertices) < 3:
            return 0.0
        
        # Calculate distance to each edge
        min_distance = float('inf')
        
        for i in range(len(self.vertices)):
            j = (i + 1) % len(self.vertices)
            
            distance = self._point_to_line_distance(
                position,
                self.vertices[i],
                self.vertices[j]
            )
            
            min_distance = min(min_distance, distance)
        
        # If inside, distance is positive; if outside, negative
        if self._is_inside_polygon(position):
            return min_distance
        else:
            return -min_distance
    
    @staticmethod
    def _haversine_distance(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        """
        Calculate distance between two GPS coordinates using Haversine formula.
        
        Returns:
            float: Distance in meters
        """
        R = 6371000  # Earth radius in meters
        
        phi1 = math.radians(lat1)
        phi2 = math.radians(lat2)
        delta_phi = math.radians(lat2 - lat1)
        delta_lambda = math.radians(lon2 - lon1)
        
        a = math.sin(delta_phi/2)**2 + \
            math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda/2)**2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        
        return R * c
    
    @staticmethod
    def _point_to_line_distance(point: Position, line_start: Position, line_end: Position) -> float:
        """
        Calculate perpendicular distance from point to line segment.
        
        Returns:
            float: Distance in meters
        """
        # Simplified calculation using Haversine for endpoints
        d1 = Geofence._haversine_distance(
            point.latitude, point.longitude,
            line_start.latitude, line_start.longitude
        )
        d2 = Geofence._haversine_distance(
            point.latitude, point.longitude,
            line_end.latitude, line_end.longitude
        )
        
        # Return minimum distance to endpoints (simplified)
        return min(d1, d2)
    
    def get_info(self) -> dict:
        """Get geofence information"""
        info = {
            'type': self.geofence_type.value,
            'max_altitude': self.max_altitude,
            'min_altitude': self.min_altitude,
            'warning_buffer': self.warning_buffer
        }
        
        if self.geofence_type == GeofenceType.CIRCULAR:
            info['center'] = str(self.center) if self.center else None
            info['radius'] = self.radius
        elif self.geofence_type == GeofenceType.POLYGON:
            info['vertices'] = [str(v) for v in self.vertices]
        
        return info
