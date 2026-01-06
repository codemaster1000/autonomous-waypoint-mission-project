"""
RViz Publisher - Publish drone telemetry and mission data to RViz for visualization
Requires ROS 2 to be installed
"""

import asyncio
from typing import List, Optional, Tuple
from dataclasses import dataclass
from loguru import logger

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped, Point
    from nav_msgs.msg import Path
    from visualization_msgs.msg import Marker, MarkerArray
    from std_msgs.msg import ColorRGBA

    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False
    logger.warning("ROS 2 not available - RViz visualization disabled")

from ..core.drone_interface import Position, Waypoint, TelemetryData


@dataclass
class PathPoint:
    """Store a point in the path with all necessary data"""

    x: float  # Local X coordinate (East) in meters
    y: float  # Local Y coordinate (North) in meters
    z: float  # Local Z coordinate (Up/altitude) in meters
    latitude: float
    longitude: float
    altitude: float


class RVizPublisher:
    """
    Publishes drone position, waypoints, and path to RViz for visualization.
    Requires ROS 2 to be installed and configured.
    """

    def __init__(self, node_name: str = "drone_visualizer"):
        if not ROS_AVAILABLE:
            logger.error("ROS 2 is not available - cannot create RViz publisher")
            self.enabled = False
            return

        self.enabled = True
        self.node_name = node_name
        self.node: Optional[Node] = None

        # Publishers
        self.position_pub = None
        self.path_pub = None
        self.path_marker_pub = None  # For LINE_STRIP marker (better visualization)
        self.waypoint_pub = None
        self.geofence_pub = None
        self.no_fly_zone_pub = None
        self.drone_marker_pub = None  # For drone position marker

        # Data storage - store full path points with local coordinates
        self.path_points: List[PathPoint] = []
        self.waypoints: List[Waypoint] = []

        # Home position for local coordinate conversion
        self.home_position: Optional[Position] = None

        # Frame IDs
        self.global_frame = "map"
        self.local_frame = "base_link"

    def set_home_position(self, home: Position):
        """Set home position for GPS to local coordinate conversion"""
        self.home_position = home
        logger.info(
            f"RViz home position set: ({home.latitude:.6f}, {home.longitude:.6f}, {home.altitude:.1f}m)"
        )
        # Publish home marker at origin
        self._publish_home_marker()

    def _publish_home_marker(self):
        """Publish a marker at the home/origin position"""
        if not self.enabled or not self.drone_marker_pub:
            return

        marker = Marker()
        marker.header.stamp = self.node.get_clock().now().to_msg()
        marker.header.frame_id = self.global_frame
        marker.ns = "home"
        marker.id = 999
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD

        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = 0.5
        marker.pose.orientation.w = 1.0

        marker.scale.x = 3.0
        marker.scale.y = 3.0
        marker.scale.z = 1.0

        # Yellow for home
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.8

        marker.lifetime.sec = 0

        self.drone_marker_pub.publish(marker)

        # Add "HOME" label
        text_marker = Marker()
        text_marker.header.stamp = self.node.get_clock().now().to_msg()
        text_marker.header.frame_id = self.global_frame
        text_marker.ns = "home_label"
        text_marker.id = 998
        text_marker.type = Marker.TEXT_VIEW_FACING
        text_marker.action = Marker.ADD

        text_marker.pose.position.x = 0.0
        text_marker.pose.position.y = 0.0
        text_marker.pose.position.z = 3.0

        text_marker.text = "HOME"
        text_marker.scale.z = 3.0

        text_marker.color.r = 1.0
        text_marker.color.g = 1.0
        text_marker.color.b = 0.0
        text_marker.color.a = 1.0

        text_marker.lifetime.sec = 0

        self.drone_marker_pub.publish(text_marker)

    def _gps_to_local(
        self, lat: float, lon: float, alt: float
    ) -> Tuple[float, float, float]:
        """
        Convert GPS coordinates to local ENU (East-North-Up) coordinates.

        Args:
            lat: Latitude in degrees
            lon: Longitude in degrees
            alt: Altitude in meters (relative)

        Returns:
            tuple: (x, y, z) in meters relative to home position
        """
        import math

        if self.home_position is None:
            # No home position set, return zeros
            return (0.0, 0.0, alt)

        # Earth radius in meters
        R = 6371000.0

        # Convert to radians
        lat1 = math.radians(self.home_position.latitude)
        lat2 = math.radians(lat)
        lon1 = math.radians(self.home_position.longitude)
        lon2 = math.radians(lon)

        # Calculate local ENU coordinates
        # East (x) - positive is east
        x = R * (lon2 - lon1) * math.cos((lat1 + lat2) / 2)

        # North (y) - positive is north
        y = R * (lat2 - lat1)

        # Up (z) - relative altitude
        z = alt

        return (x, y, z)

    def initialize(self):
        """Initialize ROS 2 node and publishers"""
        if not self.enabled:
            return False

        try:
            # Initialize ROS 2
            if not rclpy.ok():
                rclpy.init()

            # Create node
            self.node = Node(self.node_name)

            # Create publishers with large queue for real-time updates
            self.position_pub = self.node.create_publisher(
                PoseStamped, "/drone/position", 100
            )

            self.path_pub = self.node.create_publisher(Path, "/drone/path", 100)

            # LINE_STRIP marker for better path visualization
            self.path_marker_pub = self.node.create_publisher(
                Marker, "/drone/path_marker", 100
            )

            # Drone position marker (sphere)
            self.drone_marker_pub = self.node.create_publisher(
                Marker, "/drone/marker", 100
            )

            self.waypoint_pub = self.node.create_publisher(
                MarkerArray, "/drone/waypoints", 10
            )

            self.geofence_pub = self.node.create_publisher(
                Marker, "/drone/geofence", 10
            )

            self.no_fly_zone_pub = self.node.create_publisher(
                MarkerArray, "/drone/no_fly_zones", 10
            )

            logger.info("✓ RViz publisher initialized")
            return True

        except Exception as e:
            logger.error(f"Failed to initialize RViz publisher: {e}")
            self.enabled = False
            return False

    def publish_position(self, telemetry: TelemetryData):
        """
        Publish current drone position and update path.

        Args:
            telemetry: Current drone telemetry data
        """
        if not self.enabled:
            logger.debug(f"Visualizer not enabled, skipping position publish")
            return
        if not self.position_pub:
            logger.warning(f"Position publisher not initialized, skipping")
            return

        try:
            # Convert GPS to local ENU coordinates
            x, y, z = self._gps_to_local(
                telemetry.position.latitude,
                telemetry.position.longitude,
                telemetry.altitude_relative,
            )

            # Store path point
            path_point = PathPoint(
                x=x,
                y=y,
                z=z,
                latitude=telemetry.position.latitude,
                longitude=telemetry.position.longitude,
                altitude=telemetry.altitude_relative,
            )
            self.path_points.append(path_point)

            # Log EVERY path point for debugging
            logger.info(
                f"📍 Path update #{len(self.path_points)}: pos=({x:.1f}, {y:.1f}, {z:.1f}m)"
            )

            # Publish PoseStamped for position
            msg = PoseStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = self.global_frame
            msg.pose.position.x = x
            msg.pose.position.y = y
            msg.pose.position.z = z
            msg.pose.orientation.w = 1.0
            self.position_pub.publish(msg)

            # Publish drone marker (magenta sphere like in reference image)
            self._publish_drone_marker(x, y, z)

            # Publish accumulated path
            self._publish_path()

        except Exception as e:
            logger.error(f"Failed to publish position: {e}")

    def _publish_drone_marker(self, x: float, y: float, z: float):
        """Publish a sphere marker at drone's current position"""
        if not self.drone_marker_pub:
            return

        marker = Marker()
        marker.header.stamp = self.node.get_clock().now().to_msg()
        marker.header.frame_id = self.global_frame
        marker.ns = "drone"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z
        marker.pose.orientation.w = 1.0

        # Size of the drone marker
        marker.scale.x = 1.5
        marker.scale.y = 1.5
        marker.scale.z = 1.5

        # Magenta color like reference image
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        marker.lifetime.sec = 0  # Persistent

        self.drone_marker_pub.publish(marker)

    def _publish_path(self):
        """Publish the accumulated flight path"""
        if not self.enabled or not self.path_pub or len(self.path_points) < 2:
            return

        try:
            # Publish nav_msgs/Path
            path_msg = Path()
            path_msg.header.stamp = self.node.get_clock().now().to_msg()
            path_msg.header.frame_id = self.global_frame

            for point in self.path_points:
                pose = PoseStamped()
                pose.header.frame_id = self.global_frame
                pose.pose.position.x = point.x
                pose.pose.position.y = point.y
                pose.pose.position.z = point.z
                pose.pose.orientation.w = 1.0
                path_msg.poses.append(pose)

            self.path_pub.publish(path_msg)

            # Also publish as LINE_STRIP marker for better visualization
            if self.path_marker_pub:
                self._publish_path_marker()

        except Exception as e:
            logger.error(f"Failed to publish path: {e}")

    def _publish_path_marker(self):
        """Publish path as LINE_STRIP marker for better visualization"""
        if len(self.path_points) < 2:
            return

        marker = Marker()
        marker.header.stamp = self.node.get_clock().now().to_msg()
        marker.header.frame_id = self.global_frame
        marker.ns = "flight_path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD

        # Line width
        marker.scale.x = 0.3  # Line width in meters

        # Magenta/purple color like reference image
        marker.color.r = 0.8
        marker.color.g = 0.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        # Add all path points
        for point in self.path_points:
            p = Point()
            p.x = point.x
            p.y = point.y
            p.z = point.z
            marker.points.append(p)

        marker.lifetime.sec = 0  # Persistent

        self.path_marker_pub.publish(marker)

    def publish_path(self):
        """Publish drone's historical path (legacy method for compatibility)"""
        self._publish_path()

    def publish_waypoints(self, waypoints: List[Waypoint]):
        """
        Publish mission waypoints as markers.

        Args:
            waypoints: List of mission waypoints
        """
        if not self.enabled or not self.waypoint_pub:
            return

        self.waypoints = waypoints

        try:
            marker_array = MarkerArray()

            for i, wp in enumerate(waypoints):
                # Convert GPS to local ENU coordinates
                x, y, z = self._gps_to_local(wp.latitude, wp.longitude, wp.altitude)

                # Waypoint sphere marker
                marker = Marker()
                marker.header.stamp = self.node.get_clock().now().to_msg()
                marker.header.frame_id = self.global_frame
                marker.ns = "waypoints"
                marker.id = i
                marker.type = Marker.SPHERE
                marker.action = Marker.ADD

                marker.pose.position.x = x
                marker.pose.position.y = y
                marker.pose.position.z = z
                marker.pose.orientation.w = 1.0

                marker.scale.x = 3.0
                marker.scale.y = 3.0
                marker.scale.z = 3.0

                # Green color for waypoints
                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0
                marker.color.a = 0.8

                marker.lifetime.sec = 0  # Persistent

                marker_array.markers.append(marker)

                # Waypoint number text
                text_marker = Marker()
                text_marker.header.stamp = self.node.get_clock().now().to_msg()
                text_marker.header.frame_id = self.global_frame
                text_marker.ns = "waypoint_labels"
                text_marker.id = i + 1000
                text_marker.type = Marker.TEXT_VIEW_FACING
                text_marker.action = Marker.ADD

                text_marker.pose.position.x = x
                text_marker.pose.position.y = y
                text_marker.pose.position.z = z + 4.0

                text_marker.text = f"WP{i+1}"
                text_marker.scale.z = 2.5

                text_marker.color.r = 1.0
                text_marker.color.g = 1.0
                text_marker.color.b = 1.0
                text_marker.color.a = 1.0

                text_marker.lifetime.sec = 0

                marker_array.markers.append(text_marker)

                # Add vertical line from ground to waypoint
                line_marker = Marker()
                line_marker.header.stamp = self.node.get_clock().now().to_msg()
                line_marker.header.frame_id = self.global_frame
                line_marker.ns = "waypoint_lines"
                line_marker.id = i + 2000
                line_marker.type = Marker.LINE_STRIP
                line_marker.action = Marker.ADD

                line_marker.scale.x = 0.1  # Line width

                # Add ground point and waypoint
                ground_point = Point()
                ground_point.x = x
                ground_point.y = y
                ground_point.z = 0.0
                line_marker.points.append(ground_point)

                wp_point = Point()
                wp_point.x = x
                wp_point.y = y
                wp_point.z = z
                line_marker.points.append(wp_point)

                line_marker.color.r = 0.0
                line_marker.color.g = 1.0
                line_marker.color.b = 0.0
                line_marker.color.a = 0.5

                line_marker.lifetime.sec = 0

                marker_array.markers.append(line_marker)

            self.waypoint_pub.publish(marker_array)
            logger.info(f"Published {len(waypoints)} waypoints to RViz")

        except Exception as e:
            logger.error(f"Failed to publish waypoints: {e}")

    def publish_geofence(
        self,
        center_lat: float,
        center_lon: float,
        radius: float,
        max_altitude: float = 120.0,
    ):
        """
        Publish geofence boundary as a cylinder marker.
        """
        if not self.enabled or not self.geofence_pub:
            return

        try:
            # Convert center to local coordinates
            x, y, _ = self._gps_to_local(center_lat, center_lon, 0)

            marker = Marker()
            marker.header.stamp = self.node.get_clock().now().to_msg()
            marker.header.frame_id = self.global_frame
            marker.ns = "geofence"
            marker.id = 0
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD

            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = max_altitude / 2

            marker.scale.x = radius * 2
            marker.scale.y = radius * 2
            marker.scale.z = max_altitude

            # Blue transparent
            marker.color.r = 0.0
            marker.color.g = 0.5
            marker.color.b = 1.0
            marker.color.a = 0.15

            marker.lifetime.sec = 0

            self.geofence_pub.publish(marker)

        except Exception as e:
            logger.error(f"Failed to publish geofence: {e}")

    def publish_no_fly_zones(self, zones: list):
        """
        Publish no-fly zones as red cylinder markers.
        """
        if not self.enabled or not self.no_fly_zone_pub:
            return

        try:
            marker_array = MarkerArray()

            for i, zone in enumerate(zones):
                x, y, _ = self._gps_to_local(zone["latitude"], zone["longitude"], 0)

                marker = Marker()
                marker.header.stamp = self.node.get_clock().now().to_msg()
                marker.header.frame_id = self.global_frame
                marker.ns = "no_fly_zones"
                marker.id = i
                marker.type = Marker.CYLINDER
                marker.action = Marker.ADD

                marker.pose.position.x = x
                marker.pose.position.y = y
                marker.pose.position.z = zone.get("max_altitude", 100) / 2

                marker.scale.x = zone["radius"] * 2
                marker.scale.y = zone["radius"] * 2
                marker.scale.z = zone.get("max_altitude", 100)

                # Red transparent
                marker.color.r = 1.0
                marker.color.g = 0.0
                marker.color.b = 0.0
                marker.color.a = 0.3

                marker.lifetime.sec = 0

                marker_array.markers.append(marker)

            self.no_fly_zone_pub.publish(marker_array)

        except Exception as e:
            logger.error(f"Failed to publish no-fly zones: {e}")

    def clear_path(self):
        """Clear the stored path history"""
        self.path_points.clear()

    def spin_once(self, timeout_sec: float = 0.01):
        """Process pending ROS callbacks"""
        if self.enabled and self.node:
            rclpy.spin_once(self.node, timeout_sec=timeout_sec)

    def shutdown(self):
        """Shutdown ROS node and cleanup"""
        if self.enabled and self.node:
            try:
                self.node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception as e:
                logger.warning(f"Error during RViz shutdown: {e}")
        logger.info("RViz publisher shut down")
