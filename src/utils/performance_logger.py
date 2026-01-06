"""
Utility functions for logging, performance monitoring, and data analysis
"""

import time
import json
from typing import Dict, List, Any, Optional
from pathlib import Path
from dataclasses import dataclass, asdict
from datetime import datetime
from loguru import logger

try:
    import matplotlib.pyplot as plt
    import matplotlib.gridspec as gridspec
    from mpl_toolkits.mplot3d import Axes3D

    MATPLOTLIB_AVAILABLE = True
except ImportError:
    MATPLOTLIB_AVAILABLE = False
    logger.warning("Matplotlib not available - plotting features disabled")


@dataclass
class MissionMetrics:
    """Metrics collected during mission execution"""

    mission_name: str
    start_time: float
    end_time: float
    duration: float

    # Distance metrics
    total_distance: float  # meters
    waypoints_count: int
    waypoints_reached: int

    # Battery metrics
    battery_start: float  # percent
    battery_end: float  # percent
    battery_used: float  # percent

    # Performance metrics
    average_speed: float  # m/s
    max_altitude: float  # meters

    # Accuracy metrics
    average_waypoint_error: float  # meters
    max_waypoint_error: float  # meters

    # Safety events
    safety_violations: List[str]
    rtl_triggered: bool

    # Status
    completed_successfully: bool
    failure_reason: str = ""


class PerformanceLogger:
    """
    Logger for tracking and analyzing mission performance.
    """

    def __init__(self, log_dir: str = "logs"):
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)

        self.current_mission: Dict[str, Any] = {}
        self.telemetry_history: List[Dict[str, Any]] = []
        self.waypoint_errors: List[float] = []

    def start_mission(self, mission_name: str, waypoint_count: int):
        """
        Start logging a new mission.

        Args:
            mission_name: Name of the mission
            waypoint_count: Number of waypoints in mission
        """
        self.current_mission = {
            "mission_name": mission_name,
            "start_time": time.time(),
            "waypoint_count": waypoint_count,
            "waypoints_reached": 0,
            "safety_violations": [],
            "rtl_triggered": False,
        }

        self.telemetry_history.clear()
        self.waypoint_errors.clear()

        logger.info(f"Started logging mission: {mission_name}")

    def log_telemetry(self, telemetry_data: Dict[str, Any]):
        """
        Log telemetry data point.

        Args:
            telemetry_data: Telemetry data dictionary
        """
        data_point = {"timestamp": time.time(), **telemetry_data}
        self.telemetry_history.append(data_point)

    def log_waypoint_reached(self, waypoint_index: int, error_distance: float):
        """
        Log waypoint reached event.

        Args:
            waypoint_index: Index of waypoint reached
            error_distance: Distance error in meters
        """
        self.current_mission["waypoints_reached"] += 1
        self.waypoint_errors.append(error_distance)
        logger.info(
            f"Waypoint {waypoint_index} reached " f"(error: {error_distance:.2f}m)"
        )

    def log_safety_violation(self, violation: str):
        """
        Log safety violation event.

        Args:
            violation: Description of violation
        """
        self.current_mission["safety_violations"].append(violation)
        logger.warning(f"Safety violation: {violation}")

    def log_rtl_triggered(self, reason: str):
        """
        Log RTL triggered event.

        Args:
            reason: Reason for RTL
        """
        self.current_mission["rtl_triggered"] = True
        self.current_mission["rtl_reason"] = reason
        logger.warning(f"RTL triggered: {reason}")

    def end_mission(
        self, completed: bool = True, failure_reason: str = ""
    ) -> MissionMetrics:
        """
        End mission logging and generate metrics.

        Args:
            completed: Whether mission completed successfully
            failure_reason: Reason for failure if not completed

        Returns:
            MissionMetrics: Calculated mission metrics
        """
        end_time = time.time()
        duration = end_time - self.current_mission["start_time"]

        # Calculate metrics from telemetry history
        total_distance = self._calculate_total_distance()
        avg_speed = self._calculate_average_speed()
        max_altitude = self._calculate_max_altitude()

        battery_start = (
            self.telemetry_history[0].get("battery_percent", 0)
            if self.telemetry_history
            else 0
        )
        battery_end = (
            self.telemetry_history[-1].get("battery_percent", 0)
            if self.telemetry_history
            else 0
        )
        battery_used = battery_start - battery_end

        # Calculate waypoint accuracy
        avg_error = (
            sum(self.waypoint_errors) / len(self.waypoint_errors)
            if self.waypoint_errors
            else 0
        )
        max_error = max(self.waypoint_errors) if self.waypoint_errors else 0

        metrics = MissionMetrics(
            mission_name=self.current_mission["mission_name"],
            start_time=self.current_mission["start_time"],
            end_time=end_time,
            duration=duration,
            total_distance=total_distance,
            waypoints_count=self.current_mission["waypoint_count"],
            waypoints_reached=self.current_mission["waypoints_reached"],
            battery_start=battery_start,
            battery_end=battery_end,
            battery_used=battery_used,
            average_speed=avg_speed,
            max_altitude=max_altitude,
            average_waypoint_error=avg_error,
            max_waypoint_error=max_error,
            safety_violations=self.current_mission["safety_violations"],
            rtl_triggered=self.current_mission["rtl_triggered"],
            completed_successfully=completed,
            failure_reason=failure_reason,
        )

        # Save metrics to file
        self._save_metrics(metrics)

        logger.info(f"Mission ended: {metrics.mission_name}")
        return metrics

    def _calculate_total_distance(self) -> float:
        """Calculate total distance traveled using Haversine formula"""
        if len(self.telemetry_history) < 2:
            return 0.0

        total_distance = 0.0
        for i in range(1, len(self.telemetry_history)):
            prev = self.telemetry_history[i - 1]
            curr = self.telemetry_history[i]

            # Use Haversine formula for proper GPS distance calculation
            lat1 = prev.get("position_lat", 0)
            lon1 = prev.get("position_lon", 0)
            lat2 = curr.get("position_lat", 0)
            lon2 = curr.get("position_lon", 0)

            horizontal_distance = calculate_distance(lat1, lon1, lat2, lon2)

            # Add vertical component
            dz = curr.get("altitude_relative", 0) - prev.get("altitude_relative", 0)
            distance = (horizontal_distance**2 + dz**2) ** 0.5

            total_distance += distance

        return total_distance

    def _calculate_average_speed(self) -> float:
        """Calculate average ground speed"""
        if not self.telemetry_history:
            return 0.0

        speeds = [t.get("ground_speed", 0) for t in self.telemetry_history]
        return sum(speeds) / len(speeds)

    def _calculate_max_altitude(self) -> float:
        """Calculate maximum altitude reached"""
        if not self.telemetry_history:
            return 0.0

        altitudes = [t.get("altitude_relative", 0) for t in self.telemetry_history]
        return max(altitudes)

    def _save_metrics(self, metrics: MissionMetrics):
        """Save metrics to JSON file"""
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = f"{metrics.mission_name}_{timestamp}.json"
        filepath = self.log_dir / filename

        with open(filepath, "w") as f:
            json.dump(asdict(metrics), f, indent=2)

        logger.info(f"Metrics saved to {filepath}")

        # Generate plots if matplotlib is available
        if MATPLOTLIB_AVAILABLE and self.telemetry_history:
            plot_dir = self.log_dir / "plots"
            plot_dir.mkdir(exist_ok=True)

            plot_prefix = f"{metrics.mission_name}_{timestamp}"
            self.plot_flight_path_2d(plot_dir / f"{plot_prefix}_path2d.png")
            self.plot_flight_path_3d(plot_dir / f"{plot_prefix}_path3d.png")
            self.plot_telemetry_overview(plot_dir / f"{plot_prefix}_telemetry.png")
            self.plot_performance_dashboard(
                plot_dir / f"{plot_prefix}_dashboard.png", metrics
            )
            logger.info(f"Plots saved to {plot_dir}")

    def generate_report(self, metrics: MissionMetrics) -> str:
        """
        Generate a human-readable performance report.

        Args:
            metrics: Mission metrics

        Returns:
            str: Formatted report
        """
        report = f"""
{'='*60}
MISSION PERFORMANCE REPORT
{'='*60}

Mission: {metrics.mission_name}
Status: {'✓ COMPLETED' if metrics.completed_successfully else '✗ FAILED'}
{f'Failure Reason: {metrics.failure_reason}' if metrics.failure_reason else ''}

TIME METRICS:
  Duration: {metrics.duration:.1f}s ({metrics.duration/60:.1f} minutes)
  Start: {datetime.fromtimestamp(metrics.start_time).strftime('%Y-%m-%d %H:%M:%S')}
  End: {datetime.fromtimestamp(metrics.end_time).strftime('%Y-%m-%d %H:%M:%S')}

NAVIGATION METRICS:
  Total Distance: {metrics.total_distance:.1f}m
  Waypoints: {metrics.waypoints_reached}/{metrics.waypoints_count}
  Average Speed: {metrics.average_speed:.1f} m/s
  Max Altitude: {metrics.max_altitude:.1f}m

BATTERY METRICS:
  Start Level: {metrics.battery_start:.1f}%
  End Level: {metrics.battery_end:.1f}%
  Battery Used: {metrics.battery_used:.1f}%
  Efficiency: {metrics.total_distance/metrics.battery_used if metrics.battery_used > 0 else 0:.1f} m/%

ACCURACY METRICS:
  Average Waypoint Error: {metrics.average_waypoint_error:.2f}m
  Max Waypoint Error: {metrics.max_waypoint_error:.2f}m

SAFETY EVENTS:
  Violations: {len(metrics.safety_violations)}
  RTL Triggered: {'Yes' if metrics.rtl_triggered else 'No'}
{chr(10).join(f'  - {v}' for v in metrics.safety_violations) if metrics.safety_violations else ''}

{'='*60}
"""
        return report

    def plot_flight_path_2d(self, save_path: Optional[Path] = None):
        """
        Generate 2D flight path plot.

        Args:
            save_path: Path to save plot (optional)
        """
        if not MATPLOTLIB_AVAILABLE or not self.telemetry_history:
            return

        lats = [t["position_lat"] for t in self.telemetry_history]
        lons = [t["position_lon"] for t in self.telemetry_history]

        plt.figure(figsize=(12, 10))
        plt.plot(lons, lats, "b-", linewidth=2, label="Flight Path", alpha=0.7)
        plt.scatter(
            lons[0],
            lats[0],
            c="green",
            s=200,
            marker="o",
            label="Start",
            zorder=5,
            edgecolors="black",
            linewidths=2,
        )
        plt.scatter(
            lons[-1],
            lats[-1],
            c="red",
            s=200,
            marker="X",
            label="End",
            zorder=5,
            edgecolors="black",
            linewidths=2,
        )

        plt.xlabel("Longitude", fontsize=12)
        plt.ylabel("Latitude", fontsize=12)
        plt.title("Flight Path (2D)", fontsize=14, fontweight="bold")
        plt.legend(fontsize=10)
        plt.grid(True, alpha=0.3)
        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches="tight")
            logger.info(f"2D flight path saved to {save_path}")
        plt.close()

    def plot_flight_path_3d(self, save_path: Optional[Path] = None):
        """
        Generate 3D flight path plot.

        Args:
            save_path: Path to save plot (optional)
        """
        if not MATPLOTLIB_AVAILABLE or not self.telemetry_history:
            return

        lats = [t["position_lat"] for t in self.telemetry_history]
        lons = [t["position_lon"] for t in self.telemetry_history]
        alts = [t.get("altitude_relative", 0) for t in self.telemetry_history]

        fig = plt.figure(figsize=(14, 10))
        ax = fig.add_subplot(111, projection="3d")

        ax.plot(lons, lats, alts, "b-", linewidth=2, label="Flight Path", alpha=0.7)
        ax.scatter(
            lons[0],
            lats[0],
            alts[0],
            c="green",
            s=200,
            marker="o",
            label="Start",
            zorder=5,
            edgecolors="black",
            linewidths=2,
        )
        ax.scatter(
            lons[-1],
            lats[-1],
            alts[-1],
            c="red",
            s=200,
            marker="X",
            label="End",
            zorder=5,
            edgecolors="black",
            linewidths=2,
        )

        ax.set_xlabel("Longitude", fontsize=11)
        ax.set_ylabel("Latitude", fontsize=11)
        ax.set_zlabel("Altitude (m)", fontsize=11)
        ax.set_title("Flight Path (3D)", fontsize=14, fontweight="bold")
        ax.legend(fontsize=10)
        ax.grid(True, alpha=0.3)

        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches="tight")
            logger.info(f"3D flight path saved to {save_path}")
        plt.close()

    def plot_telemetry_overview(self, save_path: Optional[Path] = None):
        """
        Generate comprehensive telemetry overview with multiple subplots.

        Args:
            save_path: Path to save plot (optional)
        """
        if not MATPLOTLIB_AVAILABLE or not self.telemetry_history:
            return

        timestamps = [
            (t["timestamp"] - self.telemetry_history[0]["timestamp"])
            for t in self.telemetry_history
        ]
        battery = [t.get("battery_percent", 0) for t in self.telemetry_history]
        speeds = [t.get("ground_speed", 0) for t in self.telemetry_history]
        altitudes = [t.get("altitude_relative", 0) for t in self.telemetry_history]

        fig, axes = plt.subplots(3, 1, figsize=(14, 10))

        # Battery plot
        axes[0].plot(timestamps, battery, "r-", linewidth=2)
        axes[0].fill_between(timestamps, battery, alpha=0.3, color="red")
        axes[0].set_ylabel("Battery (%)", fontsize=11)
        axes[0].set_title("Battery Level Over Time", fontsize=12, fontweight="bold")
        axes[0].grid(True, alpha=0.3)
        axes[0].set_xlim(left=0)

        # Speed plot
        axes[1].plot(timestamps, speeds, "b-", linewidth=2)
        axes[1].fill_between(timestamps, speeds, alpha=0.3, color="blue")
        axes[1].set_ylabel("Speed (m/s)", fontsize=11)
        axes[1].set_title("Ground Speed Over Time", fontsize=12, fontweight="bold")
        axes[1].grid(True, alpha=0.3)
        axes[1].set_xlim(left=0)

        # Altitude plot
        axes[2].plot(timestamps, altitudes, "g-", linewidth=2)
        axes[2].fill_between(timestamps, altitudes, alpha=0.3, color="green")
        axes[2].set_xlabel("Time (seconds)", fontsize=11)
        axes[2].set_ylabel("Altitude (m)", fontsize=11)
        axes[2].set_title("Altitude Over Time", fontsize=12, fontweight="bold")
        axes[2].grid(True, alpha=0.3)
        axes[2].set_xlim(left=0)

        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches="tight")
            logger.info(f"Telemetry overview saved to {save_path}")
        plt.close()

    def plot_performance_dashboard(
        self, save_path: Optional[Path] = None, metrics: Optional[MissionMetrics] = None
    ):
        """
        Generate comprehensive performance dashboard.

        Args:
            save_path: Path to save plot (optional)
            metrics: Mission metrics for summary
        """
        if not MATPLOTLIB_AVAILABLE or not self.telemetry_history:
            return

        fig = plt.figure(figsize=(16, 10))
        gs = gridspec.GridSpec(3, 3, figure=fig, hspace=0.3, wspace=0.3)

        # 2D Flight path
        ax1 = fig.add_subplot(gs[0:2, 0:2])
        lats = [t["position_lat"] for t in self.telemetry_history]
        lons = [t["position_lon"] for t in self.telemetry_history]
        ax1.plot(lons, lats, "b-", linewidth=2, alpha=0.7)
        ax1.scatter(lons[0], lats[0], c="green", s=150, marker="o", zorder=5)
        ax1.scatter(lons[-1], lats[-1], c="red", s=150, marker="X", zorder=5)
        ax1.set_xlabel("Longitude")
        ax1.set_ylabel("Latitude")
        ax1.set_title("Flight Path", fontweight="bold")
        ax1.grid(True, alpha=0.3)

        # Battery
        ax2 = fig.add_subplot(gs[0, 2])
        timestamps = [
            (t["timestamp"] - self.telemetry_history[0]["timestamp"])
            for t in self.telemetry_history
        ]
        battery = [t.get("battery_percent", 0) for t in self.telemetry_history]
        ax2.plot(timestamps, battery, "r-", linewidth=2)
        ax2.fill_between(timestamps, battery, alpha=0.3, color="red")
        ax2.set_ylabel("Battery (%)")
        ax2.set_title("Battery", fontweight="bold")
        ax2.grid(True, alpha=0.3)

        # Speed
        ax3 = fig.add_subplot(gs[1, 2])
        speeds = [t.get("ground_speed", 0) for t in self.telemetry_history]
        ax3.plot(timestamps, speeds, "b-", linewidth=2)
        ax3.fill_between(timestamps, speeds, alpha=0.3, color="blue")
        ax3.set_ylabel("Speed (m/s)")
        ax3.set_title("Ground Speed", fontweight="bold")
        ax3.grid(True, alpha=0.3)

        # Altitude
        ax4 = fig.add_subplot(gs[2, 0])
        altitudes = [t.get("altitude_relative", 0) for t in self.telemetry_history]
        ax4.plot(timestamps, altitudes, "g-", linewidth=2)
        ax4.fill_between(timestamps, altitudes, alpha=0.3, color="green")
        ax4.set_xlabel("Time (s)")
        ax4.set_ylabel("Altitude (m)")
        ax4.set_title("Altitude", fontweight="bold")
        ax4.grid(True, alpha=0.3)

        # Metrics summary (text)
        ax5 = fig.add_subplot(gs[2, 1:])
        ax5.axis("off")

        if metrics:
            summary_text = f"""
MISSION SUMMARY
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Status: {'✓ COMPLETED' if metrics.completed_successfully else '✗ FAILED'}
Duration: {metrics.duration:.1f}s ({metrics.duration/60:.1f} min)
Distance: {metrics.total_distance:.1f}m
Waypoints: {metrics.waypoints_reached}/{metrics.waypoints_count}

Battery Used: {metrics.battery_used:.1f}%
Avg Speed: {metrics.average_speed:.1f} m/s
Max Altitude: {metrics.max_altitude:.1f}m

Waypoint Error: {metrics.average_waypoint_error:.2f}m (avg)
Efficiency: {metrics.total_distance/metrics.battery_used if metrics.battery_used > 0 else 0:.1f} m/%
"""
            ax5.text(
                0.05,
                0.95,
                summary_text,
                transform=ax5.transAxes,
                fontsize=10,
                verticalalignment="top",
                fontfamily="monospace",
                bbox=dict(boxstyle="round", facecolor="wheat", alpha=0.3),
            )

        fig.suptitle(
            "Mission Performance Dashboard", fontsize=16, fontweight="bold", y=0.98
        )

        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches="tight")
            logger.info(f"Performance dashboard saved to {save_path}")
        plt.close()


def calculate_distance(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """
    Calculate distance between two GPS coordinates (Haversine formula).

    Returns:
        float: Distance in meters
    """
    import math

    R = 6371000  # Earth radius in meters

    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    delta_phi = math.radians(lat2 - lat1)
    delta_lambda = math.radians(lon2 - lon1)

    a = (
        math.sin(delta_phi / 2) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda / 2) ** 2
    )
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    return R * c


def format_duration(seconds: float) -> str:
    """Format duration in human-readable format"""
    if seconds < 60:
        return f"{seconds:.1f}s"
    elif seconds < 3600:
        return f"{seconds/60:.1f}m"
    else:
        return f"{seconds/3600:.1f}h"
