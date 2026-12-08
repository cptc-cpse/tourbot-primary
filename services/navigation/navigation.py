import logging
from threading import Event, Lock
import math
import time
from communication.message import Message
from communication.mqtt_client import Client
from configuration import get_config_value
from services.hmi.hmi_interface import HMIInterface
from services.plc.plc_motor_client import PLCMotorClient

'''

This module provides the system with methods that make 
decisions on how the Tourbot should navigate in its space,
and it will then send specified movement commands to the plc interface.

'''
logger = logging.getLogger(__name__)

class NavigationService:
    def __init__(
        self, 
        hmi_interface: HMIInterface, 
        plc_motor_client: PLCMotorClient,
        mqtt_client: Client,
    ):

        # Needed to access hmi.latest_command
        self.hmi = hmi_interface
        # Needed to send movement commands to the Tourbot
        self.plc = plc_motor_client
        # Idle, Manual, or Autonomous
        self.navigation_state = "idle"
        # Once true, the tourbot stops permanently.
        self.obstacle_detected = False
        # The last command sent to the PLC interface
        self.last_sent_command = None
        self._last_obstacle_log_state = False

        self._map_lock = Lock()
        self._latest_map = None
        mqtt_client.subscribe(
            get_config_value("map_topic"),
            self._on_map_message
        )

    def start(self):
        # Start navigation service
        logger.info("Navigation service started. Current state: %s", self.navigation_state)

        self.detect_obstacle()
        
        # Our tracer bullet calls for the Tourbot to move forward until an object
        # is detected, hence this flag.
        while self.obstacle_detected == False:
            if self.detect_obstacle():
                break
            self.process_hmi_input()
            time.sleep(0.05)

    def stop(self):
        # Send command and check that it was received
        while not self.plc.stop():
            logger.error("Failed to send STOP command to PLC")
            time.sleep(0.5)
        
        self.navigation_state = "idle"
        self.last_sent_command = "STOP"
        logger.info("Navigation state updated to: %s", self.navigation_state)

    def navigate(self):
            if self.navigation_state == "autonomous":
                logger.info("Entering autonomous navigation mode.")
                self.autonomous_navigation()
            elif self.navigation_state == "manual":
                logger.info("Entering manual navigation mode.")
                self.manual_navigation()
    
    def process_hmi_input(self):
        latest_command = self.hmi.latest_command
        if latest_command == self.last_sent_command:
            pass
        elif latest_command in {
                    "TAKE_CONTROL", 
                    "RELEASE_CONTROL", 
                    "START_AUTONOMOUS", 
                    "END_AUTONOMOUS"
                }:
            self.update_navigation_state(latest_command)
        else:
            self.navigate()

    # Check the latest hmi command and update the navigation state accordingly
    def update_navigation_state(self, message):  

        # Enter manual mode
        if self.hmi.latest_command == "TAKE_CONTROL" and self.navigation_state != "manual":   
            # Send command and check that it was received
            if not self.plc.send_command(self.hmi.latest_command):
                logger.error("Failed to send %s command to PLC", self.hmi.latest_command)
            else:
                self.navigation_state = "manual"
                logger.info("Navigation state updated to: %s", self.navigation_state)

        # Exit manual mode
        elif self.hmi.latest_command == "RELEASE_CONTROL" and self.navigation_state != "idle":        
            self.stop()

        # Enter autonomous mode
        elif self.hmi.latest_command == "START_AUTONOMOUS":
            if self.navigation_state != "idle":
                self.hmi.publish_response("Tourbot needs to be idle to enter autonomous mode")
            else:
                self.navigation_state = "autonomous"
                logger.info("Navigation state updated to: %s", self.navigation_state)

        # Exit autonomous mode
        elif self.hmi.latest_command == "END_AUTONOMOUS" and self.navigation_state == "autonomous":
            if self.navigation_state != "autonomous":
                self.hmi.publish_response("Tourbot needs to be in autonomous mode to exit it")
            else:    
                self.stop()
    
    def _on_map_message(self, message: Message) -> None:
        payload = message.payload
        if not isinstance(payload, dict):
            return

        grid = payload.get("map")
        if not isinstance(grid, list) or not grid:
            return

        with self._map_lock:
            self._latest_map = payload

    def get_latest_map(self) -> dict | None:
        with self._map_lock:
            return self._latest_map

    # Check cells along the tourbot's forward edge through the configured detection range,
    # and returns true if any checked cell contains an obstacle.
    def detect_obstacle(self) -> bool:
        latest_map = self.get_latest_map()
        if latest_map is None:
            if self._last_obstacle_log_state:
                logger.info("Obstacle log state cleared because no map snapshot is available")
                self._last_obstacle_log_state = False
            return False

        grid = latest_map.get("map")
        pose = latest_map.get("pose")
        forward_edge = latest_map.get("tourbot_forward_edge")
        if (
            not isinstance(grid, list)
            or not grid
            or not isinstance(grid[0], list)
            or not isinstance(pose, dict)
            or not isinstance(forward_edge, list)
            or not forward_edge
        ):
            return False

        heading = pose.get("orientation")
        if (
            not isinstance(heading, (int, float))
            or isinstance(heading, bool)
            or not math.isfinite(heading)
        ):
            return False

        edge_cells = []
        for cell in forward_edge:
            if not isinstance(cell, dict):
                return False
            column = cell.get("x")
            row = cell.get("y")
            if (
                isinstance(column, bool)
                or not isinstance(column, int)
                or isinstance(row, bool)
                or not isinstance(row, int)
            ):
                return False
            edge_cells.append((column, row))

        detection_range = float(get_config_value("obstacle_detection_range_m"))
        resolution = get_config_value("map_resolution_m")
        if (
            isinstance(resolution, bool)
            or not isinstance(resolution, (int, float))
            or not math.isfinite(resolution)
            or resolution <= 0
        ):
            return False

        cells_ahead = max(1, round(detection_range / resolution))
        heading_radians = math.radians(heading)
        for distance in range(cells_ahead + 1):
            column_offset = round(distance * math.sin(heading_radians))
            # Map rows increase south while columns increase east.
            row_offset = round(-distance * math.cos(heading_radians))
            for edge_column, edge_row in edge_cells:
                target_row = edge_row + row_offset
                target_column = edge_column + column_offset
                if (
                    0 <= target_row < len(grid)
                    and 0 <= target_column < len(grid[target_row])
                    and grid[target_row][target_column] not in (0, 1)
                ):
                    if not self._last_obstacle_log_state:
                        logger.warning(
                            "Obstacle detected ahead at map cell (%d,%d), heading=%.1f°, range=%.2fm",
                            target_column,
                            target_row,
                            heading,
                            detection_range,
                        )
                        self._last_obstacle_log_state = True
                    return True

        if self._last_obstacle_log_state:
            logger.info("Forward obstacle path is clear")
            self._last_obstacle_log_state = False
        return False

    def manual_navigation(self):

        if (self.obstacle_detected == False and 
            self.hmi.latest_command != self.last_sent_command
        ):
            # Send command and check that it was received
            if self.plc.send_command(self.hmi.latest_command) == True:
                self.last_sent_command = self.hmi.latest_command
            else:
                logger.error("Failed to send PLC command %r", self.hmi.latest_command)    

    def autonomous_navigation(self):
        # Wait for checkpoint selection from the HMI interface.

        # If a checkpoint is selected, route a path to the checkpoint.

        # If a moving object is in the Tourbot's path, stop and wait for 
        # the object to clear the path.

        # If a stationary object is in the Tourbot's path, reroute to 
        # avoid the object.

        # When the Tourbot reaches the checkpoint perform reached checkpoint 
        # routine.
         
        # While their are still unvisited checkpoints, wait for next checkpoint 
        # selection from the HMI interface.

        # If all checkpoints have been visited, return to the starting point and
        # perform completed route routine.

        # Test code

        # Tourbot drives forward until an obstacle is detected,
        # then it stops.

        if self.last_sent_command != "START":
            self.plc.send_command("START")

        while not self.detect_obstacle():
            time.sleep(0.05)

        self.stop()
