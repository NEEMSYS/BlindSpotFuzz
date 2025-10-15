from logging import Logger
import time
from typing import List, Optional, Set, Tuple
from apollo.CyberBridge import Topics
from apollo.ApolloContainer import ApolloContainer
from hdmap.MapParser import MapParser
from modules.canbus.proto.chassis_pb2 import Chassis
from modules.canbus.proto.chassis_detail_pb2 import ChassisDetail
from modules.common.proto.header_pb2 import Header
from modules.common.proto.geometry_pb2 import Point3D
from modules.localization.proto.localization_pb2 import LocalizationEstimate
from modules.localization.proto.pose_pb2 import Pose
from modules.map.proto.map_pb2 import Map
from modules.planning.proto.planning_pb2 import ADCTrajectory
from modules.routing.proto.routing_pb2 import LaneWaypoint, RoutingRequest
from utils import get_logger
from config import USE_SIM_CONTROL_STANDALONE
from apollo.utils import PositionEstimate, extract_main_decision


class ApolloRunner:
    """
    Class to manage and run an Apollo instance

    :param int nid: an unique ID assigned to this container runner
    :param ApolloContainer ctn: the Apollo container controlled by this runner
    :param PositionEstimate start: the initial location of this Apollo instance
    :param float start_time: the amount of time this Apollo instance waits before starts moving
    :param List[PositionEstimate] waypoints: the expected route this Apollo instance should complete
    """

    logger: Logger
    nid: int
    container: ApolloContainer
    start: PositionEstimate
    start_time: float
    waypoints: List[PositionEstimate]
    routing_started: bool
    stop_time_counter: float
    localization: Optional[LocalizationEstimate]
    planning: Optional[ADCTrajectory]
    __min_distance: Optional[float]
    __decisions: Set[Tuple]
    __coords: List[Tuple]
    __beta: Optional[float]
    __prev_beta: Optional[float]
    __scd: Optional[float]
    __ec: Optional[float]
    __coverage: Set[Tuple]

    def __init__(self,
                 nid: int,
                 ctn: ApolloContainer,
                 start: PositionEstimate,
                 start_time: float,
                 waypoints: List[PositionEstimate]
                 ) -> None:
        """
        Constructor
        """
        self.logger = get_logger(f'ApolloRunner[{ctn.container_name}]')
        self.nid = nid
        self.container = ctn
        self.start = start
        self.start_time = start_time
        self.waypoints = waypoints

    def set_blindspot_angle(self, beta: float):
        """
        Updates the blindspot angle beta between this instance and another object if the 
        argument passed in is greater than the current beta and computes scd & ec

        :param float beta: the blindspot angle between this instance and occluded object.
        """
        if self.__beta is None:
            self.__beta = beta
            self.__prev_beta = beta
            self.__scd = 0
            self.__ec = beta
        else:
            self.__scd = max(abs(beta - self.__prev_beta), self.__scd)
            self.__prev_beta = beta
            self.__ec += beta
            if beta > self.__beta:
                self.__beta = beta

    def set_min_distance(self, d: float):
        """
        Updates the minimum distance between this distance and another object if the 
        argument passed in is smaller than the current min distance

        :param float d: the distance between this instance and another object.
        """
        if self.__min_distance is None:
            self.__min_distance = d
        elif d < self.__min_distance:
            self.__min_distance = d

    def update_coverage(self, coverage: Set[Tuple]):
        """
        Updates the coverage of this instance with the new coverage passed in

        :param Set[Tuple]
        coverage: the new coverage of this instance
        """
        self.__coverage.update(coverage)

    def register_publishers(self):
        """
        Register publishers for the cyberRT communication
        """
        for c in [Topics.Localization, Topics.Obstacles, Topics.TrafficLight, Topics.RoutingRequest]:
            self.container.bridge.add_publisher(c)

    def register_subscribers(self):
        """
        Register subscribers for the cyberRT communication
        """
        def lcb(data):
            """
            Callback function when localization message is received
            """
            self.localization = data
            self.__coords.append((data.pose.position.x, data.pose.position.y))

        def pcb(data):
            """
            Callback function when planning message is received
            """
            self.planning = data
            decisions = extract_main_decision(data)
            self.__decisions.update(decisions)

        self.container.bridge.add_subscriber(Topics.Localization, lcb)
        self.container.bridge.add_subscriber(Topics.Planning, pcb)

    def initialize(self):
        '''
        Resets and initializes all necessary modules of Apollo
        '''
        self.logger.debug(
            f'Initializing container {self.container.container_name}')

        # initialize container
        self.container.reset()
        self.register_publishers()
        self.send_initial_localization()
        if not USE_SIM_CONTROL_STANDALONE:
            self.container.dreamview.start_sim_control()

        # initialize class variables
        self.routing_started = False
        self.__min_distance = None
        self.__beta = None
        self.__prev_beta = None
        self.__scd = None
        self.__ec = None
        self.__coverage = set()
        self.__decisions = set()
        self.__coords = list()
        self.planning = None
        self.localization = None
        self.register_subscribers()

        self.container.bridge.spin()

        self.logger.debug(
            f'Initialized container {self.container.container_name}')

    def should_send_routing(self, t: float) -> bool:
        """
        Check if a routing request should be send to the Apollo instance

        :param float t: the amount of time since the start of the simulation

        :returns: True if should send, False otherwise
        :rtype: bool
        """
        return t >= self.start_time and not self.routing_started

    def send_initial_localization(self):
        """
        Send the instance's initial location to cyberRT
        """
        self.logger.debug('Sending initial localization')
        ma = MapParser.get_instance()
        coord, heading = ma.get_coordinate_and_heading(
            self.start.lane_id, self.start.s)

        loc = LocalizationEstimate(
            header=Header(
                timestamp_sec=time.time(),
                module_name="MAGGIE",
                sequence_num=0
            ),
            pose=Pose(
                position=coord,
                heading=heading,
                linear_velocity=Point3D(x=0, y=0, z=0)
            )
        )
        # Publish 4 messages to the localization channel so 
        # SimControl can pick these messages up.
        for i in range(4):
            loc.header.sequence_num = i
            self.container.bridge.publish(
                Topics.Localization, loc.SerializeToString())
            time.sleep(0.5)

    def send_routing(self):
        """
        Send the instance's routing request to cyberRT
        """
        self.logger.debug(
            f'Sending routing request to {self.container.container_name}')
        self.routing_started = True
        ma = MapParser.get_instance()
        coord, heading = ma.get_coordinate_and_heading(
            self.start.lane_id, self.start.s)

        rr = RoutingRequest(
            header=Header(
                timestamp_sec=time.time(),
                module_name="MAGGIE",
                sequence_num=0
            ),
            waypoint=[
                LaneWaypoint(
                    pose=coord,
                    heading=heading
                )
            ] + [
                LaneWaypoint(
                    id=x.lane_id,
                    s=x.s,
                ) for x in self.waypoints
            ]
        )

        self.container.bridge.publish(
            Topics.RoutingRequest, rr.SerializeToString()
        )

    def stop(self, stop_reason: str):
        """
        Stop the modules in the container

        :param str stop_reason: a debug message indicating why the instance is stopped
        """
        self.logger.debug('Stopping container')
        self.container.stop_all()
        self.logger.debug(f"STOPPED [{stop_reason}]")

    def get_min_distance(self) -> float:
        """
        Get the minimum distance this instance ever reached w.r.t. another
        object. e.g., 0 if a collision occurred

        :returns: the minimum distance between this Apollo instance and another object
        :rtype: float
        """
        if not self.__min_distance:
            return 10000
        return self.__min_distance

    def get_decisions(self) -> Set[Tuple]:
        """
        Get the decisions made by the Apollo instance

        :returns: list of decisions made
        :rtype: Set[Tuple]
        """
        return self.__decisions

    def get_trajectory(self) -> List[Tuple]:
        """
        Get the points traversed by this Apollo instance

        :returns: list of coordinates traversed by this Apollo instance
        :rtype: List[Tuple[float, float]]
        """
        return self.__coords

    def get_blindspot_angle(self) -> float:
        """
        Get the blind spot angle beta

        :returns: the blindspot angle beta between this Apollo instance and another object
        :rtype: float
        """
        if not self.__beta:
            return 0
        return self.__beta
    
    def get_scd(self) -> float:
        """
        Get the scenario change detection value (scd)

        :returns: the maximum suddden change of occlusion scd of this Apollo instance
        :rtype: float
        """
        if not self.__scd:
            return 0
        return self.__scd
    
    def get_ec(self) -> float:
        """
        Get the evolutionary coverage value (ec)

        :returns: the evolutionary coverage ec of this Apollo instance
        :rtype: float
        """
        if not self.__ec:
            return 0
        return self.__ec
    
    def get_coverage(self) -> Set[Tuple]:
        """
        Get the coverage of this instance

        :returns: the total unique coverage of this instance
        :rtype: Set[Tuple]
        """
        return self.__coverage

    def send_change_lane_cmd(self, turn):
        
        # Create a Chassis message to send control commands
        chassis_cmd = Chassis()
        # Set the desired lane
        chassis_detail = ChassisDetail()
        if turn == 1:
            #throttle
            chassis_cmd.steering_percentage = 1  
            # lane = chassis_detail.LANE_LEFT
        elif turn == 2:
            chassis_cmd.steering_percentage = 0.5 
            # lane = chassis_detail.LANE_RIGHT
        else:
            return
        
        # chassis_cmd.header = Header(
        #     timestamp_sec = time.time(),
        #     module_name = "SimControl",
        #     sequence_num = 0
        #     )

        # chassis_detail.set_lane_turn(lane)
        # chassis_cmd.mutable_detail().CopyFrom(chassis_detail)
        self.container.bridge.publish(
            Topics.Chassis, chassis_cmd.SerializeToString()
        )