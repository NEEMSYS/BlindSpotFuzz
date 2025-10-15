import time
from typing import List
from logging import Logger
from threading import Thread
from apollo.coverage import compute_occlusion_coverage
from modules.common.proto.header_pb2 import Header
from modules.perception.proto.perception_obstacle_pb2 import PerceptionObstacles
from apollo.utils import localization_to_obstacle, obstacle_to_polygon
from apollo.CyberBridge import Channel, Topics
from framework.scenario.PedestrianManager import PedestrianManager
from utils import get_logger
from config import PERCEPTION_FREQUENCY
from apollo.ApolloRunner import ApolloRunner

from apollo.blindspot import compute_blindspot_angle, get_occluded_vehicle_id, is_within_sensor_range


class MessageBroker:
    """
    Class to represent MessageBroker, it tracks location of each ADS instance and broadcasts
    perception message to all ADS instances

    :param List[ApolloRunner] runners: list of runners each controlling an ADS instance
    """

    runners: List[ApolloRunner]
    spinning: bool
    logger: Logger
    t: Thread

    def __init__(self, runners: List[ApolloRunner]) -> None:
        """
        Constructor
        """
        self.runners = runners
        self.spinning = False
        self.logger = get_logger('MessageBroker')

    def broadcast(self, channel: Channel, data: bytes):
        """
        Sends data to specified channel of every instance

        :param Channel channel: cyberRT channel to send data to
        :param bytes data: data to be sent
        """
        for runner in self.runners:
            runner.container.bridge.publish(channel, data)

    def runner_broadcast(self, channel: Channel, data: bytes, id: int):
        """
        Sends data to specified channel of every instance

        :param Channel channel: cyberRT channel to send data to
        :param bytes data: data to be sent
        param int id: AD's ID that broadcast
        """
        for runner in self.runners:
            if runner.nid == id:
                runner.container.bridge.publish(channel, data)
                break

    def _spin(self):
        """
        Helper function to start forwarding localization
        """
        header_sequence_num = 0
        curr_time = 0.0
        global_covered_cells = set()
        while self.spinning:
            # retrieve localization of running instances
            locations = dict()
            for runner in self.runners:
                loc = runner.localization
                if loc and loc.header.module_name == 'SimControl':
                    locations[runner.nid] = runner.localization

            # convert localization into obstacles
            obs = dict()
            obs_poly = dict()
            for k in locations:
                obs[k] = localization_to_obstacle(k, locations[k])
                obs_poly[k] = obstacle_to_polygon(obs[k])

            # pedestrian obstacles
            pm = PedestrianManager.get_instance()
            pds = pm.get_pedestrians(curr_time)

            for runner in self.runners:
                blindspot_angle = 0
                if runner.nid not in locations:
                    continue
                ego_position = locations[runner.nid].pose.position
                ego_heading = locations[runner.nid].pose.heading
                ego_orientation = locations[runner.nid].pose.orientation
                # Get leading vehicles ID and position (ID is used to get the hidden vehicle if there is blindspot)
                leading_vehicles_info = {k: locations[k].pose.position for k in locations if k != runner.nid}
                relative_positions = {k: (npc_position.x - ego_position.x, npc_position.y - ego_position.y) 
                                      for k, npc_position in leading_vehicles_info.items()}
                # Check if atleast two leading vehicle are within the sensor range
                r_positions = {k: relative_position for k, relative_position in relative_positions.items() 
                               if is_within_sensor_range(relative_position)}
                if len(r_positions.keys()) >= 2:
                    # Compute blindspot angle between ego vehicle's orientation and relative position of leading vehicles
                    blindspot_angle = compute_blindspot_angle(ego_orientation, r_positions.values())

                if blindspot_angle > 0:
                    # update blindspot angle
                    runner.set_blindspot_angle(blindspot_angle)
                    hidden_vehicle_id = get_occluded_vehicle_id(r_positions)
                    occluded_object = obs_poly[hidden_vehicle_id]

                    newly_covered = compute_occlusion_coverage(ego_position, ego_heading, occluded_object)
                    runner.update_coverage(newly_covered)
                    
                    # global_covered_cells.update(newly_covered)
                    # print(f"New coverage: {len(newly_covered)}, Total unique coverage: {len(global_covered_cells)}\n")

                    # publish only visible obstacle instances
                    header = Header(
                                timestamp_sec=time.time(),
                                module_name='MAGGIE',
                                sequence_num=header_sequence_num
                                )
                    bag = PerceptionObstacles(
                        header=header,
                        perception_obstacle=[obs[x] for x in obs 
                                             if x not in [hidden_vehicle_id, runner.nid]] + pds,
                    )
                    runner.container.bridge.publish(Topics.Obstacles, bag.SerializeToString())
                else:
                    # publish obstacle to all running instances
                    header = Header(
                        timestamp_sec=time.time(),
                        module_name='MAGGIE',
                        sequence_num=header_sequence_num
                    )
                    bag = PerceptionObstacles(
                        header=header,
                        perception_obstacle=[obs[x]
                                for x in obs if x != runner.nid] + pds,
                    )
                    runner.container.bridge.publish(Topics.Obstacles, bag.SerializeToString())

            # update closest distance
            for runner in self.runners:
                if runner.nid not in obs_poly:
                    continue
                _adc = obs_poly[runner.nid]
                _obs = [obs_poly[x] for x in obs_poly if x != runner.nid]
                for o in _obs:
                    runner.set_min_distance(_adc.distance(o))

            header_sequence_num += 1
            time.sleep(1/PERCEPTION_FREQUENCY)
            curr_time += 1/PERCEPTION_FREQUENCY

    def spin(self):
        """
        Starts to forward localization
        """
        self.logger.debug('Starting to spin')
        if self.spinning:
            return
        self.t = Thread(target=self._spin)
        self.spinning = True
        self.t.start()

    def stop(self):
        """
        Stops forwarding localization
        """
        self.logger.debug('Stopping')
        if not self.spinning:
            return
        self.spinning = False
        self.t.join()
