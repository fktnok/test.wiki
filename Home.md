#!/usr/bin/env python
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.

"""
Parking cut in scenario synchronizes a vehicle that is parked at a side lane
to cut in in front of the ego vehicle, forcing it to break
"""

from __future__ import print_function

import py_trees
import carla

from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import (ActorDestroy,
                                                                      BasicAgentBehavior)
from srunner.scenariomanager.scenarioatomics.atomic_criteria import CollisionTest
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import (InTriggerDistanceToLocation,
                                                                               InTimeToArrivalToLocation,
                                                                               DriveDistance)
from srunner.scenarios.basic_scenario import BasicScenario
from srunner.tools.background_manager import LeaveSpaceInFront, ChangeRoadBehavior


class ParkingCutIn(BasicScenario):

    """
    Parking cut in scenario synchronizes a vehicle that is parked at a side lane
    to cut in in front of the ego vehicle, forcing it to break
    """
    def __init__(self, world, ego_vehicles, config, randomize=False, debug_mode=False, criteria_enable=True, timeout=60):
        """
        Setup all relevant parameters and create scenario
        """
        self._wmap = CarlaDataProvider.get_map()
        
        if 'location' in config.other_parameters:
            self._trigger_location = carla.Location(
                x=config.other_parameters['location']['x'],
                y=config.other_parameters['location']['y'],
                z=config.other_parameters['location']['z'])
        else:
            self._trigger_location = config.trigger_points[0].location

        self._reference_waypoint = self._wmap.get_waypoint(self._trigger_location)

        self._cut_in_distance = 35
        self._blocker_distance = 28

        self._adversary_speed = 13.0  # Speed of the adversary [m/s]
        self._reaction_time = 2.35  # Time the agent has to react to avoid the collision [s]
        self._min_trigger_dist = 10.0  # Min distance to the collision location that triggers the adversary [m]
        self._end_distance = 30
        self._extra_space = 20

        self._bp_attributes = {'base_type': 'car', 'generation': 2, 'special_type': ''}

        self.timeout = timeout

        super().__init__("ParkingCutIn",
                        ego_vehicles,
                        config,
                        world,
                        debug_mode,
                        criteria_enable=criteria_enable)

    def _initialize_actors(self, config):
        """
        Custom initialization
        """
        # 駐車する位置を設定
        if 'location' in config.other_parameters:
            parking_location = carla.Location(
                x=config.other_parameters['location']['x'],
                y=config.other_parameters['location']['y'],
                z=config.other_parameters['location']['z'])
            parking_rotation = carla.Rotation(yaw=config.other_parameters['location']['yaw'])
        else:
            raise ValueError("Location for parking vehicle must be provided in config")

        # Blocker vehicleのスポーン
        blocker_location = parking_location + carla.Location(x=-self._blocker_distance)
        self._blocker_actor = CarlaDataProvider.request_new_actor(
            'vehicle.*', carla.Transform(blocker_location, parking_rotation), 'scenario no lights', attribute_filter=self._bp_attributes)
        if not self._blocker_actor:
            raise ValueError("Couldn't spawn the blocker actor")
        self._blocker_actor.apply_control(carla.VehicleControl(hand_brake=True))
        self.other_actors.append(self._blocker_actor)

        # 駐車車両のスポーン
        self._parked_actor = CarlaDataProvider.request_new_actor(
            'vehicle.*', carla.Transform(parking_location, parking_rotation), 'scenario', attribute_filter=self._bp_attributes)
        if not self._parked_actor:
            raise ValueError("Couldn't spawn the parked actor")
        self.other_actors.append(self._parked_actor)

        # 車両を任意の位置に移動
        self._parked_actor.set_location(parking_location)

    def _create_behavior(self):
        """
        After invoking this scenario, a parked vehicle will wait for the ego to
        be close-by, merging into its lane, forcing it to break.
        """
        sequence = py_trees.composites.Sequence(name="ParkingCutIn")
        if self.route_mode:
            sequence.add_child(LeaveSpaceInFront(self._cut_in_distance + 10))

        collision_location = self._reference_waypoint.transform.location

        # Wait until ego is close to the adversary
        trigger_adversary = py_trees.composites.Parallel(
            policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE, name="TriggerAdversaryStart")
        trigger_adversary.add_child(InTimeToArrivalToLocation(
            self.ego_vehicles[0], self._reaction_time, collision_location))
        trigger_adversary.add_child(InTriggerDistanceToLocation(
            self.ego_vehicles[0], collision_location, self._min_trigger_dist))
        sequence.add_child(trigger_adversary)

        if self.route_mode:
            sequence.add_child(ChangeRoadBehavior(extra_space=self._extra_space))

        # Move the adversary
        cut_in = py_trees.composites.Parallel(
            policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE, name="Cut in behavior")
        cut_in.add_child(BasicAgentBehavior(self._parked_actor, opt_dict={'ignore_traffic_lights': True}))
        cut_in.add_child(DriveDistance(self._parked_actor, self._end_distance))
        sequence.add_child(cut_in)

        # Remove everything
        sequence.add_child(ActorDestroy(self._blocker_actor, name="DestroyBlocker"))
        sequence.add_child(ActorDestroy(self._parked_actor, name="DestroyAdversary"))

        if self.route_mode:
            sequence.add_child(ChangeRoadBehavior(extra_space=0))

        return sequence

<scenario name="ParkingCutIn_1" type="ParkingCutIn">
    <!-- 駐車車両が割り込む距離 -->
    <cut_in_distance value="35" />
    
    <!-- ブロッカー車両の距離 -->
    <blocker_distance value="28" />
    
    <!-- 割り込む車両の速度 -->
    <adversary_speed value="13.0" />
    
    <!-- 自車両が反応するまでの時間 -->
    <reaction_time value="2.35" />
    
    <!-- 割り込みがトリガーされるまでの最小距離 -->
    <min_trigger_dist value="10.0" />
    
    <!-- 割り込み後の終了距離 -->
    <end_distance value="30" />
    
    <!-- 追加のスペース（オプション） -->
    <extra_space value="20" />

    <!-- 駐車車両の初期位置 -->
    <location x="3572.6" y="880.6" z="177.5" yaw="180.3" />
</scenario>
