from __future__ import print_function

import py_trees
import carla

from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import (ActorDestroy, BasicAgentBehavior)
from srunner.scenariomanager.scenarioatomics.atomic_criteria import CollisionTest
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import (InTriggerDistanceToLocation, InTimeToArrivalToLocation, DriveDistance)
from srunner.scenarios.basic_scenario import BasicScenario
from srunner.tools.background_manager import LeaveSpaceInFront, ChangeRoadBehavior

class ParkingCutIn(BasicScenario):
    """
    任意の位置に駐車している車が自車両の前に割り込んでくるシーン
    """

    def __init__(self, world, ego_vehicles, config, randomize=False, debug_mode=False, criteria_enable=True, timeout=60):
        """
        シナリオの初期化
        """
        self._wmap = CarlaDataProvider.get_map()

        # トリガーポイントの設定
        if hasattr(config, 'other_parameters') and 'location' in config.other_parameters:
            location_data = config.other_parameters['location']
            self._trigger_location = carla.Location(
                x=float(location_data.get('x', 0.0)),
                y=float(location_data.get('y', 0.0)),
                z=float(location_data.get('z', 0.0)))
        else:
            self._trigger_location = config.trigger_points[0].location

        self._cut_in_distance = 35
        self._blocker_distance = 28

        self._adversary_speed = 13.0  # Adversary vehicle speed [m/s]
        self._reaction_time = 2.35  # Time to react [s]
        self._min_trigger_dist = 10.0  # Min distance to trigger adversary [m]
        self._end_distance = 30
        self._extra_space = 20

        self._bp_attributes = {'base_type': 'car', 'generation': 2, 'special_type': ''}

        self.timeout = timeout

        if 'direction' in config.other_parameters:
            self._direction = config.other_parameters['direction']['value']
        else:
            self._direction = "right"

        super().__init__("ParkingCutIn", ego_vehicles, config, world, debug_mode, criteria_enable=criteria_enable)

    def _initialize_actors(self, config):
        """
        カスタム初期化
        """
        # ブロッカービークルのスポーン
        blocker_wps = self._wmap.get_waypoint(self._trigger_location).next(self._blocker_distance)
        if not blocker_wps:
            raise ValueError("Couldn't find a proper position for the cut-in vehicle")
        self._blocker_wp = blocker_wps[0]

        parking_wp = self._blocker_wp  # サイドレーンではなく任意の位置に配置

        self.parking_slots.append(parking_wp.transform.location)

        self._blocker_actor = CarlaDataProvider.request_new_actor(
            'vehicle.*', parking_wp.transform, 'scenario no lights', attribute_filter={'base_type': 'car', 'generation': 2})
        if not self._blocker_actor:
            raise ValueError("Couldn't spawn the parked actor")
        self._blocker_actor.apply_control(carla.VehicleControl(hand_brake=True))
        self.other_actors.append(self._blocker_actor)

        side_location = self._get_displaced_location(self._blocker_actor, parking_wp)
        self._blocker_actor.set_location(side_location)

        collision_wps = self._wmap.get_waypoint(self._trigger_location).next(self._cut_in_distance)
        if not collision_wps:
            raise ValueError("Couldn't find a proper position for the cut-in vehicle")
        self._collision_wp = collision_wps[0]

        # 駐車位置の設定
        parking_wp = self._collision_wp

        self.parking_slots.append(parking_wp.transform.location)

        self._parked_actor = CarlaDataProvider.request_new_actor(
            'vehicle.*', parking_wp.transform, 'scenario', attribute_filter=self._bp_attributes)
        if not self._parked_actor:
            raise ValueError("Couldn't spawn the parked actor")
        self.other_actors.append(self._parked_actor)

        side_location = self._get_displaced_location(self._parked_actor, parking_wp)
        self._parked_actor.set_location(side_location)

    def _get_displaced_location(self, actor, wp):
        """
        車両をレーンの端に配置する
        """
        displacement = (wp.lane_width - actor.bounding_box.extent.y) / 4
        displacement_vector = wp.transform.get_right_vector()
        if self._direction == 'left':
            displacement_vector *= -1

        new_location = wp.transform.location + carla.Location(
            x=displacement * displacement_vector.x,
            y=displacement * displacement_vector.y,
            z=displacement * displacement_vector.z)
        new_location.z += 0.05  # 地面との衝突を避ける
        return new_location

    def _create_behavior(self):
        """
        シナリオの振る舞いを作成
        """
        sequence = py_trees.composites.Sequence(name="ParkingCutIn")

        collision_location = self._collision_wp.transform.location

        # 自車両が接近したときにアドバーサリービークルをトリガー
        trigger_adversary = py_trees.composites.Parallel(
            policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE, name="TriggerAdversaryStart")
        trigger_adversary.add_child(InTimeToArrivalToLocation(
            self.ego_vehicles[0], self._reaction_time, collision_location))
        trigger_adversary.add_child(InTriggerDistanceToLocation(
            self.ego_vehicles[0], collision_location, self._min_trigger_dist))
        sequence.add_child(trigger_adversary)

        if self.route_mode:
            sequence.add_child(ChangeRoadBehavior(extra_space=self._extra_space))

        # アドバーサリーを移動
        cut_in = py_trees.composites.Parallel(
            policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE, name="Cut in behavior")
        cut_in.add_child(BasicAgentBehavior(self.other_actors[1], opt_dict={'ignore_traffic_lights': True}))
        cut_in.add_child(DriveDistance(self.other_actors[1], self._end_distance))
        sequence.add_child(cut_in)

        # すべての車両を削除
        sequence.add_child(ActorDestroy(self.other_actors[0], name="DestroyAdversary"))
        sequence.add_child(ActorDestroy(self.other_actors[1], name="DestroyBlocker"))

        if self.route_mode:
            sequence.add_child(ChangeRoadBehavior(extra_space=0))

        return sequence

    def _create_test_criteria(self):
        """
        テスト基準のリストを作成
        """
        if self.route_mode:
            return []
        return [CollisionTest(self.ego_vehicles[0])]

    def __del__(self):
        """
        削除時にすべてのアクターを削除
        """
        self.remove_all_actors()

def _initialize_actors(self, config):
    """
    カスタム初期化
    """
    # ブロッカービークルのスポーン
    blocker_wps = self._wmap.get_waypoint(self._trigger_location).next(self._blocker_distance)
    if not blocker_wps:
        raise ValueError("Couldn't find a proper position for the cut-in vehicle")
    self._blocker_wp = blocker_wps[0]

    # 任意の位置に駐車するため、サイドレーンは不要
    parking_wp = self._blocker_wp

    self.parking_slots.append(parking_wp.transform.location)

    self._blocker_actor = CarlaDataProvider.request_new_actor(
        'vehicle.*', parking_wp.transform, 'scenario no lights', attribute_filter={'base_type': 'car', 'generation': 2})
    if not self._blocker_actor:
        raise ValueError("Couldn't spawn the parked actor")
    self._blocker_actor.apply_control(carla.VehicleControl(hand_brake=True))
    self.other_actors.append(self._blocker_actor)

    # 車両を指定した位置に直接配置
    self._blocker_actor.set_location(parking_wp.transform.location)

    collision_wps = self._wmap.get_waypoint(self._trigger_location).next(self._cut_in_distance)
    if not collision_wps:
        raise ValueError("Couldn't find a proper position for the cut-in vehicle")
    self._collision_wp = collision_wps[0]

    # 駐車位置の設定
    parking_wp = self._collision_wp

    self.parking_slots.append(parking_wp.transform.location)

    self._parked_actor = CarlaDataProvider.request_new_actor(
        'vehicle.*', parking_wp.transform, 'scenario', attribute_filter=self._bp_attributes)
    if not self._parked_actor:
        raise ValueError("Couldn't spawn the parked actor")
    self.other_actors.append(self._parked_actor)

    # 車両を指定した位置に直接配置
    self._parked_actor.set_location(parking_wp.transform.location)

