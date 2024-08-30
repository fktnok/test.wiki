ああ

class ParkingCutIn(BasicScenario):
    def __init__(self, world, ego_vehicles, config, randomize=False, debug_mode=False, criteria_enable=True, timeout=60):
        """
        Setup all relevant parameters and create scenario
        """
        self._wmap = CarlaDataProvider.get_map()

        # トリガー位置を設定
        if 'location' in config.other_parameters:
            self._trigger_location = carla.Location(
                x=config.other_parameters['location']['x'],
                y=config.other_parameters['location']['y'],
                z=config.other_parameters['location']['z'])
        else:
            self._trigger_location = config.trigger_points[0].location

        self._reference_waypoint = self._wmap.get_waypoint(self._trigger_location, project_to_road=True)

        # 残りの設定
        self._cut_in_distance = 35
        self._blocker_distance = 28
        self._adversary_speed = 13.0
        self._reaction_time = 2.35
        self._min_trigger_dist = 10.0
        self._end_distance = 30
        self._extra_space = 20
        self._bp_attributes = {'base_type': 'car', 'generation': 2, 'special_type': ''}
        self.timeout = timeout

        if 'direction' in config.other_parameters:
            self._direction = config.other_parameters['direction']['value']
        else:
            self._direction = "right"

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
        # トリガー位置がルート外にある場合、道の位置をプロジェクトせずにそのまま使う
        blocker_wp = self._wmap.get_waypoint(self._trigger_location, project_to_road=False)

        # 停車中の車両を配置する
        self._blocker_actor = CarlaDataProvider.request_new_actor(
            'vehicle.*', blocker_wp.transform, 'scenario no lights', attribute_filter={'base_type': 'car', 'generation': 2})
        if not self._blocker_actor:
            raise ValueError("Couldn't spawn the parked actor")
        self._blocker_actor.apply_control(carla.VehicleControl(hand_brake=True))
        self.other_actors.append(self._blocker_actor)

        # カットインする車両を配置する
        collision_wps = self._wmap.get_waypoint(self._trigger_location).next(self._cut_in_distance)
        if not collision_wps:
            raise ValueError("Couldn't find a proper position for the cut in vehicle")
        self._collision_wp = collision_wps[0]

        parking_wp = self._collision_wp
        self.parking_slots.append(parking_wp.transform.location)

        self._parked_actor = CarlaDataProvider.request_new_actor(
            'vehicle.*', parking_wp.transform, 'scenario', attribute_filter=self._bp_attributes)
        if not self._parked_actor:
            raise ValueError("Couldn't spawn the parked actor")
        self.other_actors.append(self._parked_actor)

    def _create_behavior(self):
        """
        シナリオの動作を定義
        """
        sequence = py_trees.composites.Sequence(name="ParkingCutIn")

        # 追加のコード（不要なら削除）
        if self.route_mode:
            sequence.add_child(LeaveSpaceInFront(self._cut_in_distance + 10))

        collision_location = self._collision_wp.transform.location

        # 自車両がカットインする車両に近づくまで待つ
        trigger_adversary = py_trees.composites.Parallel(
            policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE, name="TriggerAdversaryStart")
        trigger_adversary.add_child(InTimeToArrivalToLocation(
            self.ego_vehicles[0], self._reaction_time, collision_location))
        trigger_adversary.add_child(InTriggerDistanceToLocation(
            self.ego_vehicles[0], collision_location, self._min_trigger_dist))
        sequence.add_child(trigger_adversary)

        if self.route_mode:
            sequence.add_child(ChangeRoadBehavior(extra_space=self._extra_space))

        # アクターをカットインさせる
        cut_in = py_trees.composites.Parallel(
            policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE, name="Cut in behavior")
        cut_in.add_child(BasicAgentBehavior(self.other_actors[1], opt_dict={'ignore_traffic_lights': True}))
        cut_in.add_child(DriveDistance(self.other_actors[1], self._end_distance))
        sequence.add_child(cut_in)

        # アクターを削除
        sequence.add_child(ActorDestroy(self.other_actors[0], name="DestroyAdversary"))
        sequence.add_child(ActorDestroy(self.other_actors[1], name="DestroyBlocker"))

        if self.route_mode:
            sequence.add_child(ChangeRoadBehavior(extra_space=0))

        return sequence

<scenario name="ParkingCutIn_1" type="ParkingCutIn">
   <location x="3572.6" y="880.6" z="177.5" />
   <cut_in_distance value="35" />
   <blocker_distance value="28" />
   <reaction_time value="2.35" />
   <min_trigger_dist value="10.0" />
   <end_distance value="30" />
   <extra_space value="20" />
</scenario>
