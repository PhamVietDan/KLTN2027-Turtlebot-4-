"""Regressions from session 43: preserve distance-based releases and collision holds."""
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import test_active_braking as braking_tests
from algorithms.coop_astar import CooperativePlanner
from algorithms.traffic import TrafficManager
from config import settings
from config.settings import ADG_DEADLOCK_TICKS
from core.fleet_manager import FleetManager
from core.robot_proxy import SimulationProxy


class TrafficRegressionTests(unittest.TestCase):
    make = braking_tests.ActiveBrakingTests.make

    def test_passing_crossing_does_not_release_before_configured_distance(self):
        gateway = self.make({'ESP5': (5, 1, 'W'), 'ESP6': (3, 1, 'S')}, False)
        gateway.brake_stop_cm, gateway.brake_release_cm = 25, 35
        gateway.robots['ESP5'].x = 4.5
        gateway.check_collisions_and_brake()
        gateway.send_raw_line.assert_called_once_with('ESP5 !B')
        gateway.robots['ESP5'].x = 4 + 1 / 3
        gateway.robots['ESP6'].y = 0
        for _ in range(100):
            gateway.check_collisions_and_brake()
        gateway.send_raw_line.assert_called_once_with('ESP5 !B')
        self.assertIn('ESP5', gateway._braked)
        gateway.robots['ESP6'].y = -1
        gateway.check_collisions_and_brake()
        gateway.send_raw_line.assert_called_with('ESP5 !K')
        self.assertNotIn('ESP5', gateway._braked)

    def test_actual_blocked_cycle_is_not_blindly_released_by_timeout(self):
        gateway = self.make({'ESP4': (4, 0, 'N'), 'ESP5': (5, 1, 'W'),
                             'ESP8': (3, 2, 'S'), 'ESP6': (3, 0, 'E')}, False)
        gateway.brake_stop_cm, gateway.brake_release_cm = 25, 35
        gateway.robots['ESP5'].x = 4 + 1 / 3
        gateway.robots['ESP8'].y = 1 + 1 / 3
        blockers = {'ESP4': 'ESP5', 'ESP5': 'ESP8', 'ESP8': 'ESP6', 'ESP6': 'ESP4'}
        gateway._braked = {name: dict(blocker=other, kind='cross') for name, other in blockers.items()}
        gateway._braked_ticks = {name: ADG_DEADLOCK_TICKS for name in blockers}
        gateway._log = Mock()
        for _ in range(20):
            gateway.check_collisions_and_brake()
        gateway.send_raw_line.assert_not_called()
        self.assertEqual({name: hold['blocker'] for name, hold in gateway._braked.items()}, blockers)
        self.assertEqual(gateway._log.call_count, 1)

    def test_planner_treats_braked_inflight_robot_as_stationary(self):
        gateway = self.make({'ESP1': (0, 1, 'E'), 'ESP2': (1, 1, 'E')}, False)
        traffic = TrafficManager(11, settings.REMOVE_NODES)
        planner = CooperativePlanner(11, traffic)
        proxy = SimulationProxy()
        proxy.gateway = gateway
        fleet = FleetManager(11, traffic, planner, proxy)
        fleet.hardware_mode = True
        fleet.robots = gateway.robots
        robot = fleet.robots['ESP2']
        robot.wait_robot = True
        self.assertNotIn((1, 1), fleet._occupied_rest_cells('ESP1'))
        gateway._braked['ESP2'] = dict(blocker='ESP3', kind='cross')
        self.assertIn((1, 1), fleet._occupied_rest_cells('ESP1'))
        self.assertNotIn((1, 1), fleet._occupied_rest_cells('ESP2'))
        fleet.index_rest_cells = True
        fleet.is_running = fleet.is_paused = True
        fleet.update_tick()
        self.assertIn((1, 1), fleet._occupied_rest_cells('ESP1'))
        gateway._braked.clear()
        fleet.update_tick()
        self.assertNotIn((1, 1), fleet._occupied_rest_cells('ESP1'))


if __name__ == '__main__':
    unittest.main()
