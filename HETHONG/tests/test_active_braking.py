import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from comms.virtual_gateway import VirtualGateway
from config.simulation import SimulationSettings
from core.robot_state import RobotState


class ActiveBrakingTests(unittest.TestCase):
    def test_offline_placement_vehicle_always_blocks_and_holds_until_cleared(self):
        gateway = self.make({'ESP1': (0, 0, 'N'), 'ESP2': (1, 0, 'S')}, False)
        gateway.brake_stop_cm, gateway.brake_release_cm = 20, 30
        gateway.robots['ESP2'].alive = False
        gateway.recovery_obstacles = {'ESP2': [(1, 0)]}
        gateway.check_collisions_and_brake()
        gateway.send_raw_line.assert_called_once_with('ESP1 !B')
        self.assertEqual(gateway._braked['ESP1']['kind'], 'recovery')
        gateway.robots['ESP2'].alive = True  # Online does not mean placement confirmed.
        gateway.robots['ESP2'].x = 9
        for tick in range(250):
            gateway.check_collisions_and_brake()
        gateway.send_raw_line.assert_called_once_with('ESP1 !B')
        gateway.recovery_obstacles.clear()
        gateway.check_collisions_and_brake()
        gateway.send_raw_line.assert_called_with('ESP1 !K')
        self.assertNotIn('ESP1', gateway._braked)

    def test_dispatch_does_not_release_recovery_brake_for_new_batch(self):
        gateway = self.make({'ESP1': (0, 0, 'N')}, False)
        gateway.robots['ESP1'].path_queue = ['F']
        gateway._braked['ESP1'] = dict(kind='recovery', blocker='ESP2')
        gateway.send_batch = Mock()
        gateway.pump_queues()
        gateway.send_batch.assert_not_called()
        gateway.send_raw_line.assert_not_called()

    def test_custom_braking_distances_apply_to_both_modes(self):
        poses = {'ESP1': (0, 1, 'E'), 'ESP2': (1, 1, 'E')}
        for virtual in (True, False):
            gateway = self.make(poses, virtual)
            gateway.brake_stop_cm = 10
            gateway.brake_release_cm = 25
            gateway.check_collisions_and_brake()
            gateway.send_raw_line.assert_not_called()
            gateway.brake_stop_cm = 20
            gateway.check_collisions_and_brake()
            gateway.send_raw_line.assert_called_with('ESP1 !B')
            gateway.robots['ESP2'].x = 2
            if virtual:
                gateway._sims['ESP2'].x = 2
            gateway.check_collisions_and_brake()
            gateway.send_raw_line.assert_called_with('ESP1 !K')

    def make(self, poses, virtual=True):
        robots = {}
        for name, (x, y, heading) in poses.items():
            r = RobotState(name, '#15803D')
            r.x, r.y, r.heading = x, y, heading
            r.alive = True
            r.sync_sub_from_grid()
            robots[name] = r
        gateway = VirtualGateway(SimulationSettings())
        if virtual:
            gateway.set_robots(robots)
            for sim in gateway._sims.values():
                sim.online = True
            gateway.send_raw_line = Mock(wraps=gateway.send_raw_line)
        else:
            gateway.robots = robots     # xe ngoài mô phỏng: vị trí lấy từ RobotState như TurtleBot
            gateway.send_raw_line = Mock()
        gateway.connected = True
        gateway.coop = Mock()
        return gateway

    def test_follow_brakes_rear_robot_then_releases_and_shifts_plan(self):
        poses = {'ESP1': (0, 1, 'E'), 'ESP2': (1, 1, 'E')}
        for virtual in (True, False):
            gateway = self.make(poses, virtual)
            if virtual:
                sim = gateway._sims['ESP1']
                sim.accept_batch(['F'] * 4)
                sim.tick()
                gateway._motion_targets['ESP1'] = (1, 1)
                before = sim.visual_pose()
            gateway.check_collisions_and_brake()
            gateway.send_raw_line.assert_called_once_with('ESP1 !B')
            self.assertEqual(gateway._braked['ESP1']['blocker'], 'ESP2')
            gateway.check_collisions_and_brake()
            self.assertEqual(gateway.send_raw_line.call_count, 1)
            if virtual:
                sim.tick()
                self.assertEqual(sim.visual_pose(), before)
                self.assertTrue(sim.emergency_locked)
                self.assertNotIn('ESP1', gateway._motion_targets)
                gateway._sims['ESP2'].x = 3
            gateway.robots['ESP2'].x = 3
            gateway.check_collisions_and_brake()
            gateway.send_raw_line.assert_called_with('ESP1 !K')
            self.assertNotIn('ESP1', gateway._braked)
            gateway.coop.shift_reservations.assert_called_once()
            if virtual:
                self.assertFalse(sim.emergency_locked)
                sim.tick()
                self.assertNotEqual(sim.visual_pose(), before)

    def test_crossing_tie_gives_same_decision_as_real(self):
        poses = {'ESP1': (0, 1, 'E'), 'ESP2': (1, 0, 'N')}
        for virtual in (True, False):
            gateway = self.make(poses, virtual)
            gateway._last_motion['ESP2'] = 'TURN'
            gateway.check_collisions_and_brake()
            gateway.send_raw_line.assert_called_once_with('ESP2 !B')
            self.assertEqual(gateway._braked['ESP2']['kind'], 'cross')

    def test_parallel_opposite_different_lanes_do_not_brake(self):
        poses = {'ESP1': (0, 0, 'N'), 'ESP2': (1, 1, 'S')}
        for virtual in (True, False):
            gateway = self.make(poses, virtual)
            gateway.check_collisions_and_brake()
            gateway.send_raw_line.assert_not_called()

    def test_blocker_disappearing_releases_hold(self):
        gateway = self.make({'ESP1': (0, 1, 'E'), 'ESP2': (1, 1, 'E')})
        gateway.check_collisions_and_brake()
        gateway.robots['ESP2'].alive = False
        gateway.check_collisions_and_brake()
        gateway.send_raw_line.assert_called_with('ESP1 !K')
        self.assertFalse(gateway._sims['ESP1'].emergency_locked)

    def test_new_batch_cannot_override_collision_hold(self):
        gateway = self.make({'ESP1': (0, 1, 'E'), 'ESP2': (1, 1, 'E')})
        gateway.check_collisions_and_brake()
        gateway.robots['ESP1'].path_queue = ['F', 'F']
        gateway.pump_queues()
        self.assertEqual(gateway.send_raw_line.call_count, 1)
        self.assertTrue(gateway._sims['ESP1'].emergency_locked)
        self.assertIn('ESP1', gateway._braked)
        self.assertFalse(gateway.robots['ESP1'].wait_robot)
        gateway._sims['ESP2'].x = 4
        gateway.robots['ESP2'].x = 4
        gateway.check_collisions_and_brake()
        gateway.send_raw_line.assert_called_with('ESP1 !K')
        self.assertFalse(gateway._sims['ESP1'].emergency_locked)
        self.assertNotIn('ESP1', gateway._braked)
        gateway.pump_queues()
        self.assertTrue(gateway.robots['ESP1'].wait_robot)

    def test_first_partial_movement_clears_turn_priority(self):
        gateway = self.make({'ESP1': (0, 1, 'E')})
        gateway._last_motion['ESP1'] = 'TURN'
        gateway._sims['ESP1'].accept_batch(['F', 'F'])
        gateway.tick(1)
        self.assertEqual(gateway._last_motion['ESP1'], 'STEP')
        self.assertEqual(gateway._sims['ESP1'].x, 0)


if __name__ == '__main__':
    unittest.main()
