import math
import sys
import uuid
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from config.simulation import SimulationSettings, load_settings, save_settings
from config.settings import LOGIC_INTERVAL_MS, WAIT_TIMER_PICK, WAIT_TIMER_DROP
from core.virtual_robot_sim import VirtualRobotSim
from comms.virtual_gateway import VirtualGateway
from core.fleet_manager import FleetManager
from core.robot_proxy import SimulationProxy
from algorithms.traffic import TrafficManager
from algorithms.coop_astar import CooperativePlanner


class SimulationTests(unittest.TestCase):
    def test_vehicle_dimensions_and_localization_footprint(self):
        settings = SimulationSettings()
        self.assertEqual((settings.vehicle_width_cm, settings.vehicle_length_cm,
                          settings.localization_from_rear_cm), (8.7, 10, 3.5))
        self.assertEqual(settings.vehicle_front_cm, 6.5)
        north = settings.body_corners_cm(0, 0, 0)
        self.assertAlmostEqual(max(x for x, y in north) - min(x for x, y in north), 8.7)
        self.assertEqual(max(y for x, y in north), 6.5)
        self.assertEqual(min(y for x, y in north), -3.5)
        east = settings.body_corners_cm(0, 0, 90)
        self.assertAlmostEqual(max(x for x, y in east), 6.5)
        self.assertAlmostEqual(min(x for x, y in east), -3.5)
        self.assertAlmostEqual(max(y for x, y in east) - min(y for x, y in east), 8.7)
        with self.assertRaises(ValueError):
            SimulationSettings(vehicle_length_cm=3, localization_from_rear_cm=3.5)

    def test_straight_batch_keeps_speed_at_cell_boundaries(self):
        robot = self.robot()
        robot.accept_batch(['F'] * 4)
        samples, steps, finished = [], [], []
        duration = robot.settings.ticks(robot.settings.move_seconds_for(4), LOGIC_INTERVAL_MS)
        for tick in range(1, duration + 1):
            events = robot.tick()
            samples.append(robot.visual_pose()[1])
            if ('STEP', 'N', 1) in events:
                steps.append(tick)
            if ('BATCH_DONE',) in events:
                finished.append(tick)
        self.assertEqual(len(steps), 4)
        self.assertEqual(finished, [duration])
        self.assertEqual((robot.x, robot.y), (0, 4))
        self.assertLess(duration, 4 * robot.settings.command_ticks('F', LOGIC_INTERVAL_MS))
        for tick in steps[:-1]:
            # Motion continues on both sides of each intermediate cell boundary.
            self.assertGreater(samples[tick - 1] - samples[tick - 2], 0.02)
            self.assertGreater(samples[tick] - samples[tick - 1], 0.02)

    def test_gateway_sends_full_batch_and_guards_competing_cell_entries(self):
        gateway = VirtualGateway(SimulationSettings(blocked_timeout_s=0.2))
        robots = {
            'ESP1': SimpleNamespace(x=0, y=1, heading='E', alive=True, wait_robot=False,
                                    path_queue=['F', 'F'], wait_timer=0),
            'ESP2': SimpleNamespace(x=2, y=1, heading='W', alive=True, wait_robot=False,
                                    path_queue=['F'], wait_timer=0),
        }
        gateway.set_robots(robots)
        gateway.connect()
        for sim in gateway._sims.values():
            sim.online = True
        def on_step(name, heading, count):
            robots[name].x = gateway._sims[name].x
            robots[name].y = gateway._sims[name].y
        gateway._on_step = on_step
        gateway.pump_queues()
        self.assertEqual(robots['ESP1'].path_queue, [])
        self.assertEqual(gateway._sims['ESP1']._forward_cells, 2)
        for tick in range(100):
            gateway.tick(tick)
            a, b = [sim.visual_pose() for sim in gateway._sims.values()]
            self.assertGreaterEqual(abs(a[0] - b[0]), 1 - 1e-9)
        self.assertFalse(robots['ESP1'].wait_robot)
        self.assertFalse(robots['ESP2'].wait_robot)
        self.assertFalse(gateway._motion_targets)
        self.assertEqual(robots['ESP1'].wait_timer, 0)

    def robot(self, settings=None):
        robot = VirtualRobotSim("ESP1", 0, 0, "N", settings or SimulationSettings())
        robot.online = True
        return robot

    def test_velocity_profile(self):
        settings = SimulationSettings(speed_cm_s=15, acceleration_cm_s2=30)
        self.assertAlmostEqual(settings.move_seconds, 1.5)
        self.assertAlmostEqual(settings.turn_seconds, 1.0)
        self.assertEqual(settings.command_ticks("F", 50), 30)
        fractions = [settings.move_fraction(i * 0.05) for i in range(31)]
        self.assertEqual(fractions[0], 0)
        self.assertEqual(fractions[-1], 1)
        self.assertEqual(fractions, sorted(fractions))
        self.assertLess(fractions[1] - fractions[0], fractions[15] - fractions[14])
        self.assertAlmostEqual(fractions[15], 0.5)
        triangular = SimulationSettings(speed_cm_s=100, acceleration_cm_s2=30)
        self.assertAlmostEqual(triangular.move_seconds, 2 * math.sqrt(15 / 30))

    def test_requested_default_parameters(self):
        settings = SimulationSettings()
        self.assertEqual((settings.cell_cm, settings.vehicle_width_cm,
                          settings.vehicle_length_cm, settings.localization_from_rear_cm),
                         (15, 8.7, 10, 3.5))
        self.assertEqual((settings.brake_stop_cm, settings.brake_release_cm,
                          settings.speed_cm_s, settings.acceleration_cm_s2,
                          settings.turn_deg_s, settings.pickup_s, settings.drop_s,
                          settings.startup_s, settings.blocked_timeout_s),
                         (30, 40, 25, 200, 90, 2, 2, 0.5, 2))
        self.assertAlmostEqual(settings.move_seconds, 0.725)
        self.assertEqual(settings.command_ticks('F', 50), 15)

    def test_speed_distance_and_acceleration_change_duration(self):
        base = SimulationSettings()
        self.assertGreater(SimulationSettings(cell_cm=30).move_seconds, base.move_seconds)
        self.assertGreater(SimulationSettings(speed_cm_s=5).move_seconds, base.move_seconds)
        self.assertGreater(SimulationSettings(acceleration_cm_s2=5).move_seconds, base.move_seconds)
        for settings in (base, SimulationSettings(speed_cm_s=5)):
            robot = self.robot(settings)
            robot.accept_batch(["F"])
            ticks = settings.command_ticks("F", LOGIC_INTERVAL_MS)
            for _ in range(ticks - 1):
                self.assertEqual(robot.tick(), [])
            self.assertEqual((robot.x, robot.y), (0, 0))
            self.assertEqual(robot.tick(), [("STEP", "N", 1), ("BATCH_DONE",)])
            self.assertEqual((robot.x, robot.y), (0, 1))

    def test_turn_and_brake(self):
        settings = SimulationSettings(turn_deg_s=45)
        robot = self.robot(settings)
        robot.accept_batch(["R"])
        for _ in range(20):
            robot.tick()
        self.assertAlmostEqual(robot.visual_pose()[2], 45)
        robot.emergency_locked = True
        remaining = robot.ticks_left
        for _ in range(5):
            robot.tick()
        self.assertEqual(robot.ticks_left, remaining)
        robot.emergency_locked = False
        for _ in range(20):
            robot.tick()
        self.assertEqual(robot.heading, "E")

    def test_blocked_destination_and_timeout(self):
        settings = SimulationSettings(blocked_timeout_s=0.2)
        robot = self.robot(settings)
        robot.accept_batch(["F", "F"])
        for _ in range(3):
            self.assertEqual(robot.tick(lambda x, y: False), [])
            self.assertEqual(robot.visual_pose()[:2], (0, 0))
        self.assertEqual(robot.tick(lambda x, y: False), [("BATCH_DONE",)])
        self.assertEqual(robot.pending_commands, [])
        gateway = VirtualGateway(SimulationSettings(speed_cm_s=0.1))
        self.assertGreater(gateway.dispatcher.timeout_for(["F"]),
                           gateway.simulation_settings.command_ticks("F", 50))

    def test_save_load_and_validation(self):
        workspace = Path(__file__).resolve().parents[1]
        path = Path(__file__).with_name(f"simulation_{uuid.uuid4().hex}.json")
        self.assertTrue(path.resolve().is_relative_to(workspace))
        try:
            values = SimulationSettings(cell_cm=25, turn_deg_s=60)
            save_settings(values, path)
            self.assertEqual(load_settings(path), values)
            path.write_text('{"speed_cm_s": 0}', encoding="utf-8")
            self.assertEqual(load_settings(path), SimulationSettings())
        finally:
            path.unlink(missing_ok=True)
            path.with_suffix(".tmp").unlink(missing_ok=True)
        for value in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                SimulationSettings(speed_cm_s=value)

    def test_service_times_do_not_change_hardware(self):
        traffic = TrafficManager(11, set())
        def fleet(parameters=None):
            return FleetManager(11, traffic, CooperativePlanner(11, traffic),
                                SimulationProxy(), simulation_settings=parameters)
        real = fleet()
        virtual = fleet(SimulationSettings(pickup_s=2.5, drop_s=3, startup_s=0.2))
        self.assertEqual((real.wait_timer_pick, real.wait_timer_drop),
                         (WAIT_TIMER_PICK, WAIT_TIMER_DROP))
        self.assertEqual((virtual.wait_timer_pick, virtual.wait_timer_drop), (50, 60))
        robot = VirtualRobotSim("ESP1", 0, 0, "N", SimulationSettings(startup_s=0.2))
        for _ in range(3):
            self.assertEqual(robot.tick(), [])
        self.assertEqual(robot.tick(), [("ONLINE",)])


if __name__ == "__main__":
    unittest.main()
