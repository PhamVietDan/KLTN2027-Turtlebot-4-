import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from uuid import uuid4

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config.algorithm import ALGORITHMS, load_algorithm, save_algorithm, make_algorithm
from algorithms.astar_planner import AStarPlanner
from algorithms.comparison_allocators import DistancePSOAllocator, BatchHungarianAllocator


class OpenGrid:
    def is_valid_move(self, current, destination):
        valid = (all(0 <= value < 3 for value in destination)
                 and sum(abs(a - b) for a, b in zip(current, destination)) == 1)
        return valid, 1 if valid else 0

    def get_valid_neighbors(self, x, y):
        return [(destination, heading) for heading, destination in
                [('N', (x, y + 1)), ('E', (x + 1, y)),
                 ('S', (x, y - 1)), ('W', (x - 1, y))]
                if self.is_valid_move((x, y), destination)[0]]


class AlgorithmTests(unittest.TestCase):
    def test_saved_modes_are_independent_and_invalid_data_falls_back(self):
        path = Path(__file__).with_name('algorithm_' + uuid4().hex + '.json')
        try:
            save_algorithm('simulation', 'a_pso', path)
            save_algorithm('real', 'ca_hungarian', path)
            self.assertEqual(load_algorithm('simulation', path), 'a_pso')
            self.assertEqual(load_algorithm('real', path), 'ca_hungarian')
            path.write_text('{"real": []}', encoding='utf-8')
            self.assertEqual(load_algorithm('real', path), 'ca_pso')
        finally:
            path.unlink(missing_ok=True)

    def test_astar_ignores_future_reservations_but_avoids_occupied_cells(self):
        planner = AStarPlanner(3, OpenGrid())
        planner.action_ticks = 4
        planner.reservations[0, 1, 4] = 'OTHER'
        commands, states = planner.find_path_space_time((0, 0, 'N'), (0, 2), 0, 'ESP1')
        self.assertEqual(commands, ['F', 'F'])
        self.assertEqual([state[3] for state in states], [4, 8])
        planner.reserve_path('ESP1', states, 0)
        self.assertEqual(planner.reservations, {(0, 1, 4): 'OTHER'})
        commands, states = planner.find_path_space_time(
            (0, 0, 'N'), (0, 2), 0, 'ESP1', blocked_cells={(0, 1)})
        self.assertIsNotNone(commands)
        self.assertNotIn((0, 1), [state[:2] for state in states])

    def test_hungarian_joint_assignment_beats_sequential_greedy(self):
        app = SimpleNamespace(coop_manager=None)
        allocator = BatchHungarianAllocator(app)
        scenarios = [{'pickup': (0, 0), 'logical_id': 1},
                     {'pickup': (1, 0), 'logical_id': 1}]
        allocator.build_scenarios = lambda: scenarios
        costs = {'A': [1, 2], 'B': [2, 100]}
        allocator._robot_cost = lambda robot, scenario, now: (
            costs[robot.name][scenario['pickup'][0]], 0)
        assignments = allocator.run([SimpleNamespace(name='A'), SimpleNamespace(name='B')], 0)
        self.assertEqual(assignments['A']['pickup'], (1, 0))
        self.assertEqual(assignments['B']['pickup'], (0, 0))

    def test_pso_baseline_retains_search_budget_and_omits_traffic_terms(self):
        extended = make_algorithm('ca_pso', 3, OpenGrid())[1](SimpleNamespace(coop_manager=None))
        baseline = DistancePSOAllocator(SimpleNamespace(coop_manager=None))
        self.assertEqual((baseline.num_particles, baseline.iterations, baseline.mutation_rate),
                         (extended.num_particles, extended.iterations, extended.mutation_rate))
        self.assertEqual((baseline.gamma_congestion, baseline.w5_col, baseline.w6_traffic), (0, 0, 0))
        baseline._robot_cost = lambda robot, scenario, now: (scenario['cost'], 1000)
        scenarios = [{'pickup': (0, 0), 'cost': 10}, {'pickup': (1, 0), 'cost': 20}]
        actual = baseline._calculate_fitness([0, 1], [None, None], scenarios, 0)
        self.assertEqual(actual, baseline.w1 * 30 + baseline.w2 * 20)


if __name__ == '__main__':
    unittest.main()
