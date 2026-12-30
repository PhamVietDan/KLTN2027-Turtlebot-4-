"""Unified commanded/runtime brake state for the display and occupied-cell planning."""


def is_robot_braked(robot, gateway):
    sim = getattr(gateway, '_sims', {}).get(robot.name)
    return bool(getattr(robot, 'brake_active', False)
                or robot.name in getattr(gateway, '_braked', {})
                or (sim is not None and sim.emergency_locked))
