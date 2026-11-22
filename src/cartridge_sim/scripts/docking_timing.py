"""Docking image freshness and recovery bounds in their proper clock domains."""

def target_stale(sim_now_ns, image_ns, wall_now, received_wall):
    age = (sim_now_ns - image_ns) / 1e9
    # Geometric freshness follows simulated motion. A separate wall-time bound
    # catches transport loss even when /clock is paused.
    return not 0 <= age <= .5 or wall_now - received_wall > 2.0


def recovery_timing(sim_now_ns, paused_sim_ns, wall_now, paused_wall, turn):
    elapsed = (sim_now_ns - paused_sim_ns) / 1e9
    wall_elapsed = wall_now - paused_wall
    expired = elapsed < 0.0 or elapsed >= 5.0 or wall_elapsed >= 30.0
    searching = not expired and .25 <= elapsed < .25 + abs(turn) / .12
    return elapsed, wall_elapsed, searching, expired
