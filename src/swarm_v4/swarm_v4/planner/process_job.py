"""Planner work in a separate PROCESS (2026-12-05, tag scale; v4_executive_node param planner_process).

A 10-drone LINE from scattered starts needs the conflict-based search (CBS): ~16 s of pure Python. Run in the
executive's worker THREAD it holds the interpreter lock, the executive's own loop falls behind, the reference stream
goes stale and the controller drops every drone (REFERENCE_EXECUTION_TIME_MISMATCH -> SWARM_LAND). In a child process
the executive keeps publishing hold references while the plan is computed. The planner is copied in (pickle, a few kB),
the steps run on the copy, and the copy comes back with the result. Kept free of ROS imports (spawned children import
only this module).
"""


def run_planner_steps(planner, steps):
    """steps: [(method_name, args, kwargs), ...] run in order on `planner`; returns (planner, result of the last)."""
    res = None
    for name, args, kwargs in steps:
        res = getattr(planner, name)(*args, **kwargs)
    return planner, res


def warm_up():
    """Import the planner in the child once (first real plan does not pay the import)."""
    import swarm_v4.planner.mission  # noqa: F401
    return True


class PlannerFuture:
    """Looks like a concurrent.futures.Future to the executive; result() swaps the planned copy into the node."""

    def __init__(self, fut, node):
        self.fut, self.node = fut, node

    def done(self):
        return self.fut.done()

    def result(self):
        planner, res = self.fut.result()
        self.node.planner = planner
        return res
