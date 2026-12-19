"""2026-12-02 (tag m1pause): formation.tracking_pause_m in the hardware flight files; simulator default stays 0.24."""
import os
import pytest
from swarm_v4 import params as P
from swarm_v4.planner.models import PlannerConfig

CFG = os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'swarm_v4', 'config')


@pytest.mark.parametrize('name', ['mission.yaml', 'sim_scaling.yaml'])
def test_hardware_files_pause_at_030(name):
    pc = PlannerConfig(**P.mission_planner_kwargs(P.load_params(os.path.join(CFG, name)))).check()
    assert pc.tracking_pause_m == pytest.approx(0.30) and pc.tracking_abort_m == pytest.approx(0.52)


def test_default_unchanged():
    assert PlannerConfig().tracking_pause_m == pytest.approx(0.24)


def test_circle_wave_start_gate_is_looser_than_the_line_gate():
    pc = PlannerConfig(**P.mission_planner_kwargs(P.load_params(os.path.join(CFG, 'mission.yaml')))).check()
    assert pc.start_gate('circle') == pytest.approx((0.15, 0.20)) and pc.settle_dwell_s == 0.5
    assert pc.start_gate('line') == pytest.approx((0.09, 0.10))
