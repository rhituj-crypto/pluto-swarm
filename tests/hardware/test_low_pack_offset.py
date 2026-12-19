"""LowPackOffset (2026-12-02): extra throttle for one drone when its RESTING pack reading before arming is low."""
import pytest

from swarm_v4.hardware.bridge_core import LowPackOffset

CFG = {'D1': {'low_pack_below_v': 3.85, 'low_pack_counts': 45, 'low_pack_counts_per_volt': 170},
       'D2': {}}                                    # a drone without the setting


def fly(lp, d, v_rest, v_after_arm=None):
    for _ in range(3):
        lp.update(d, v_rest, armed=False)
    return lp.update(d, v_after_arm if v_after_arm is not None else v_rest, armed=True)


@pytest.mark.parametrize('v, expected', [(3.846, 46), (3.80, 54), (3.75, 62), (3.70, 70)])
def test_below_threshold_adds_counts_latched_at_arming(v, expected):
    lp = LowPackOffset(CFG)
    assert fly(lp, 'D1', v) == expected
    assert lp.counts('D1') == expected


@pytest.mark.parametrize('v', [3.85, 3.851, 3.90, 4.10, 4.20])
def test_at_or_above_threshold_nothing_changes(v):
    lp = LowPackOffset(CFG)
    assert fly(lp, 'D1', v) == 0 and lp.counts('D1') == 0


def test_post_arm_reading_jump_does_not_cancel_it_and_it_stays_constant():
    lp = LowPackOffset(CFG)
    assert fly(lp, 'D1', 3.846, v_after_arm=3.93) == 46           # reading jumps up after arming: decision kept
    for v in (3.95, 3.80, 3.60):                                   # in-flight readings never change it (no fade)
        assert lp.update('D1', v, armed=True) == 46


def test_reset_on_disarm_and_new_decision_next_flight():
    lp = LowPackOffset(CFG)
    assert fly(lp, 'D1', 3.80) == 54
    assert lp.update('D1', 3.95, armed=False) == 0 and lp.counts('D1') == 0
    assert fly(lp, 'D1', 3.95) == 0


def test_other_drones_and_missing_reading_are_untouched():
    lp = LowPackOffset(CFG)
    assert fly(lp, 'D2', 3.60) == 0                               # drone without low_pack_below_v
    lp2 = LowPackOffset(CFG)
    assert lp2.update('D1', None, armed=True) == 0                # no resting reading seen: no offset


def test_capped():
    lp = LowPackOffset({'D1': {'low_pack_below_v': 4.2, 'low_pack_counts': 80, 'low_pack_counts_per_volt': 400}})
    assert fly(lp, 'D1', 3.3) == LowPackOffset.MAX_COUNTS


# ---- FULL-PACK branch (2026-12-02, tag fullpack) ---------------------------------------------------------------------
FULL = {'D1': {'low_pack_below_v': 3.85, 'low_pack_counts': 45, 'low_pack_counts_per_volt': 170,
               'full_pack_above_v': 4.10, 'full_pack_counts': 20},
        'D2': {'full_pack_above_v': 4.10, 'full_pack_counts': 20},
        'D3': {'full_pack_above_v': 4.10, 'full_pack_counts': 0}}       # turned off


@pytest.mark.parametrize('v, expected', [(4.10, 20), (4.19, 20), (4.25, 20), (4.099, 0), (3.95, 0), (3.86, 0)])
def test_full_pack_adds_counts_at_or_above_threshold(v, expected):
    assert fly(LowPackOffset(FULL), 'D2', v) == expected


def test_full_pack_and_low_pack_on_the_same_drone():
    assert fly(LowPackOffset(FULL), 'D1', 4.19) == 20
    assert fly(LowPackOffset(FULL), 'D1', 3.80) == 54
    assert fly(LowPackOffset(FULL), 'D1', 4.00) == 0


def test_full_pack_decided_on_resting_reading_constant_and_reset():
    lp = LowPackOffset(FULL)
    assert fly(lp, 'D2', 4.05, v_after_arm=4.15) == 0           # post-arm jump above 4.10 does not turn it on
    lp = LowPackOffset(FULL)
    assert fly(lp, 'D2', 4.15) == 20
    for v in (4.0, 3.8):
        assert lp.update('D2', v, armed=True) == 20             # no fade in flight
    assert lp.update('D2', 4.0, armed=False) == 0 and lp.counts('D2') == 0


def test_full_pack_off_with_zero_counts():
    assert fly(LowPackOffset(FULL), 'D3', 4.20) == 0


def test_hardware_configs_full_pack_default_off_for_every_drone():
    # 2026-12-02 (tag liftfix): 20 -> 0, replaced by the controller floor assist (takeoff.floor_assist_rc)
    import os
    from swarm_v4.hardware.config import load_hardware_config
    cfg_dir = os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'swarm_v4', 'config')
    for d, e in load_hardware_config(os.path.join(cfg_dir, 'hardware.yaml'))['drones'].items():
        assert e['full_pack_above_v'] == 4.10 and e['full_pack_counts'] == 0, d
