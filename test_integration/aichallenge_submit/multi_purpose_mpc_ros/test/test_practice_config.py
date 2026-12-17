"""Config invariants for gate (topic-follow) vs solo Dom practice modes.

Pure YAML checks (no rclpy): guards the Oct 16 regression where one shared
`circular` flag made the closed-loop csv fallback non-circular, and pins
the practice profile to the fast Aug tuning.
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

CONFIG_DIR = Path(__file__).resolve().parent.parent / "config"
LAUNCH_DIR = Path(__file__).resolve().parent.parent.parent / "aichallenge_submit_launch" / "launch"


def _load(name):
    with open(CONFIG_DIR / name) as f:
        return yaml.safe_load(f)


def test_gate_config_topic_fallback_is_closed_loop():
    cfg = _load("config.yaml")
    ref = cfg["reference_path"]
    assert ref["update_by_topic"] is True
    assert ref["circular"] is False  # open topic/planned path
    assert ref["circular_csv"] is True  # closed circuit loop fallback
    # Upstream tuning lesson: curvature-deviation weight must not be 0
    # (R[1]=0 caused snaking in AWSIM).
    assert cfg["mpc"]["R"][1] >= 1e7


def test_practice_config_is_dom_fast_and_never_waits_for_topic():
    cfg = _load("practice_config.yaml")
    ref = cfg["reference_path"]
    # update_by_topic=false: startup never blocks on a trajectory topic.
    assert ref["update_by_topic"] is False
    assert ref["circular_csv"] is True
    mpc = cfg["mpc"]
    assert mpc["v_max"] == 30.0
    assert mpc["ay_max"] == 11.5
    assert mpc["a_max"] == 1.2
    assert mpc["steer_rate_max"] == 0.50
    assert mpc["wp_id_offset"] == 0


def _arg_default(path, name):
    for el in ET.parse(path).getroot().iter("arg"):
        if el.get("name") == name:
            return el.get("default")
    return None


def test_launch_defaults_cover_gate_challenges():
    # Evaluator launch chain is kept in its proven Oct 10 form: no
    # practice_mode selection there (solo practice uses the standalone
    # mpc_controller.launch.py). Custom eval/let constructs in this chain
    # coincided with platform launch failures in Dec 2026 - keep it plain.
    for rel in ("aichallenge_submit.launch.xml", "reference.launch.xml", "control/mpc.launch.xml"):
        assert _arg_default(LAUNCH_DIR / rel, "practice_mode") is None, rel
    # Obstacle avoidance defaults on (mpc.launch.xml gate path).
    assert _arg_default(LAUNCH_DIR / "control/mpc.launch.xml", "use_obstacle_avoidance") == "true"
    # Control path consistency: MPC remaps to the nominal topic IFF the
    # stuck-recovery relay node is launched. Either pair works (sample:
    # neither; Dom V2: both); a mismatch strands control with no
    # publisher to /control/command/control_cmd (Dec 17 failure mode).
    mpc_text = (LAUNCH_DIR / "control/mpc.launch.xml").read_text()
    ref_text = (LAUNCH_DIR / "reference.launch.xml").read_text()
    assert ("/control/command/nominal_control_cmd" in mpc_text) == \
        ("stuck_recovery_controller_node" in ref_text)
    assert "raceline_awsim_30km" in ref_text


def test_ref_vel_dom_alignment_and_caps():
    dom = _load("ref_vel_dom.yaml")["ref_vel_configulator"]
    gate = _load("ref_vel.yaml")["ref_vel_configulator"]
    # Same wp_id section boundaries as ref_vel.yaml (indexed into the
    # circular_csv path); only the values are raised.
    assert [s["wp_id"] for s in dom.values()] == [s["wp_id"] for s in gate.values()]
    by_wp = {s["wp_id"]: s["ref_vel"] for s in dom.values()}
    assert max(by_wp.values()) == 30.0
    assert by_wp[155] == 28.0 and by_wp[265] == 28.0 and by_wp[320] == 28.0
    assert by_wp[30] == 30.0 and by_wp[335] == 30.0
