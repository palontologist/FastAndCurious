"""Unit tests for /aichallenge/objects parsing (pure Python, no rclpy).

Payload layout per the official interface spec: Float64MultiArray with
data[N*4+0]=x, [N*4+1]=y, [N*4+2]=z, [N*4+3]=radius per object.
"""

from multi_purpose_mpc_ros.core.map import obstacles_from_flat_array


def test_parses_quads():
    data = [89614.6, 43164.4, 0.0, 0.5, 89600.0, 43100.0, 1.2, 2.0]
    obs = obstacles_from_flat_array(data)
    assert len(obs) == 2
    assert (obs[0].cx, obs[0].cy, obs[0].radius) == (89614.6, 43164.4, 0.5)
    assert (obs[1].cx, obs[1].cy, obs[1].radius) == (89600.0, 43100.0, 2.0)


def test_drops_invalid_and_partial():
    data = [
        1.0, 2.0, 0.0, 0.5,          # valid
        float("nan"), 2.0, 0.0, 0.5,  # non-finite x
        1.0, 2.0, 0.0, -1.0,          # negative radius
        1.0, 2.0, 0.0, 0.0,           # zero radius
        9.0, 9.0,                    # trailing partial quad
    ]
    obs = obstacles_from_flat_array(data)
    assert len(obs) == 1
    assert (obs[0].cx, obs[0].cy, obs[0].radius) == (1.0, 2.0, 0.5)


def test_empty():
    assert obstacles_from_flat_array([]) == []
