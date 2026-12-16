"""Unit tests for /aichallenge/objects parsing (pure Python, no rclpy).

Payload layout per the official interface spec: Float64MultiArray with
data[N*4+0]=x, [N*4+1]=y, [N*4+2]=z, [N*4+3]=radius per object.
"""

from multi_purpose_mpc_ros.core.map import (
    Obstacle,
    find_blocking_obstacle,
    find_obstacle_ahead,
    obstacles_from_flat_array,
    zone_entry_distance,
)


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


class _WP:
    def __init__(self, x, ub=3.0, lb=-3.0):
        self.x, self.y, self.psi = float(x), 0.0, 0.0
        self.ub, self.lb = ub, lb


class _Path:
    circular = True

    def __init__(self, n=40, ub=3.0, lb=-3.0):
        self.waypoints = [_WP(i, ub, lb) for i in range(n)]
        self.n_waypoints = n

    def get_waypoint(self, wp_id):
        return self.waypoints[wp_id % self.n_waypoints]


def test_blocking_stop_vs_overtake():
    path = _Path()  # 6 m corridor, straight along +x
    # Small centre obstacle: 2.5 m free on each side -> overtakeable.
    assert find_blocking_obstacle(path, 0, [Obstacle(cx=10.0, cy=0.0, radius=0.5)]) is None
    # Large centre obstacle: 0.5 m free each side -> blocked, stop.
    # Distance is to the first walked waypoint the obstacle blocks (its
    # radius reaches ahead of the centre), so it is <= centre distance.
    hit = find_blocking_obstacle(path, 0, [Obstacle(cx=10.0, cy=0.0, radius=2.5)])
    assert hit is not None and hit[1] == 2.5 and 0.0 < hit[0] <= 10.0
    # Side obstacle: full room on the other side -> not blocked.
    assert find_blocking_obstacle(path, 0, [Obstacle(cx=10.0, cy=2.8, radius=0.5)]) is None
    # Obstacle behind the car -> ignored.
    assert find_blocking_obstacle(path, 0, [Obstacle(cx=-5.0, cy=0.0, radius=2.5)]) is None


def test_zone_entry_and_obstacle_ahead():
    path = _Path()  # wps at x=0..39, y=0, corridor 6 m
    # Zone centred 20 m ahead, 10 m long along path (yaw 0 = along +x).
    hit = zone_entry_distance(path, 0, (20.0, 0.0, 0.0, 10.0, 6.0))
    assert hit is not None and hit[0] == 15.0 and hit[1] == 10.0
    # Zone off the path -> never entered.
    assert zone_entry_distance(path, 0, (20.0, 20.0, 0.0, 10.0, 6.0)) is None
    # Closest obstacle ahead (any size): first walked waypoint near it.
    ahead = find_obstacle_ahead(path, 0, [Obstacle(cx=10.0, cy=0.0, radius=0.5)])
    assert ahead is not None and ahead[1] == 0.5 and 0.0 < ahead[0] <= 10.0
    assert find_obstacle_ahead(path, 0, [Obstacle(cx=10.0, cy=30.0, radius=0.5)]) is None


def test_blocking_in_narrow_corridor():
    path = _Path(ub=1.2, lb=-1.2)  # 2.4 m corridor
    # Even a small centre obstacle leaves < vehicle width beside it.
    hit = find_blocking_obstacle(path, 0, [Obstacle(cx=10.0, cy=0.0, radius=0.5)])
    assert hit is not None and hit[1] == 0.5 and 0.0 < hit[0] <= 10.0
