"""Impulse broadphase validation: brute-force coverage, weak refs, rebuild.

Converted from the original script-style suite (26 checks). Targets
``SpatialHash`` internals (cached AABBs, dict buckets, weak references) from
the outside; runs at several cell sizes and with negative coordinates.
"""
import gc
import math
import random

import pytest

import impulse
from impulse import Box, Circle, Space


def overlaps(body, aabb):
    left, bottom, right, top = body.aabb
    return (left < aabb[2] and right > aabb[0]
            and top > aabb[1] and bottom < aabb[3])


def _pair(a, b):
    """Identity-based, order-independent key for a body pair."""
    a_id, b_id = id(a), id(b)
    return (a_id, b_id) if a_id <= b_id else (b_id, a_id)


def event_pairs(space):
    """Tracked-contact pairs from one step: (pair key, phase, sensor)."""
    return {(_pair(e.a, e.b), e.phase, e.sensor) for e in space.events}


# --- query_aabb matches brute force at every cell size ------------------------

@pytest.mark.parametrize("cell", (16, 32, 64, 128, 256))
def test_query_aabb_matches_brute_force(cell):
    rnd = random.Random(1000 + cell)
    space = Space(cell_size=cell)
    static = [Box(rnd.uniform(-400, 400), rnd.uniform(-400, 400),
                  rnd.uniform(2, 60), rnd.uniform(2, 60),
                  mass=None, type="wall") for _ in range(40)]
    sensors = [Circle(rnd.uniform(1000, 1400), rnd.uniform(1000, 1400),
                      rnd.uniform(2, 30), mass=None, sensor=True, type="zone")
               for _ in range(15)]
    dynamic = [Circle(2000 + (i % 8) * 40, 2000 + (i // 8) * 40, 3, mass=1,
                      type="ball") for i in range(32)]
    space.add(*static, *sensors, *dynamic)
    space.step()  # populates the dynamic hash; nothing overlaps, nobody moved

    for _ in range(300):
        q = (rnd.uniform(-600, 2800), rnd.uniform(-600, 2800), 0, 0)
        q = (q[0], q[1], q[0] + rnd.uniform(1, 250), q[1] + rnd.uniform(1, 250))
        expected = ({b for b in static if overlaps(b, q)}
                    | {b for b in sensors if overlaps(b, q)})
        assert space.query_aabb(q) == expected
        expected_all = expected | {b for b in dynamic if overlaps(b, q)}
        assert space.query_aabb(q, dynamic=True) == expected_all


# --- sensors, triggers and report=True are all found --------------------------

def _build_coverage_scene(cell_size):
    """Sensors, zones and report=True bodies in one space (seeded RNG)."""
    rnd = random.Random(7)
    space = Space(cell_size=cell_size)
    sensors = [Circle(rnd.uniform(-100, 500), rnd.uniform(-100, 500),
                      rnd.uniform(8, 40), mass=None, sensor=True, type="zone")
               for _ in range(12)]
    sensors += [Box(rnd.uniform(-100, 500), rnd.uniform(-100, 500),
                    rnd.uniform(8, 40), rnd.uniform(8, 40),
                    mass=None, sensor=True, type="zone") for _ in range(8)]
    # A body-sized sensor that spans many cells:
    big_sensor = Box(-250, -250, 500, 500, mass=None, sensor=True, type="bigzone")
    dyn = [Circle(rnd.uniform(-100, 500), rnd.uniform(-100, 500),
                  rnd.uniform(2, 10), mass=1, type="ball") for _ in range(40)]
    zoned = [Circle(rnd.uniform(-100, 500), rnd.uniform(-100, 500),
                    rnd.uniform(2, 8), mass=1, type="npc",
                    trigger=rnd.uniform(4, 30)) for _ in range(8)]
    report_static = Box(-30, -500, 20, 20, mass=None, type="solid", report=True)
    report_dyn = Circle(-20, -490, 6, mass=1, type="crate", report=True)
    space.add(*sensors, big_sensor, *dyn, *zoned, report_static, report_dyn)
    space.step()
    return space, sensors, big_sensor, dyn, zoned, report_static, report_dyn


def _expected_sensor_zone_pairs(sensors, big_sensor, dyn, zoned):
    """Brute-force expected sensor/zone pairs, from the bodies' live shapes."""
    all_sensors = sensors + [big_sensor]
    expected = set()
    for body in dyn + zoned:
        for sensor in all_sensors:
            if impulse._detect(body, sensor) is not None:
                expected.add((_pair(body, sensor), "begin", True))
    for body in zoned:
        for other in dyn + zoned:
            if other is body:
                continue
            if other.trigger and id(other) < id(body):
                continue
            if impulse._detect_zone(body, other, body.trigger) is not None:
                expected.add((_pair(body, other), "begin", True))
    return expected


def test_sensor_zone_and_report_coverage():
    (space, sensors, big_sensor, dyn, zoned,
     report_static, report_dyn) = _build_coverage_scene(48)
    expected = _expected_sensor_zone_pairs(sensors, big_sensor, dyn, zoned)
    got = {pair for pair in event_pairs(space) if pair[2]}
    missing = expected - got
    extra = got - expected
    assert not missing, f"missed {len(missing)} sensor/zone contacts"
    assert not extra, f"invented {len(extra)} sensor/zone contacts"
    assert any(_pair(e.a, e.b) == _pair(report_static, report_dyn)
               for e in space.events), "report=True solid contact not found"


def test_sensor_zone_coverage_is_cell_size_independent():
    # The same bodies at a much smaller cell size: the big sensor spans many
    # cells, so this exercises duplicate-hit deduplication.
    (space, sensors, big_sensor, dyn, zoned,
     report_static, report_dyn) = _build_coverage_scene(48)
    expected = _expected_sensor_zone_pairs(sensors, big_sensor, dyn, zoned)

    small = Space(cell_size=16)
    small.add(*sensors, big_sensor, *dyn, *zoned)
    small.step()
    assert not (expected - event_pairs(small))


# --- cell size does not change contact results at all ------------------------

def _contact_tags(cell):
    """Tagged contact pairs from a mixed sensor/zone/mover scene."""
    space = Space(cell_size=cell)
    bodies = []
    tags = {}
    big = Box(-250, -250, 500, 500, mass=None, sensor=True, type="big")
    bodies.append(big)
    for i in range(10):
        angle = 2 * math.pi * i / 10
        b = Circle(42 * math.cos(angle), 42 * math.sin(angle), 10, mass=1,
                   type="mover", trigger=25, tag=i)
        bodies.append(b)
        tags[id(b)] = ("mover", i)
    for i in range(10):
        b = Circle(80 * math.cos(2 * math.pi * i / 10),
                   80 * math.sin(2 * math.pi * i / 10), 25,
                   mass=None, sensor=True, type="zone", tag=i)
        bodies.append(b)
        tags[id(b)] = ("zone", i)
    tags[id(big)] = ("big", 0)
    space.add(*bodies)
    space.step()
    out = set()
    for event in space.events:
        a, b = sorted((tags[id(event.a)], tags[id(event.b)]), key=str)
        out.add((a, b, event.phase, event.sensor))
    return out


@pytest.mark.parametrize("cell", (16, 48, 64, 128, 256))
def test_contact_pairs_identical_across_cell_sizes(cell):
    reference = _contact_tags(32)
    assert _contact_tags(cell) == reference


# --- weak references: collected bodies disappear -----------------------------

def test_collected_bodies_leave_the_simulation():
    space = Space(cell_size=64)
    static = Box(0, 0, 10, 10, mass=None)
    sensor = Circle(50, 50, 5, mass=None, sensor=True)
    mover = Circle(5, 5, 2, mass=1)
    space.add(static, sensor, mover)
    assert space.query_aabb((0, 0, 5, 5)) == {static}

    del static
    gc.collect()
    assert space.query_aabb((0, 0, 5, 5)) == set()
    space.step()
    assert len(space.static_bodies) == 0 and space._static_count == 0

    del sensor
    gc.collect()
    space.step()
    assert space.query_aabb((50, 50, 55, 55)) == set()
    assert space._sensor_count == 0

    del mover
    gc.collect()
    assert space.query_aabb((0, 0, 200, 200), dynamic=True) == set()
    space.step()
    assert space.query_aabb((0, 0, 200, 200), dynamic=True) == set()


# --- move + rebuild, remove, re-add ------------------------------------------

def test_move_rebuild_remove_readd():
    space = Space(cell_size=64)
    wall = Box(0, 0, 10, 10, mass=None)
    space.add(wall)
    assert space.query_aabb((0, 0, 5, 5)) == {wall}

    wall.x = 500
    # Queries use the cached AABB until rebuilt.
    assert space.query_aabb((500, 0, 505, 5)) == set()
    space.rebuild()
    assert space.query_aabb((500, 0, 505, 5)) == {wall}
    assert space.query_aabb((0, 0, 5, 5)) == set()

    space.remove(wall)
    assert space.query_aabb((500, 0, 505, 5)) == set()
    space.add(wall)
    assert space.query_aabb((500, 0, 505, 5)) == {wall}


def test_large_body_is_removed_from_every_covered_cell():
    space = Space(cell_size=16)
    huge = Box(-200, -200, 400, 400, mass=None)
    space.add(huge)
    cells = [(x, y, x + 1, y + 1)
             for x in range(-200, 200, 37) for y in range(-200, 200, 37)]
    assert all(huge in space.query_aabb(c) for c in cells)
    space.remove(huge)
    assert all(not space.query_aabb(c) for c in cells)


# --- resolution clears penetration ------------------------------------------

def test_circle_vs_static_penetration_is_resolved():
    space = Space(cell_size=64)
    wall = Box(0, 0, 50, 50, mass=None)
    ball = Circle(55, 25, 10, mass=1)
    space.add(wall, ball)
    space.step()
    hit = impulse._detect(ball, wall)
    assert hit is None or hit[2] < 1e-9


def test_dynamic_pair_is_separated_to_exact_distance():
    space = Space(cell_size=64)
    a = Circle(0, 0, 10, mass=1)
    b = Circle(15, 0, 10, mass=1)
    space.add(a, b)
    space.step()
    hit = impulse._detect(a, b)
    assert hit is None or hit[2] < 1e-9
    assert abs((a.x - b.x) ** 2 + (a.y - b.y) ** 2 - 20 ** 2) < 1e-6
