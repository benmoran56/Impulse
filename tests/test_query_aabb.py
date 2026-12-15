"""Impulse suite: geometry, registries, query_aabb, contact tracking, zones,
integration.

Converted from the original script-style suite (34 checks). Every expected
value is traced from impulse.py itself; bodies are always held by named
references -- the Space holds them weakly.
"""
import gc

import impulse


# --- Geometry / constructor ------------------------------------------------

def test_box_aabb_and_from_aabb():
    assert impulse.Box(10, 20, 4, 6).aabb == (10, 20, 14, 26)
    assert impulse.Box.from_aabb((1, 2, 9, 6)).aabb == (1, 2, 9, 6)


def test_circle_aabb():
    assert impulse.Circle(5, 5, 3).aabb == (2, 2, 8, 8)


def test_static_sentinel_and_tags():
    static_box = impulse.Box(0, 0, 1, 1, mass=None)
    tagged = impulse.Circle(0, 0, 1, type="wall", tag=7)
    assert static_box.mass is None
    assert tagged.type == "wall" and tagged.tag == 7


# --- Registries ------------------------------------------------------------

def test_add_classifies_bodies():
    s = impulse.Space()
    dyn = impulse.Circle(0, 0, 4)
    sens = impulse.Box(0, 0, 4, 4, sensor=True)
    stat = impulse.Box(0, 0, 4, 4, mass=None)
    s.add(dyn)
    s.add(sens, stat)
    assert dyn in s.bodies and sens in s.sensors and stat in s.static_bodies


def test_remove_unregisters():
    s = impulse.Space()
    dyn = impulse.Circle(0, 0, 4)
    sens = impulse.Box(0, 0, 4, 4, sensor=True)
    stat = impulse.Box(0, 0, 4, 4, mass=None)
    s.add(dyn, sens, stat)
    s.remove(sens, stat)
    assert sens not in s.sensors and stat not in s.static_bodies
    assert dyn in s.bodies


def test_clear_empties_registries_and_events():
    s = impulse.Space()
    sensor = impulse.Box(0, 0, 5, 5, mass=None, sensor=True)
    mover = impulse.Circle(7, 3, 4)
    s.add(sensor, mover)
    s.step()
    had_events = bool(s.events)
    s.clear()
    assert had_events
    assert not s.bodies and not s.sensors and not s.static_bodies
    assert s.events == []


def test_space_holds_bodies_weakly():
    s = impulse.Space()
    ghost = impulse.Circle(0, 0, 4)
    s.add(ghost)
    del ghost
    gc.collect()
    assert len(s.bodies) == 0


# --- query_aabb ------------------------------------------------------------

def test_query_finds_overlapping_static():
    s = impulse.Space(cell_size=64)
    wall = impulse.Box(0, 0, 10, 10, mass=None)  # (0, 0, 10, 10)
    s.add(wall)
    assert s.query_aabb((2, 2, 4, 4)) == {wall}


def test_query_exact_boundary_is_not_a_hit():
    s = impulse.Space(cell_size=64)
    wall = impulse.Box(0, 0, 10, 10, mass=None)
    trig = impulse.Box(8, 8, 4, 4, mass=None, sensor=True)  # (8, 8, 12, 12)
    s.add(wall, trig)
    hits = s.query_aabb((10, 2, 20, 14))
    assert wall not in hits and trig in hits


def test_query_dynamic_flag():
    s = impulse.Space(cell_size=64)
    mover = impulse.Circle(40, 40, 3)
    s.add(mover)
    # The dynamic hash is rebuilt by step; queries read its last state.
    s.step()
    assert mover not in s.query_aabb((36, 36, 44, 44))
    assert mover in s.query_aabb((36, 36, 44, 44), dynamic=True)


def test_query_whole_grid_returns_each_static_once():
    s = impulse.Space(cell_size=64)
    wall = impulse.Box(0, 0, 10, 10, mass=None)
    trig = impulse.Box(8, 8, 4, 4, mass=None, sensor=True)
    other = impulse.Box(30, 30, 5, 5, mass=None)
    spanner = impulse.Box(60, 60, 8, 8, mass=None)  # crosses cells
    s.add(wall, trig, other, spanner)
    assert s.query_aabb((-10, -10, 200, 200)) == {wall, trig, other, spanner}


def test_rebuild_reindexes_moved_static():
    s = impulse.Space(cell_size=64)
    other = impulse.Box(30, 30, 5, 5, mass=None)
    s.add(other)
    other.x = 200
    s.rebuild()
    assert s.query_aabb((29, 29, 37, 37)) == set()
    assert other in s.query_aabb((198, 28, 208, 38))


# --- Step: response and quietness -----------------------------------------

def test_solid_contact_resolved_but_not_reported():
    s = impulse.Space()
    wall = impulse.Box(0, 0, 10, 10, mass=None)
    ball = impulse.Circle(12, 5, 4)  # depth 2 into wall
    s.add(wall, ball)
    s.step()
    assert abs(ball.x - 14) < 1e-9 and s.events == []


def test_resting_at_exact_boundary_stays_put_and_quiet():
    s = impulse.Space()
    wall = impulse.Box(0, 0, 10, 10, mass=None)
    ball = impulse.Circle(12, 5, 4)
    s.add(wall, ball)
    s.step()
    s.step()
    assert ball.x == 14 and s.events == []


def test_report_solid_contact_records_fields():
    s = impulse.Space()
    wall = impulse.Box(0, 0, 10, 10, mass=None)
    ball = impulse.Circle(12, 5, 4, report=True)
    s.add(wall, ball)
    s.step()
    assert len(s.events) == 1
    contact = s.events[0]
    assert contact.phase == "begin" and not contact.sensor
    assert contact.a is ball and contact.b is wall
    assert abs(contact.depth - 2) < 1e-9
    assert abs(contact.nx - 1.0) < 1e-9 and abs(contact.ny) < 1e-9


# --- Sensor phases: begin / stay / end -------------------------------------

def test_sensor_begin_stay_end():
    s = impulse.Space()
    sensor = impulse.Box(20, 0, 10, 10, mass=None, sensor=True)
    mover = impulse.Circle(18, 5, 4)
    mover.velx = 1
    s.add(sensor, mover)
    s.step()
    # The sensor never moves the mover, even while it reports it.
    assert mover.x == 19
    assert len(s.events) == 1 and s.events[0].sensor
    assert s.events[0].phase == "begin"

    s.step()
    assert len(s.events) == 1 and s.events[0].phase == "stay"

    mover.x = 0
    s.step()
    ended = [e for e in s.events if e.phase == "end"]
    s.step()
    assert len(ended) == 1 and ended[0].sensor and s.events == []


# --- Tracking rules --------------------------------------------------------

def test_untracked_dynamic_pair_resolves_quietly():
    s = impulse.Space()
    c1 = impulse.Circle(0, 0, 5)
    c2 = impulse.Circle(7, 0, 5)
    s.add(c1, c2)
    s.step()
    assert abs(c1.x + 1.5) < 1e-9 and s.events == []


def test_report_true_works_from_either_side():
    for reporter in ("a", "b"):
        s = impulse.Space()
        c1 = impulse.Circle(0, 0, 5, report=(reporter == "a"))
        c2 = impulse.Circle(7, 0, 5, report=(reporter == "b"))
        s.add(c1, c2)
        s.step()
        assert len(s.events) == 1 and s.events[0].phase == "begin"


def test_remove_silences_a_pair_without_an_end_event():
    s = impulse.Space()
    sensor = impulse.Box(20, 0, 10, 10, mass=None, sensor=True)
    mover = impulse.Circle(18, 5, 4)
    s.add(sensor, mover)
    s.step()
    s.remove(mover)
    s.step()
    assert s.events == []


# --- Proximity zones -------------------------------------------------------

def test_zone_begin_stay_exit():
    s = impulse.Space()
    zoned = impulse.Circle(0, 0, 4, trigger=10, type="npc", tag=3)
    walker = impulse.Circle(0, 20, 4)
    s.add(zoned, walker)
    s.step()
    assert s.events == [], "outside the zone is quiet"

    walker.y = 15
    s.step()
    assert len(s.events) == 1
    zone = s.events[0]
    assert zone.sensor and zone.phase == "begin"
    assert zone.a is zoned and zone.a.type == "npc" and zone.a.tag == 3

    s.step()
    assert len(s.events) == 1 and s.events[0].phase == "stay"

    walker.y = 40
    s.step()
    ended = [e for e in s.events if e.phase == "end"]
    s.step()
    assert len(ended) == 1 and ended[0].sensor and s.events == []


def test_mutual_zone_pair_reports_once():
    s = impulse.Space()
    a = impulse.Circle(0, 0, 4, trigger=10)
    b = impulse.Circle(0, 15, 4, trigger=10)
    s.add(a, b)
    s.step()
    assert len(s.events) == 1


def test_zone_and_solid_contact_tracked_separately():
    s = impulse.Space()
    a = impulse.Circle(0, 0, 5, trigger=10, report=True)
    b = impulse.Circle(0, 8, 5)
    s.add(a, b)
    s.step()
    assert len(s.events) == 2 and {e.sensor for e in s.events} == {False, True}

    s.step()
    stay = [e for e in s.events if e.phase == "stay"]
    end = [e for e in s.events if e.phase == "end"]
    assert len(s.events) == 2 and len(stay) == 1 and stay[0].sensor
    assert len(end) == 1 and not end[0].sensor


# --- Integration -----------------------------------------------------------

def test_drag_is_retained_fraction():
    s = impulse.Space(drag=0.5)
    c = impulse.Circle(0, 0, 4)
    c.velx = 8
    s.add(c)
    s.step()
    one = c.x, c.velx
    s.step()
    assert abs(one[0] - 8) < 1e-9 and abs(one[1] - 4) < 1e-9
    assert abs(c.x - 12) < 1e-9 and abs(c.velx - 2) < 1e-9


def test_default_drag_consumes_velocity_after_one_step():
    s = impulse.Space()
    c = impulse.Circle(0, 0, 4)
    c.velx = 5
    s.add(c)
    s.step()
    s.step()
    assert c.x == 5 and c.velx == 0


def test_gravity_applies_after_move_and_clamps_at_terminal():
    s = impulse.Space(gravity=1, drag=1)
    body = impulse.Circle(0, 0, 4, mass=1)
    s.add(body)
    s.step()
    # Position moves with the pre-gravity velocity (y stays 0 on the first
    # step); gravity is then applied to velocity.
    assert body.y == 0 and body.vely == -1
    # vely accumulates under gravity until the terminal clamp (-gravity * 8)
    # holds it at -8.
    for _ in range(8):
        s.step()
    assert body.vely == -8


def test_gravity_is_mass_independent():
    s = impulse.Space(gravity=1, drag=1)
    light = impulse.Circle(0, 0, 4, mass=1)
    heavy = impulse.Circle(100, 0, 4, mass=1000)
    s.add(light, heavy)
    s.step()
    # Free-fall acceleration is mass-independent: both gain the same velocity.
    assert light.vely == -1 and heavy.vely == -1


def test_gravity_zero_applies_no_terminal_clamp():
    s = impulse.Space(gravity=0, drag=1)
    faller = impulse.Circle(0, 0, 4)
    faller.vely = -50
    s.add(faller)
    s.step()
    assert faller.y == -50 and faller.vely == -50
