"""Contact-event API coverage beyond the original suites.

Guards the additions to the library API (``step()`` returning the events
list, ``Contact.other()``) and the event-path invariants that the
``record()`` optimization must preserve: a mutually zoned pair reports
exactly once per step, and its begin/stay/end edges stay symmetric.
"""
import impulse


def test_step_returns_the_events_list():
    s = impulse.Space()
    sensor = impulse.Box(0, 0, 10, 10, mass=None, sensor=True)
    mover = impulse.Circle(5, 5, 4)
    s.add(sensor, mover)
    events = s.step()
    assert events is s.events
    assert len(events) == 1 and events[0].phase == "begin"


def test_events_are_rebuilt_every_step():
    s = impulse.Space()
    sensor = impulse.Box(0, 0, 10, 10, mass=None, sensor=True)
    mover = impulse.Circle(5, 5, 4)
    s.add(sensor, mover)
    first = s.step()
    second = s.step()
    assert first is not second
    assert len(second) == 1 and second[0].phase == "stay"


def test_contact_other_returns_the_partner():
    s = impulse.Space()
    sensor = impulse.Box(0, 0, 10, 10, mass=None, sensor=True)
    mover = impulse.Circle(5, 5, 4)
    s.add(sensor, mover)
    s.step()
    contact = s.events[0]
    assert contact.other(mover) is sensor
    assert contact.other(sensor) is mover
    assert contact.other(impulse.Circle(0, 0, 1)) is None


def _pair_key(a, b):
    a_id, b_id = id(a), id(b)
    return (a_id, b_id) if a_id <= b_id else (b_id, a_id)


def test_mutual_zone_pair_reports_once_in_a_dense_crowd():
    # Regression guard for the record() optimization: in a dense, mutually
    # zoned crowd every overlapping pair must still produce exactly one
    # event, cross-checked against a brute-force zone scan.
    n_per_side = 6
    pitch = 14  # neighbours at 14 < zone reach 12 + 4; diagonals at ~19.8 outside
    s = impulse.Space(cell_size=64)
    bodies = []
    for i in range(n_per_side):
        for j in range(n_per_side):
            bodies.append(impulse.Circle(i * pitch, j * pitch, 4, mass=1,
                                         type="npc", trigger=8))
    s.add(*bodies)
    events = s.step()

    expected = 0
    for x, a in enumerate(bodies):
        for b in bodies[x + 1:]:
            if impulse._detect_zone(a, b, a.trigger) is not None:
                expected += 1
    assert expected > 0, "scene should produce zone overlaps"
    assert len(events) == expected

    keys = [(_pair_key(e.a, e.b)) for e in events]
    assert len(keys) == len(set(keys)), "a pair was reported twice"
    assert all(e.sensor for e in events)
    assert {e.phase for e in events} == {"begin"}


def test_mutual_zone_pair_symmetric_begin_stay_end():
    # Two zoned bodies approach, linger, then separate. Both would normally
    # report the pair, so each step must carry at most one event for it, and
    # the edges must fire exactly once: begin, stay..., end.
    # Zone geometry: reach = 10 + 4 + 4 = 18 between centers; solid contact
    # would need < 8, which never happens here, so only zone events fire.
    a = impulse.Circle(0, 0, 4, mass=1, trigger=10, type="a")
    b = impulse.Circle(0, 24, 4, mass=1, trigger=10, type="b")
    s = impulse.Space(drag=1.0)
    s.add(a, b)
    s.step()
    assert s.events == []

    a.vely = 2
    for _ in range(3):  # distances 22, 20, 18 -> touching at best, no overlap
        assert s.step() == []
    ev = s.step()  # center 16 -> begin
    assert len(ev) == 1 and ev[0].phase == "begin" and ev[0].sensor

    assert len(s.step()) == 1 and s.events[0].phase == "stay"  # center 14

    a.vely = -3
    assert len(s.step()) == 1 and s.events[0].phase == "stay"  # center 17
    ev = s.step()  # center 20 -> end
    assert len(ev) == 1 and ev[0].phase == "end" and ev[0].sensor
    assert s.step() == []


def test_step_dt_accumulates_fixed_substeps():
    # step(dt) runs floor(accumulated / FIXED_DT) substeps; velocities are in
    # "per step" units, so a 2*FIXED_DT call advances a body two steps.
    s = impulse.Space(drag=1)
    body = impulse.Circle(0, 0, 4, mass=1)
    body.vely = -1
    s.add(body)
    s.step(impulse.FIXED_DT)        # exactly one substep
    assert body.y == -1
    s.step(2 * impulse.FIXED_DT)    # exactly two substeps
    assert body.y == -3


def test_step_dt_below_fixed_accumulates_without_moving():
    # A dt smaller than FIXED_DT runs no substep and returns no events, but
    # keeps the partial time; the next call completes the step.
    s = impulse.Space(drag=1)
    body = impulse.Circle(0, 0, 4, mass=1)
    body.vely = -1
    s.add(body)
    half = 0.5 * impulse.FIXED_DT
    assert s.step(half) == []       # below FIXED_DT: no substep, no events
    assert body.y == 0              # physics did not advance
    s.step(half)                    # accumulator now == FIXED_DT: one substep
    assert body.y == -1


def test_step_dt_begin_survives_early_substep_contact():
    # Net-change semantics: a pair that begins touching in an EARLY substep of
    # a multi-substep call must still report "begin" (not be lost to "stay").
    s = impulse.Space(drag=1)
    sensor = impulse.Circle(0, 0, 10, mass=None, sensor=True)
    mover = impulse.Circle(15, 0, 4, mass=1)
    mover.velx = -4
    s.add(sensor, mover)
    events = s.step(2 * impulse.FIXED_DT)  # enters during substep 1, stays in 2
    begins = [e for e in events if e.phase == "begin"]
    stays = [e for e in events if e.phase == "stay"]
    assert len(begins) == 1 and len(stays) == 0
