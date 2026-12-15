from __future__ import annotations

import math as _math

from math import floor as _floor
from weakref import WeakSet as _WeakSet, ref as _ref
from typing import NamedTuple

_BOX = 0
_CIRCLE = 1

#: Fixed simulation timestep in seconds. ``step(dt=...)`` runs this many
#: substeps per unit of accumulated real time; ``step()`` (no dt) runs one.
FIXED_DT = 1.0 / 60.0


#: A single contact reported by :meth:`Space.step` (see ``Space.events``).
#:
#: ``a`` and ``b`` are the two bodies (the normal points from ``b`` toward
#: ``a``), ``depth`` is the penetration, ``sensor`` is True when a non-solid
#: body was involved and ``phase`` is one of ``"begin"``, ``"stay"`` or
#: ``"end"``.
#:
#: Only *tracked* pairs are reported: sensors always report (so triggers are
#: visible), as do a body's ``trigger`` zone and any pair a solid body opts into
#: with ``report = True``. Plain solid contacts are still resolved, they just do
#: not produce events.

class Contact(NamedTuple):
    a: Body
    b: Body
    nx: float
    ny: float
    depth: float
    sensor: bool
    phase: str

    def other(self, body):
        """Return the other body in this contact, or ``None`` if ``body`` is not part of it."""
        if self.a is body:
            return self.b
        if self.b is body:
            return self.a
        return None


class Body:
    """Shared state for every impulse body.

    A shape knows its ``mass``, its ``type`` tag and how it takes part in
    collisions; the concrete subclasses (:class:`Box`, :class:`Circle`) add the
    geometry. ``aabb`` and ``center`` are derived from that geometry.

    ``mass`` is either a positive number (a dynamic, movable body) or ``None``
    (a static, immovable body). Static bodies are never integrated and are
    resolved against dynamic ones; only their ``aabb`` matters.

    Bodies use ``__slots__``: keep any extra per-body state in the caller's own
    structures (or in ``tag``), not as ad-hoc attributes.
    """

    __slots__ = ('mass', 'velx', 'vely', 'sensor', 'type', 'tag', 'report', 'trigger', '__weakref__')
    #: Which detection function to use (``_BOX``/``_CIRCLE``).
    typeid = None

    def __init__(self, mass=1, *, sensor=False, type=None, tag=None, report=False, trigger=0):
        self.mass = mass
        self.velx = 0
        self.vely = 0
        #: A sensor is never solid: it reports overlaps but is neither moved nor
        #: moved by anything (its ``mass`` is therefore irrelevant).
        self.sensor = sensor
        #: Opaque, caller-owned name (e.g. ``"wall"``, ``"npc"``). Impulse
        #: never interprets it; it is exposed on the bodies in ``Space.events``.
        self.type = type
        #: Opaque, optional caller-owned id (e.g. an entity number). Impulse
        #: never interprets it; it is exposed on the bodies in ``Space.events``.
        self.tag = tag
        #: Opt in to contact reporting. Solid contacts involving this body are
        #: only reported when True; sensors always report.
        self.report = report
        #: Extra distance beyond this body's own shape, forming a non-solid
        #: proximity zone: any *dynamic* body whose shape comes within
        #: ``trigger`` of this one is reported as a sensor contact each
        #: ``step``. The zone is derived from the body's live position, so it
        #: needs no separate object and dies with the body. Meaningful only for
        #: dynamic bodies; a static body's zone is simply a larger sensor.
        self.trigger = trigger

    @property
    def aabb(self) -> tuple[float, float, float, float]:
        raise NotImplementedError

    @property
    def center(self):
        """Center point of the bounding box as ``(x, y)``."""
        left, bottom, right, top = self.aabb
        return left + (right - left) / 2, bottom + (top - bottom) / 2

    def __repr__(self) -> str:
        return f"{self.__class__.__name__}(mass={self.mass}, type={self.type})"


class Box(Body):
    __slots__ = ('x', 'y', 'width', 'height')
    typeid = _BOX

    def __init__(self, x, y, width, height, mass=1, *, sensor=False, type=None, tag=None, report=False, trigger=0):
        super().__init__(mass=mass, sensor=sensor, type=type, tag=tag, report=report, trigger=trigger)
        self.x = x
        self.y = y
        self.width = width
        self.height = height

    @classmethod
    def from_aabb(cls, aabb, mass=1, *, sensor=False, type=None, tag=None, report=False, trigger=0):
        """Build a box from axis-aligned bounding box values."""
        l, b, r, t = aabb
        return cls(l, b, r - l, t - b, mass, sensor=sensor, type=type, tag=tag, report=report, trigger=trigger)

    @property
    def aabb(self):
        return self.x, self.y, self.x + self.width, self.y + self.height


class Circle(Body):
    __slots__ = ('x', 'y', 'radius')
    typeid = _CIRCLE

    def __init__(self, x, y, radius, mass=1, *, sensor=False, type=None, tag=None, report=False, trigger=0):
        super().__init__(mass=mass, sensor=sensor, type=type, tag=tag, report=report, trigger=trigger)
        self.x = x
        self.y = y
        self.radius = radius

    @property
    def aabb(self):
        r = self.radius
        return self.x - r, self.y - r, self.x + r, self.y + r


def _share(bodya, bodyb):
    """Split a penetration between two dynamic bodies by inverse mass."""
    inv_a = 1.0 / bodya.mass
    inv_b = 1.0 / bodyb.mass
    total = inv_a + inv_b
    return inv_a / total, inv_b / total


def _contact_circle_circle(bodya, bodyb):
    """Penetration test for two circles (does not move anything).

    Returns ``(nx, ny, depth)`` where the normal points from ``bodyb`` toward
    ``bodya`` and ``depth`` is the overlap (>= 0), or ``None``.
    """
    dx = bodya.x - bodyb.x
    dy = bodya.y - bodyb.y
    rr = bodya.radius + bodyb.radius
    d2 = dx * dx + dy * dy
    if d2 > rr * rr:
        return None
    distance = _math.sqrt(d2)
    if distance > 0:
        nx = dx / distance
        ny = dy / distance
    else:
        nx, ny = 1.0, 0.0
    return nx, ny, rr - distance


def _contact_circle_box(circle, box):
    """Penetration test for a circle against a box (does not move anything).

    Returns ``(nx, ny, depth)`` where the normal points from ``box`` toward
    ``circle`` and ``depth`` is the overlap (>= 0), or ``None``.
    """
    cx = circle.x
    cy = circle.y
    radius = circle.radius
    l = box.x
    b = box.y
    r = l + box.width
    t = b + box.height
    px = l if cx < l else (r if cx > r else cx)
    py = b if cy < b else (t if cy > t else cy)
    dx = cx - px
    dy = cy - py
    d2 = dx * dx + dy * dy
    if d2 > radius * radius:
        return None
    if d2 > 0:
        distance = _math.sqrt(d2)
        nx = dx / distance
        ny = dy / distance
        push = radius - distance
    else:
        # Degenerate: the circle center sits exactly on the closest point.
        nx, ny, push = 1.0, 0.0, radius
    return nx, ny, push


def _contact_box_box(bodya, bodyb):
    """Penetration test for two boxes (does not move anything).

    Returns ``(nx, ny, depth)`` where the normal points from ``bodyb`` toward
    ``bodya`` along the axis of least separation, or ``None``.
    """
    aleft = bodya.x
    abottom = bodya.y
    aright = aleft + bodya.width
    atop = abottom + bodya.height
    bleft = bodyb.x
    bbottom = bodyb.y
    bright = bleft + bodyb.width
    btop = bbottom + bodyb.height
    if not (bleft < aright and bright > aleft
            and btop > abottom and bbottom < atop):
        return None
    x_overlap = (aright if aright < bright else bright) - (aleft if aleft > bleft else bleft)
    y_overlap = (atop if atop < btop else btop) - (abottom if abottom > bbottom else bbottom)
    if x_overlap < y_overlap:
        if aleft + aright >= bleft + bright:
            return 1.0, 0.0, x_overlap
        return -1.0, 0.0, x_overlap
    if abottom + atop >= bbottom + btop:
        return 0.0, 1.0, y_overlap
    return 0.0, -1.0, y_overlap


def _detect(bodya, bodyb):
    """Shape-dispatched, non-mutating contact test.

    Returns ``(nx, ny, depth)`` with the normal pointing from ``bodyb`` toward
    ``bodya``, or ``None``. Used for reporting sensor overlaps.
    """
    if bodya.typeid == _CIRCLE:
        if bodyb.typeid == _CIRCLE:
            return _contact_circle_circle(bodya, bodyb)
        return _contact_circle_box(bodya, bodyb)
    if bodyb.typeid == _CIRCLE:
        hit = _contact_circle_box(bodyb, bodya)
        if hit is None:
            return None
        nx, ny, depth = hit
        return -nx, -ny, depth
    return _contact_box_box(bodya, bodyb)


def _grow(aabb, distance):
    """Expand an AABB uniformly by ``distance`` on every side."""
    left, bottom, right, top = aabb
    return left - distance, bottom - distance, right + distance, top + distance


# Scratch shapes reused when testing a body's zone (its shape grown by
# ``trigger``), so reporting a zone never allocates. Only the attributes
# ``_detect`` reads for the shape's own ``typeid`` are ever set.
_zone_circle = Circle(0, 0, 0, mass=None)
_zone_box = Box(0, 0, 0, 0, mass=None)


def _detect_zone(body, other, trigger):
    """Contact test for ``body``'s zone (its shape grown by ``trigger``).

    The zone is ``body``'s own shape extended by ``trigger`` on every side: a
    circle grows a larger circle, a box a larger box. Returns ``(nx, ny,
    depth)`` with the normal pointing from ``other`` toward the zone, or
    ``None`` when they do not overlap.
    """
    if body.typeid == _CIRCLE:
        zone = _zone_circle
        zone.x = body.x
        zone.y = body.y
        zone.radius = body.radius + trigger
    else:
        zone = _zone_box
        left, bottom, right, top = body.aabb
        zone.x = left - trigger
        zone.y = bottom - trigger
        zone.width = right - left + 2 * trigger
        zone.height = top - bottom + 2 * trigger
    return _detect(zone, other)


class SpatialHash:
    """Uniform-grid broadphase spatial hash.

    Every body is bucketed into each grid cell its AABB overlaps. A bucket maps
    a body id to ``(ref, left, bottom, right, top)``: the AABB is cached at
    insertion, so a query filters candidates with plain float comparisons and
    only follows the reference for actual hits.

    Buckets hold weak references, so a body that loses its last strong
    reference disappears from the broadphase: ``Space`` never keeps a body
    alive.
    """

    def __init__(self, cell_size=64):
        self.cell_size = cell_size
        self.buckets = {}
        self._hits = set()
        self.clear = self.buckets.clear

    def _hash(self, x, y):
        """Normalize a point to a cell coordinate."""
        size = self.cell_size
        return _floor(x / size), _floor(y / size)

    def _cells(self, aabb):
        """Return the ``(i0, j0, i1, j1)`` cell range covered by ``aabb``."""
        left, bottom, right, top = aabb
        size = self.cell_size
        return _floor(left / size), _floor(bottom / size), _floor(right / size), _floor(top / size)

    def insert(self, body, aabb=None):
        """Insert one body into every cell its AABB overlaps."""
        if aabb is None:
            aabb = body.aabb
        left, bottom, right, top = aabb
        size = self.cell_size
        i0 = _floor(left / size)
        j0 = _floor(bottom / size)
        i1 = _floor(right / size)
        j1 = _floor(top / size)
        buckets = self.buckets
        entry = (_ref(body), left, bottom, right, top)
        key = id(body)
        if i0 == i1 and j0 == j1:
            # Most bodies fit inside one cell; skip the nested range machinery.
            cell = (i0, j0)
            bucket = buckets.get(cell)
            if bucket is None:
                buckets[cell] = {key: entry}
            else:
                bucket[key] = entry
            return
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                cell = (i, j)
                bucket = buckets.get(cell)
                if bucket is None:
                    bucket = {}
                    buckets[cell] = bucket
                bucket[key] = entry

    def insert_bodies(self, bodies):
        """Insert one or more bodies into every cell their AABB overlaps."""
        insert = self.insert
        for body in bodies:
            insert(body)

    def remove_body(self, body):
        """Remove a body from the cells its AABB overlaps.

        Best-effort: it uses the body's *current* AABB, so callers that have
        moved a body should ``rebuild()`` afterward. Missing cells are ignored.
        """
        left, bottom, right, top = body.aabb
        (i0, j0) = self._hash(left, bottom)
        (i1, j1) = self._hash(right, top)
        buckets = self.buckets
        key = id(body)
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                cell = (i, j)
                bucket = buckets.get(cell)
                if bucket is None:
                    continue
                bucket.pop(key, None)
                if not bucket:
                    del buckets[cell]

    def _fill_cells(self, out, aabb, i0, j0, i1, j1):
        """Add bodies in cells ``i0..i1``/``j0..j1`` whose AABB overlaps ``aabb``."""
        aleft, abottom, aright, atop = aabb
        buckets = self.buckets
        if i0 == i1 and j0 == j1:
            # Most bodies fit inside one cell; skip the nested range machinery.
            bucket = buckets.get((i0, j0))
            if bucket is None:
                return
            for ref, bleft, bbottom, bright, btop in bucket.values():
                if bleft < aright and bright > aleft and btop > abottom and bbottom < atop:
                    body = ref()
                    if body is not None:
                        out.add(body)
            return
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                bucket = buckets.get((i, j))
                if bucket is None:
                    continue
                for ref, bleft, bbottom, bright, btop in bucket.values():
                    if (bleft < aright and bright > aleft
                            and btop > abottom and bbottom < atop):
                        body = ref()
                        if body is not None:
                            out.add(body)

    def _fill_two(self, out, aabb, i0, j0, i1, j1, inner, iaabb):
        """One cell pass filling two candidate sets at once.

        Bodies whose cached AABB overlaps ``aabb`` go into ``out``; those whose
        cached AABB *also* strictly overlaps ``iaabb`` are added to ``inner``
        as well.  This lets a zoned body gather its (larger) zone candidates
        and its (tighter) solid-contact candidates from a single scan instead
        of paying for a second :meth:`_fill_cells`.  The strict-overlap test on
        ``iaabb`` is the same one ``_fill_cells`` uses, so ``inner`` is exactly
        the candidate set the legacy collision scan would have produced.
        """
        aleft, abottom, aright, atop = aabb
        ileft, ibottom, iright, itop = iaabb
        buckets = self.buckets
        if i0 == i1 and j0 == j1:
            bucket = buckets.get((i0, j0))
            if bucket is None:
                return
            for ref, bleft, bbottom, bright, btop in bucket.values():
                if bleft < aright and bright > aleft and btop > abottom and bbottom < atop:
                    body = ref()
                    if body is not None:
                        out.add(body)
                        if (bleft < iright and bright > ileft
                                and btop > ibottom and bbottom < itop):
                            inner.add(body)
            return
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                bucket = buckets.get((i, j))
                if bucket is None:
                    continue
                for ref, bleft, bbottom, bright, btop in bucket.values():
                    if bleft < aright and bright > aleft and btop > abottom and bbottom < atop:
                        body = ref()
                        if body is not None:
                            out.add(body)
                            if (bleft < iright and bright > ileft
                                    and btop > ibottom and bbottom < itop):
                                inner.add(body)

    def query_aabb(self, aabb):
        """Return the bodies whose AABB overlaps ``aabb`` (a set)."""
        hits = set()
        i0, j0, i1, j1 = self._cells(aabb)
        self._fill_cells(hits, aabb, i0, j0, i1, j1)
        return hits


class Space:
    def __init__(self, gravity=0, drag=0, cell_size=64):
        self.gravity = gravity
        # Only clamp vertical velocity when gravity is pulling down; with no
        # gravity the clamp would forbid downward motion entirely.
        self.terminal = -_math.inf if gravity == 0 else -gravity * 8
        self.drag = drag
        # Real-time accumulator for ``step(dt=...)``: fixed ``FIXED_DT``
        # substeps run as enough simulated time piles up. Unused by ``step()``.
        self._accumulator = 0.0

        # Space's registries and broadphase indexes hold bodies weakly: when
        # external references are lost, a body leaves the simulation.
        self.bodies = _WeakSet()
        self.static_bodies = _WeakSet()
        self.sensors = _WeakSet()

        # Contact reporting. ``events`` is rebuilt by every ``step`` with the
        # tracked contacts (sensors and any Body with ``report = True``; see
        # ``Contact``); ``_touching`` remembers the previous step's tracked
        # pairs so enter/exit edges can be derived.
        self.events = []
        self._touching = {}

        # Broadphase. Static bodies never move, so they are bucketed once;
        # dynamic bodies are re-bucketed every step. Sensors are non-solid
        # bodies: ``query_aabb`` finds them, but ``step`` never resolves them.
        self.cell_size = cell_size
        self._static_hash = SpatialHash(cell_size)
        self._sensor_hash = SpatialHash(cell_size)
        self._dynamic_hash = SpatialHash(cell_size)
        # Registry sizes at the last (re)build. When a body that only ``Space``
        # referenced weakly is collected, the persistent hashes still hold its
        # dead entry; a mismatch triggers one bulk rebuild at the next step.
        self._static_count = 0
        self._sensor_count = 0

    def add(self, *bodies):
        """Add bodies, classifying each as a sensor, static body or dynamic.

        A sensor is never solid; otherwise a ``mass`` of ``None`` makes the
        body static and a numeric one makes it dynamic. Bulk use, e.g. from an
        ECS query, is ``space.add(*bodies)``.
        """
        static = []
        sensors = []
        for body in bodies:
            if body.sensor:
                sensors.append(body)
            elif body.mass is None:
                static.append(body)
            else:
                self.bodies.add(body)
        if sensors:
            self.sensors.update(sensors)
            self._sensor_hash.insert_bodies(sensors)
        if static:
            self.static_bodies.update(static)
            self._static_hash.insert_bodies(static)
        self._static_count = len(self.static_bodies)
        self._sensor_count = len(self.sensors)

    def remove(self, *bodies):
        """Remove bodies from the registries and the broadphase."""
        if not bodies:
            return
        touching = self._touching
        if touching:
            bids = {id(body) for body in bodies}
            self._touching = {k: v for k, v in touching.items()
                              if k[0] not in bids and k[1] not in bids}
        for body in bodies:
            if body.sensor:
                self.sensors.discard(body)
                self._sensor_hash.remove_body(body)
            elif body.mass is None:
                self.static_bodies.discard(body)
                self._static_hash.remove_body(body)
            else:
                self.bodies.discard(body)
                self._dynamic_hash.remove_body(body)
        self._static_count = len(self.static_bodies)
        self._sensor_count = len(self.sensors)

    def clear(self):
        """Remove every body and empty the broadphase hashes."""
        self.bodies.clear()
        self.static_bodies.clear()
        self.sensors.clear()
        self._static_hash.clear()
        self._sensor_hash.clear()
        self._dynamic_hash.clear()
        self._touching.clear()
        self.events.clear()
        self._static_count = 0
        self._sensor_count = 0

    def query_aabb(self, aabb, dynamic=False):
        """Broadphase query: the bodies whose AABB overlaps ``aabb``.

        This is the spatial query that pairs with ``Space.events``: events
        report *contacts*, a query reports everything *near* a region whether
        it touches or not. By default, only static and sensor bodies are
        searched; pass ``dynamic=True`` to also include the moving bodies (as
        of the last ``step``).

        The result is a broadphase candidate set -- an AABB overlap test, not a
        verified contact -- so callers that need precision should re-test the
        shapes (or read ``Space.events``).
        """
        hits = self._static_hash.query_aabb(aabb)
        hits |= self._sensor_hash.query_aabb(aabb)
        if dynamic:
            hits |= self._dynamic_hash.query_aabb(aabb)
        return hits

    def rebuild(self):
        """Re-index static and sensor bodies after moving them by hand.

        Also drops entries whose bodies have been collected and refills the
        cached AABBs.
        """
        self._static_hash.clear()
        self._static_hash.insert_bodies(self.static_bodies)
        self._sensor_hash.clear()
        self._sensor_hash.insert_bodies(self.sensors)
        self._static_count = len(self.static_bodies)
        self._sensor_count = len(self.sensors)

    ##########################
    # Combined check/response
    ##########################
    #
    # Each returns a ``(a, b, nx, ny, depth)`` tuple describing the contact
    # (normal points from ``b`` toward ``a``) after applying the correction, or
    # ``None`` when the pair does not overlap. ``step`` turns the tuple into a
    # ``Contact`` event.

    @staticmethod
    def _resolve_static(a, b):
        if a.typeid == _CIRCLE and b.typeid == _BOX:
            hit = _contact_circle_box(a, b)
        else:
            hit = _detect(a, b)
        if hit is None:
            return None
        nx, ny, depth = hit
        a.x += nx * depth
        a.y += ny * depth
        return a, b, nx, ny, depth

    @staticmethod
    def _resolve_dynamic(a, b):
        if a.typeid == _CIRCLE and b.typeid == _CIRCLE:
            hit = _contact_circle_circle(a, b)
        else:
            hit = _detect(a, b)
        if hit is None:
            return None
        nx, ny, overlap = hit
        share_a, share_b = _share(a, b)
        a.x += nx * overlap * share_a
        a.y += ny * overlap * share_a
        b.x -= nx * overlap * share_b
        b.y -= ny * overlap * share_b
        return a, b, nx, ny, overlap

    ##########################
    #   Simulation steps
    ##########################

    def step(self, dt=None):
        """Advance the simulation and record the tracked contacts.

        Called with no argument this runs exactly one fixed step -- the
        historical behaviour. Passing a real ``dt`` in seconds instead
        accumulates time and runs as many fixed :data:`FIXED_DT` substeps as
        it covers, so physics advances in real time at any frame rate::

            space.step()            # one fixed step (60 Hz assumed)
            space.step(1 / 60.0)    # one substep
            space.step(1 / 30.0)    # two substeps

        Events use net-change semantics per call: only the final substep
        emits, compared against the contact state from before the call, so a
        pair that begins touching part-way through still reports ``"begin"``.
        When ``dt`` has not yet accumulated a full step this returns ``[]``
        without advancing physics.

        Afterward ``self.events`` holds one :data:`Contact` per *tracked* pair
        that is touching (``phase`` of ``"begin"`` the first step it touches,
        then ``"stay"``) plus one per tracked pair that stopped touching since
        the previous step (``phase == "end"``, carrying the last known
        normal/depth). The events list is also returned.

        A pair is tracked when either body is a sensor (``sensor = True``), has
        opted in with ``report = True``, or one of them carries a ``trigger``
        zone. Plain solid contacts are resolved but never reported, so a space
        full of walls stays quiet.
        """
        if dt is None:
            return self._step_once(emit=True)

        self._accumulator += dt
        n = int(self._accumulator / FIXED_DT)
        if n <= 0:
            return []
        for i in range(n):
            events = self._step_once(emit=(i == n - 1))
        self._accumulator -= n * FIXED_DT
        return events

    def _step_once(self, emit):
        """Run a single fixed substep.

        Physics (integration and contact resolution) always runs; contact
        events are recorded and ``events``/``_touching`` updated only when
        ``emit`` is true, so a multi-substep ``step(dt=...)`` reports the net
        change of the whole call rather than of each substep.
        """

        gravity = self.gravity
        terminal = self.terminal
        drag = self.drag

        # Empty the per-step hash first; it is rebuilt from the current
        # positions below, so stale cells never accumulate.
        dynamic_hash = self._dynamic_hash
        dynamic_hash.clear()

        # First, update all positions and re-bucket each body as it settles.
        # With no gravity the terminal clamp is a no-op (``terminal`` is -inf),
        # so that whole tail is skipped.
        insert = dynamic_hash.insert
        if gravity == 0:
            for body in self.bodies:
                body.x += body.velx
                body.y += body.vely
                if drag != 1:
                    body.velx *= drag
                    body.vely *= drag
                insert(body, body.aabb)
        else:
            for body in self.bodies:
                body.x += body.velx
                body.y += body.vely
                body.velx *= drag
                body.vely *= drag
                body.vely = max(body.vely - gravity, terminal)
                insert(body, body.aabb)

        # The persistent hashes cache AABBs at insertion. If a weakly held body
        # was collected since the last step, one bulk rebuild drops its entry.
        if len(self.static_bodies) != self._static_count or len(self.sensors) != self._sensor_count:
            self.rebuild()

        static_hash = self._static_hash
        sensor_hash = self._sensor_hash
        resolve_static = self._resolve_static
        resolve_dynamic = self._resolve_dynamic
        cells = static_hash._cells
        fill_static = static_hash._fill_cells
        fill_dynamic = dynamic_hash._fill_cells
        fill_two = dynamic_hash._fill_two
        fill_sensor = sensor_hash._fill_cells
        static_hits = static_hash._hits
        dynamic_hits = dynamic_hash._hits
        sensor_hits = sensor_hash._hits
        have_sensors = bool(self.sensors)

        previous = self._touching
        touching = {}
        events = []
        # Scratch set for the merged path's solid-contact candidates; local to
        # this step, so it cannot retain bodies between steps.
        collide_hits = set()

        def record(contact, sensor, zone=False, a_id=None, b_id=None):
            if not emit:
                return
            a, b, nx, ny, depth = contact
            if a_id is None:
                a_id, b_id = id(a), id(b)
            if a_id > b_id:
                a_id, b_id = b_id, a_id
            # Zone edges are tracked apart from solid contacts between the
            # same pair, so one cannot mask the other's "end".
            key = (a_id, b_id, True) if zone else (a_id, b_id)
            events.append(Contact(a, b, nx, ny, depth, sensor, "stay" if key in previous else "begin"))
            touching[key] = (_ref(a), _ref(b), nx, ny, depth, sensor)

        # Next, handle collision response. Solid contacts are only reported
        # when a body opts in via ``report`` (sensors always report, below).
        for body in self.bodies:
            body_id = id(body)
            aabb = body.aabb
            body_reports = body.report
            # The three hashes share the space's cell size, so the cell range is
            # computed once and reused for all of them.
            i0, j0, i1, j1 = cells(aabb)

            static_hits.clear()
            fill_static(static_hits, aabb, i0, j0, i1, j1)
            for static_body in static_hits:
                contact = resolve_static(body, static_body)
                if contact is not None and (body_reports or static_body.report):
                    record(contact, False, a_id=body_id, b_id=id(static_body))

            trigger = body.trigger
            if trigger:
                # A zoned body does its entire dynamic broadphase in one pass.
                # A single scan over the (larger) zone AABB fills both the
                # zone-candidate set (``dynamic_hits``) and the tighter
                # solid-contact set (``collide_hits``): ``_fill_two`` applies
                # the same strict-overlap test ``_fill_cells`` uses against the
                # body's own AABB, so ``collide_hits`` is exactly the set the
                # separate collision scan in the branch below would have
                # produced and solid resolution matches it bit for bit. The
                # zone AABB is a superset of the body's, so no candidate is
                # missed. Contacts are resolved once per unordered pair (lower
                # id resolves); a mutually zoned pair is reported once (lower
                # id reports) so begin/stay/end stay symmetric.
                zone = _grow(aabb, trigger)
                zi0, zj0, zi1, zj1 = cells(zone)
                dynamic_hits.clear()
                collide_hits.clear()
                fill_two(dynamic_hits, zone, zi0, zj0, zi1, zj1, collide_hits, aabb)
                # Solid contacts, resolved once per unordered pair.
                for other in collide_hits:
                    other_id = id(other)
                    if other is body or body_id >= other_id:
                        continue
                    contact = resolve_dynamic(body, other)
                    if contact is not None and (body_reports or other.report):
                        record(contact, False, a_id=body_id, b_id=other_id)
                # Proximity zone overlaps with other dynamic bodies. Non-solid,
                # so nothing here is resolved or moved.
                for other in dynamic_hits:
                    other_id = id(other)
                    if other is body or (other.trigger and other_id < body_id):
                        continue
                    hit = _detect_zone(body, other, trigger)
                    if hit is not None:
                        record((body, other) + hit, True, zone=True, a_id=body_id, b_id=other_id)
            else:
                # Dynamic-vs-dynamic, resolved once per unordered pair.
                dynamic_hits.clear()
                fill_dynamic(dynamic_hits, aabb, i0, j0, i1, j1)
                for other in dynamic_hits:
                    other_id = id(other)
                    if other is body or body_id >= other_id:
                        continue
                    contact = resolve_dynamic(body, other)
                    if contact is not None and (body_reports or other.report):
                        record(contact, False, a_id=body_id, b_id=other_id)

            # Non-solid sensors only report; they never move anything. This runs
            # after resolution, so it observes settled positions.
            if have_sensors:
                sensor_hits.clear()
                fill_sensor(sensor_hits, aabb, i0, j0, i1, j1)
                for sensor in sensor_hits:
                    hit = _detect(body, sensor)
                    if hit is not None:
                        record((body, sensor) + hit, True, a_id=body_id, b_id=id(sensor))

        # Do not leave the reusable query sets populated between steps: they
        # hold strong references to bodies and would defeat weak removal.
        static_hits.clear()
        dynamic_hits.clear()
        sensor_hits.clear()

        if emit:
            # Pairs that were touching last step but are not anymore. The set
            # difference keeps the common no-exit case out of a Python loop over
            # every tracked pair.
            for key in previous.keys() - touching.keys():
                a, b, nx, ny, depth, sensor = previous[key]
                a, b = a(), b()
                if a is None or b is None:
                    continue
                events.append(Contact(a, b, nx, ny, depth, sensor, "end"))

            self._touching = touching
            self.events = events
        return events
