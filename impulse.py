from __future__ import annotations

import math as _math

from weakref import WeakSet as _WeakSet, ref as _ref
from typing import NamedTuple

_BOX = 0
_CIRCLE = 1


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


class Body:
    """Shared state for every impulse body.

    A shape knows its ``mass``, its ``type`` tag and how it takes part in
    collisions; the concrete subclasses (:class:`Box`, :class:`Circle`) add the
    geometry. ``aabb`` and ``center`` are derived from that geometry.

    ``mass`` is either a positive number (a dynamic, movable body) or ``None``
    (a static, immovable body). Static bodies are never integrated and are
    resolved against dynamic ones; only their ``aabb`` matters.
    """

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

    @property
    def width(self):
        return self.radius * 2

    @property
    def height(self):
        return self.radius * 2

    @property
    def xyr(self):
        return self.x, self.y, self.radius


def _share(bodya, bodyb):
    """Split a penetration between two dynamic bodies by inverse mass."""
    inv_a = 1.0 / bodya.mass
    inv_b = 1.0 / bodyb.mass
    total = inv_a + inv_b
    return inv_a / total, inv_b / total


def _pair_key(bodya, bodyb):
    """Order-independent identity key for a pair of bodies."""
    a, b = id(bodya), id(bodyb)
    return (a, b) if a <= b else (b, a)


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
    distance = d2 ** 0.5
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
    cx, cy, radius = circle.xyr
    l, b, r, t = box.aabb
    px = max(l, min(r, cx))
    py = max(b, min(t, cy))
    dx = cx - px
    dy = cy - py
    d2 = dx * dx + dy * dy
    if d2 > radius * radius:
        return None
    if d2 > 0:
        distance = d2 ** 0.5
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
    aleft, abottom, aright, atop = bodya.aabb
    bleft, bbottom, bright, btop = bodyb.aabb
    if not (bleft < aright and bright > aleft
            and btop > abottom and bbottom < atop):
        return None
    x_overlap = min(aright, bright) - max(aleft, bleft)
    y_overlap = min(atop, btop) - max(abottom, bbottom)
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

    Every body is bucketed into each grid cell its AABB overlaps, so a query
    only has to test bodies in the nearby cells. Buckets use ``WeakSet``.
    """

    def __init__(self, cell_size=64):
        self.cell_size = cell_size
        self.buckets = {}
        self._hits = set()
        self.clear = self.buckets.clear

    def _hash(self, x, y):
        """Normalize a point to a cell coordinate."""
        size = self.cell_size
        return _math.floor(x / size), _math.floor(y / size)

    def insert_bodies(self, bodies):
        """Insert one or more bodies into every cell their AABB overlaps."""
        buckets = self.buckets
        for body in bodies:
            left, bottom, right, top = body.aabb
            (i0, j0) = self._hash(left, bottom)
            (i1, j1) = self._hash(right, top)
            for i in range(i0, i1 + 1):
                for j in range(j0, j1 + 1):
                    key = (i, j)
                    bucket = buckets.get(key)
                    if bucket is None:
                        bucket = _WeakSet()
                        buckets[key] = bucket
                    bucket.add(body)

    def remove_body(self, body):
        """Remove a body from the cells its AABB overlaps.

        Best-effort: it uses the body's *current* AABB, so callers that have
        moved a body should ``rebuild()`` afterward. Missing cells and bodies
        that were already collected are ignored (the weak buckets also drop
        any dead bodies on their own).
        """
        left, bottom, right, top = body.aabb
        (i0, j0) = self._hash(left, bottom)
        (i1, j1) = self._hash(right, top)
        buckets = self.buckets
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                bucket = buckets.get((i, j))
                if bucket is None:
                    continue
                bucket.discard(body)
                if not bucket:
                    del buckets[(i, j)]

    def _fill(self, out, aabb):
        aleft, abottom, aright, atop = aabb
        (i0, j0) = self._hash(aleft, abottom)
        (i1, j1) = self._hash(aright, atop)
        buckets = self.buckets
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                bucket = buckets.get((i, j), ())
                for body in bucket:
                    bleft, bbottom, bright, btop = body.aabb
                    if (bleft < aright and bright > aleft
                            and btop > abottom and bbottom < atop):
                        out.add(body)

    def query_aabb(self, aabb):
        """Return the bodies whose AABB overlaps ``aabb`` (a set)."""
        hits = set()
        self._fill(hits, aabb)
        return hits

    def _query_reuse(self, aabb):
        hits = self._hits
        hits.clear()
        self._fill(hits, aabb)
        return hits


class Space:
    def __init__(self, gravity=0, drag=0, cell_size=64):
        self.gravity = gravity
        # Only clamp vertical velocity when gravity is pulling down; with no
        # gravity the clamp would forbid downward motion entirely.
        self.terminal = -_math.inf if gravity == 0 else -gravity * 8
        self.drag = drag

        # Space holds only weak references to bodies; when external references
        # are lost, bodies are automatically removed from the simulation.
        self._weak = True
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

        # Dynamic-vs-static dispatch (moves only the first body).
        self._static_funcs = {
            (_BOX, _BOX): self._resolve_static,
            (_BOX, _CIRCLE): self._resolve_static,
            (_CIRCLE, _BOX): self._resolve_static,
            (_CIRCLE, _CIRCLE): self._resolve_static,
        }

    def add(self, *bodies):
        """Add bodies, classifying each as a sensor, static body or dynamic.

        A sensor is never solid; otherwise a ``mass`` of ``None`` makes the
        body static and a numeric one makes it dynamic. Bulk use, e.g. from an
        ECS query, is ``space.add(*bodies)``.
        """
        for body in bodies:
            if body.sensor:
                self.sensors.add(body)
                self._sensor_hash.insert_bodies((body,))
            elif body.mass is None:
                self.static_bodies.add(body)
                self._static_hash.insert_bodies((body,))
            else:
                self.bodies.add(body)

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
        """Re-index static and sensor bodies after moving them by hand."""
        self._static_hash.clear()
        self._static_hash.insert_bodies(self.static_bodies)
        self._sensor_hash.clear()
        self._sensor_hash.insert_bodies(self.sensors)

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
        hit = _detect(a, b)
        if hit is None:
            return None
        nx, ny, depth = hit
        a.x += nx * depth
        a.y += ny * depth
        return a, b, nx, ny, depth

    @staticmethod
    def _resolve_dynamic(a, b):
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

    def step(self, *_):
        """Advance the simulation one step and record the tracked contacts.

        Afterward ``self.events`` holds one :data:`Contact` per *tracked* pair
        that is touching (``phase`` of ``"begin"`` the first step it touches,
        then ``"stay"``) plus one per tracked pair that stopped touching since
        the previous step (``phase == "end"``, carrying the last known
        normal/depth).

        A pair is tracked when either body is a sensor (``sensor = True``), has
        opted in with ``report = True``, or one of them carries a ``trigger``
        zone. Plain solid contacts are resolved but never reported, so a space
        full of walls stays quiet.
        """

        gravity = self.gravity
        terminal = self.terminal
        drag = self.drag

        # First, update all positions:
        for body in self.bodies:
            body.x += body.velx
            body.y += body.vely
            body.velx *= drag
            body.vely *= drag
            body.vely = max(body.vely - gravity * body.mass, terminal)

        # Re-bucket the moving bodies so the broadphase matches their new
        # positions. Static bodies stay in their own hash, built once.
        dynamic_hash = self._dynamic_hash
        dynamic_hash.clear()
        dynamic_hash.insert_bodies(self.bodies)

        static_funcs = self._static_funcs
        query_static = self._static_hash._query_reuse
        query_dynamic = dynamic_hash._query_reuse
        query_sensor = self._sensor_hash._query_reuse
        resolve_dynamic = self._resolve_dynamic

        weak = self._weak
        previous = self._touching
        touching = {}
        events = []

        def record(contact, sensor, zone=False):
            a, b, nx, ny, depth = contact
            key = _pair_key(a, b)
            if zone:
                # Zone edges are tracked apart from solid contacts between the
                # same pair, so one cannot mask the other's "end".
                key = (*key, True)
            events.append(Contact(a, b, nx, ny, depth, sensor, "stay" if key in previous else "begin"))
            touching[key] = (_ref(a), _ref(b), nx, ny, depth, sensor)

        # Next, handle collision response. Solid contacts are only reported
        # when a body opts in via ``report`` (sensors always report, below).
        for body in self.bodies:
            body_type = body.typeid
            aabb = body.aabb
            body_reports = body.report

            for static_body in query_static(aabb):
                contact = static_funcs[(body_type, static_body.typeid)](body, static_body)
                if contact is not None and (body_reports or static_body.report):
                    record(contact, False)

            # Dynamic-vs-dynamic, resolved once per unordered pair.
            for other in query_dynamic(aabb):
                if other is body or id(body) >= id(other):
                    continue
                contact = resolve_dynamic(body, other)
                if contact is not None and (body_reports or other.report):
                    record(contact, False)

            # Non-solid sensors only report; they never move anything.
            for sensor in query_sensor(aabb):
                hit = _detect(body, sensor)
                if hit is not None:
                    record((body, sensor) + hit, True)

            # A proximity zone reports overlaps with other dynamic bodies; it
            # is never solid, so nothing here is resolved. ``query_dynamic`` is
            # safe to reuse: the resolution loop above already consumed it.
            #
            # Two zoned bodies overlapping would each report the pair, so only
            # the lower-id'd one does -- one relationship, one event, and the
            # begin/stay/end edges stay symmetric.
            trigger = body.trigger
            if trigger:
                body_id = id(body)
                for other in query_dynamic(_grow(aabb, trigger)):
                    if other is body or (other.trigger and id(other) < body_id):
                        continue
                    hit = _detect_zone(body, other, trigger)
                    if hit is not None:
                        record((body, other) + hit, True, zone=True)

        # Pairs that were touching last step but are not anymore.
        for key, info in previous.items():
            if key in touching:
                continue
            a, b, nx, ny, depth, sensor = info
            a, b = a(), b()
            if a is None or b is None:
                continue
            events.append(Contact(a, b, nx, ny, depth, sensor, "end"))

        self._touching = touching
        self.events = events
