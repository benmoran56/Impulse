import math as _math

from weakref import WeakSet as _WeakSet


_BOX = 0
_CIRCLE = 1


class Box:
    typeid = _BOX

    def __init__(self, x, y, width, height, mass=1):
        self.x = x
        self.y = y
        self.velx = 0
        self.vely = 0
        self.width = width
        self.height = height
        self.mass = mass

    @property
    def aabb(self):
        return self.x, self.y, self.x + self.width, self.y + self.height

    @property
    def center_position(self):
        return self.x - self.width / 2, self.y - self.height / 2


class Circle:
    typeid = _CIRCLE

    def __init__(self, x, y, radius, mass=1):
        self.x = x
        self.y = y
        self.velx = 0
        self.vely = 0
        self.radius = radius
        self.mass = mass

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

    @property
    def center_position(self):
        return self.x, self.y


def _share(bodya, bodyb):
    """Split a penetration between two dynamic bodies by inverse mass."""
    inv_a = 1.0 / bodya.mass
    inv_b = 1.0 / bodyb.mass
    total = inv_a + inv_b
    return inv_a / total, inv_b / total


class SpatialHash:
    """Uniform-grid broadphase spatial hash.

    Every body is bucketed into each grid cell its AABB overlaps, so a query
    only has to test bodies in the nearby cells. Buckets use ``WeakSet``.
    """

    def __init__(self, cell_size=64):
        self.cell_size = cell_size
        self.buckets = {}
        self.clear = self.buckets.clear

    def _hash(self, x, y):
        """Normalize a point to a cell coordinate."""
        size = self.cell_size
        return _math.floor(x / size), _math.floor(y / size)

    def insert_bodies(self, bodies):
        """Insert one or more bodies into every cell their AABB overlaps."""
        for body in bodies:
            left, bottom, right, top = body.aabb
            (i0, j0) = self._hash(left, bottom)
            (i1, j1) = self._hash(right, top)
            for i in range(i0, i1 + 1):
                for j in range(j0, j1 + 1):
                    self.buckets.setdefault((i, j), _WeakSet()).add(body)

    def remove_body(self, body):
        """Remove a body from the cells its AABB overlaps."""
        left, bottom, right, top = body.aabb
        (i0, j0) = self._hash(left, bottom)
        (i1, j1) = self._hash(right, top)
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                self.buckets.get((i, j)).remove(body)

    def get_hits(self, aabb):
        """Return the bodies whose AABB overlaps ``aabb`` (a set)."""
        aleft, abottom, aright, atop = aabb
        (i0, j0) = self._hash(aleft, abottom)
        (i1, j1) = self._hash(aright, atop)

        hits = set()
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                for body in self.buckets.get((i, j), ()):
                    bleft, bbottom, bright, btop = body.aabb
                    if (bleft < aright and bright > aleft
                            and btop > abottom and bbottom < atop):
                        hits.add(body)
        return hits


class Space:
    def __init__(self, gravity=0, drag=0, cell_size=64):
        self.gravity = gravity
        self.terminal = -gravity * 8
        self.drag = drag

        self.bodies = set()
        self.static_bodies = set()

        # Broadphase. Static bodies never move, so they are bucketed once;
        # dynamic bodies are re-bucketed every step.
        self.cell_size = cell_size
        self._static_hash = SpatialHash(cell_size)
        self._dynamic_hash = SpatialHash(cell_size)

        # Dynamic-vs-static dispatch (moves only the first body).
        self._static_funcs = {
            (_BOX, _BOX): self._box_static_box,
            (_BOX, _CIRCLE): self._box_static_circle,
            (_CIRCLE, _BOX): self._circle_static_box,
            (_CIRCLE, _CIRCLE): self._circle_static_circle,
        }

    def _add_body(self, body):
        if not body.mass:
            self.static_bodies.add(body)
            self._static_hash.insert_bodies((body,))
        else:
            self.bodies.add(body)

    def rebuild(self):
        """Re-index static bodies after moving them by hand."""
        self._static_hash.clear()
        self._static_hash.insert_bodies(self.static_bodies)

    def create_box(self, x, y, width, height, mass=1):
        box = Box(x, y, width, height, mass)
        self._add_body(box)
        return box

    def create_circle(self, x, y, radius, mass=1):
        circle = Circle(x, y, radius, mass)
        self._add_body(circle)
        return circle

    ##########################
    # Combined check/response
    ##########################

    @staticmethod
    def _circle_static_circle(circlea, circleb):
        # Check:
        x1, y1, r1 = circlea.xyr
        x2, y2, r2 = circleb.xyr
        if not (x2 - x1) ** 2 + (y1 - y2) ** 2 <= (r1 + r2) ** 2:
            return False
        # Response:
        distance = ((circlea.x - circleb.x) ** 2 + (circlea.y - circleb.y) ** 2) ** 0.5
        overlap = circlea.radius + circleb.radius - distance
        radians = _math.atan2(circleb.y - circlea.y, circlea.x - circleb.x)

        circlea.x += _math.cos(radians) * overlap
        circlea.y += -_math.sin(radians) * overlap
        return True

    @staticmethod
    def _circle_static_box(circle, box):
        cx, cy, radius = circle.xyr
        l, b, r, t = box.aabb

        # Closest point on the Rect:
        px = max(l, min(r, cx))
        py = max(b, min(t, cy))

        distance = _math.dist((cx, cy), (px, py))

        if distance <= radius:
            depth = distance - radius
            radians = _math.atan2(py - cy, cx - px)
            circle.x = cx + depth * -_math.cos(radians)
            circle.y = cy + depth * _math.sin(radians)
            return True

        return False

    @staticmethod
    def _box_static_box(box, staticbox):
        aleft, atop, aright, abottom = box.aabb
        bleft, btop, bright, bbottom = staticbox.aabb
        if not bleft < aright and bright > aleft and btop < abottom and bbottom > atop:
            return False

        left = (aleft - bright, "left")
        top = (btop - abottom, "top")
        right = (-(aright - bleft), "right")
        bottom = (-(bbottom - atop), "bottom")
        overlap, side = max(left, bottom, right, top)

        if side == "top":
            box.y += overlap
        if side == "bottom":
            box.y -= overlap
        if side == "left":
            box.x -= overlap
        if side == "right":
            box.y += overlap

        return True

    @staticmethod
    def _box_static_circle(box, circle):
        # Mirror of ``_circle_static_box`` that moves the (dynamic) box instead
        # of the circle. Box vs circle was previously unsupported.
        cx, cy, radius = circle.xyr
        l, b, r, t = box.aabb

        px = max(l, min(r, cx))
        py = max(b, min(t, cy))

        dx = cx - px
        dy = cy - py
        d2 = dx * dx + dy * dy
        if d2 > radius * radius:
            return False

        distance = d2 ** 0.5
        depth = distance - radius          # <= 0
        if distance > 0:
            nx = dx / distance
            ny = dy / distance
        else:
            nx, ny = 1.0, 0.0

        # ``depth`` is negative, so this pushes the box away from the circle.
        box.x += depth * nx
        box.y += depth * ny
        return True

    @staticmethod
    def _circle_circle(bodya, bodyb):
        dx = bodya.x - bodyb.x
        dy = bodya.y - bodyb.y
        rr = bodya.radius + bodyb.radius
        d2 = dx * dx + dy * dy
        if d2 > rr * rr:
            return False

        distance = d2 ** 0.5
        overlap = rr - distance
        if distance > 0:
            nx = dx / distance
            ny = dy / distance
        else:
            nx, ny = 1.0, 0.0

        share_a, share_b = _share(bodya, bodyb)
        bodya.x += nx * overlap * share_a
        bodya.y += ny * overlap * share_a
        bodyb.x -= nx * overlap * share_b
        bodyb.y -= ny * overlap * share_b
        return True

    @staticmethod
    def _circle_box(circle, box):
        cx, cy, radius = circle.xyr
        l, b, r, t = box.aabb

        px = max(l, min(r, cx))
        py = max(b, min(t, cy))

        dx = cx - px
        dy = cy - py
        d2 = dx * dx + dy * dy
        if d2 > radius * radius:
            return False

        distance = d2 ** 0.5
        push = radius - distance            # >= 0
        if distance > 0:
            nx = dx / distance
            ny = dy / distance
        else:
            nx, ny, push = 1.0, 0.0, radius

        share_c, share_b = _share(circle, box)
        circle.x += nx * push * share_c
        circle.y += ny * push * share_c
        box.x -= nx * push * share_b
        box.y -= ny * push * share_b
        return True

    @staticmethod
    def _box_box(bodya, bodyb):
        aleft, abottom, aright, atop = bodya.aabb
        bleft, bbottom, bright, btop = bodyb.aabb
        if not (bleft < aright and bright > aleft
                and btop > abottom and bbottom < atop):
            return False

        x_overlap = min(aright, bright) - max(aleft, bleft)
        y_overlap = min(atop, btop) - max(abottom, bbottom)

        share_a, share_b = _share(bodya, bodyb)
        if x_overlap < y_overlap:
            if aleft + aright >= bleft + bright:
                bodya.x += x_overlap * share_a
                bodyb.x -= x_overlap * share_b
            else:
                bodya.x -= x_overlap * share_a
                bodyb.x += x_overlap * share_b
        else:
            if abottom + atop >= bbottom + btop:
                bodya.y += y_overlap * share_a
                bodyb.y -= y_overlap * share_b
            else:
                bodya.y -= y_overlap * share_a
                bodyb.y += y_overlap * share_b
        return True

    ##########################
    #   Simulation steps
    ##########################

    def step(self, *_):
        """Perform one step through the simulation"""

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
        get_static_hits = self._static_hash.get_hits
        get_dynamic_hits = dynamic_hash.get_hits
        circle_circle = self._circle_circle
        circle_box = self._circle_box
        box_box = self._box_box

        # Next, handle collision response
        for body in self.bodies:
            body_type = body.typeid
            aabb = body.aabb

            for static_body in get_static_hits(aabb):
                static_funcs[(body_type, static_body.typeid)](body, static_body)

            # Dynamic-vs-dynamic, resolved once per unordered pair.
            for other in get_dynamic_hits(aabb):
                if other is body or id(body) >= id(other):
                    continue

                other_type = other.typeid
                if body_type == _CIRCLE:
                    if other_type == _CIRCLE:
                        circle_circle(body, other)
                    else:
                        circle_box(body, other)
                elif other_type == _CIRCLE:
                    circle_box(other, body)
                else:
                    box_box(body, other)
