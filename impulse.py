import dis as _dis
import math as _math

from functools import lru_cache as _lru_cache


def _autoslots(cls):
    """Class decorator to automatically add `__slots__`."""
    cls_dict = dict(cls.__dict__)

    if cls.__init__.__class__.__name__ == 'function':
        cls_dict.pop('__dict__', None)
        cls_dict.pop('__weakref__', None)
        cls_dict['__slots__'] = _dis.Bytecode(cls.__init__).codeobj.co_names

    return type(cls.__name__, cls.__bases__, cls_dict)


@_autoslots
class Vec2:
    def __init__(self, x=0.0, y=0.0):
        self.x = x
        self.y = y

    def __add__(self, other):
        return Vec2(self.x + other.x, self.y + other.y)

    def __sub__(self, other):
        return Vec2(self.x - other.x, self.y - other.y)

    def __mul__(self, other):
        return Vec2(self.x * other.x, self.y * other.y)

    def __truediv__(self, other):
        return Vec2(self.x / other.x, self.y / other.y)

    def __iter__(self):
        yield self.x
        yield self.y

    def dot(self, other):
        return self.x * other.x + self.y * other.y

    def __repr__(self):
        return f"Vec2({self.x},{self.y})"


@_autoslots
class Box:
    def __init__(self, x, y, width, height, mass=1):
        self.position = Vec2(x, y)
        self.velocity = Vec2(0, 0)
        self.width = width
        self.height = height
        self.mass = self.mass = Vec2(mass, mass)

    @property
    def aabb(self):
        x, y = self.position
        return x, y, x + self.width, y + self.height

    @property
    def center_position(self):
        return Vec2(self.position.x - self.width / 2, self.position.y - self.height / 2)


@_autoslots
class Circle:
    def __init__(self, x, y, radius, mass=1):
        self.position = Vec2(x, y)
        self.velocity = Vec2(0, 0)
        self.radius = radius
        self.mass = Vec2(mass, mass)

    @property
    def aabb(self):
        x, y = self.position
        r = self.radius
        return x - r, y - r, x + r, y + r

    @property
    def xyr(self):
        return self.position, self.radius


class Space:
    def __init__(self, gravity=0, drag=0):
        self.gravity = Vec2(x=0, y=gravity)
        self.drag = Vec2(x=drag, y=drag)

        self.bodies = set()
        self.static_bodies = set()

    def add_body(self, body):
        if not body.mass:
            self.static_bodies.add(body)
        else:
            self.bodies.add(body)

    def create_box(self, x, y, width, height, mass=1):
        box = Box(x, y, width, height, mass)
        self.add_body(box)
        return box

    def create_circle(self, x, y, radius, mass=1):
        circle = Circle(x, y, radius, mass)
        self.add_body(circle)
        return circle

    @_lru_cache()
    def _aabb_to_aabb(self, aleft, abottom, aright, atop, bleft, bbottom, bright, btop):
        """Return True if two AABBs overlap."""
        return bleft < aright and bright > aleft and bbottom < atop and btop > abottom

    @_lru_cache()
    def _circle_to_circle(self, x1, y1, r1, x2, y2, r2):
        """Return True if two Circles overlap."""
        return (x2 - x1) ** 2 + (y1 - y2) ** 2 <= (r1 + r2) ** 2

    @_lru_cache()
    def _circle_circle_collision_response(self, velocity1, m1, velocity2, m2):
        vx1, vy1 = velocity1
        vx2, vy2 = velocity2
        m1 = m1.x
        m2 = m2.x
        velx1 = (vx1 * (m1 - m2) + (2 * m2 * vx2)) / (m1 + m2)
        vely1 = (vy1 * (m1 - m2) + (2 * m2 * vy2)) / (m1 + m2)
        velx2 = (vx2 * (m2 - m1) + (2 * m1 * vx1)) / (m1 + m2)
        vely2 = (vy2 * (m2 - m1) + (2 * m1 * vy1)) / (m1 + m2)
        return Vec2(velx1, vely1),  Vec2(velx2, vely2)

    @_lru_cache()
    def _degrees_to_vec(self, degrees):
        radians = _math.radians(degrees + 90)
        return Vec2(round(-_math.cos(radians), 9), round(_math.sin(radians), 9))

    @_lru_cache()
    def _radians_to_vec(self, radians):
        return Vec2(round(-_math.cos(radians), 9), round(_math.sin(radians), 9))

    @_lru_cache()
    def _calc_angle(self, player_x, player_y, enemy_x, enemy_y):
        return _math.atan2(enemy_y - player_y, player_x - enemy_x)

    @_lru_cache()
    def _convert_to_polar(self, radians, length):
        return length * _math.cos(radians), length * _math.sin(radians)

    def _get_hits(self, bodies):
        hits = set()
        for i, bodya in enumerate(bodies):
            for bodyb in bodies[i+1:]:
                if self._aabb_to_aabb(*bodya.aabb, *bodyb.aabb):
                    hits.add((bodya, bodyb))
        return hits

    def _broad_phase(self, bodies, region=None, depth=4):
        depth -= 1
        if depth == 0:
            return self._get_hits(bodies)

        if region:
            region_l, region_b, region_r, region_t = region
        elif not bodies:
            return set()
        else:
            l_body = min(bodies, key=lambda b: b.position.x)
            b_body = min(bodies, key=lambda b: b.position.y)
            r_body = max(bodies, key=lambda b: b.position.x)
            t_body = max(bodies, key=lambda b: b.position.y)
            region_l = l_body.position.x
            region_b = b_body.position.y
            region_r = r_body.position.x + r_body.width
            region_t = t_body.position.y + t_body.height

        center_x = (region_l + region_r) / 2
        center_y = (region_b + region_t) / 2

        current_bodies = list()
        nw_bodies = list()
        ne_bodies = list()
        se_bodies = list()
        sw_bodies = list()
        hits = set()

        for body in bodies:
            left, bottom, right, top = body.aabb

            in_nw = top >= center_y and left <= center_x
            in_sw = bottom <= center_y and left <= center_x
            in_ne = top >= center_y and right >= center_x
            in_se = bottom <= center_y and right >= center_x

            # If it overlaps all 4 quadrants, insert it at the current depth.
            # Otherwise, add it to every quadrant that it overlaps.
            if in_nw and in_ne and in_se and in_sw:
                current_bodies.append(body)
            else:
                if in_nw:
                    nw_bodies.append(body)
                if in_ne:
                    ne_bodies.append(body)
                if in_se:
                    se_bodies.append(body)
                if in_sw:
                    sw_bodies.append(body)

        # Process the sub-quadrants, recursively.
        if nw_bodies:
            hits |= self._broad_phase(nw_bodies, (region_l, center_y, center_x, region_t), depth)
        if ne_bodies:
            hits |= self._broad_phase(ne_bodies, (center_x, center_y, region_r, region_t), depth)
        if se_bodies:
            hits |= self._broad_phase(se_bodies, (center_x, region_b, region_r, center_y), depth)
        if sw_bodies:
            hits |= self._broad_phase(sw_bodies, (region_l, region_b, center_x, center_y), depth)

        hits |= self._get_hits(current_bodies)

        return hits

    def step(self, *_):

        # First, update all positions

        gravity = self.gravity
        drag = self.drag

        for item in self.bodies:
            item.position += item.velocity
            item.velocity -= gravity * item.mass
            item.velocity *= drag

        # Second, check for collisions

        hits = self._broad_phase(self.bodies)

        for bodya, bodyb in hits:
            res = self._radians_to_vec(self._calc_angle(*bodya.position, *bodyb.position))
            bodya.velocity -= res
            bodyb.velocity += res

            # v1, v2 = self._circle_circle_collision_response(bodya.velocity, bodya.mass,
            #                                                 bodyb.velocity, bodyb.mass)
            # bodya.velocity -= v2
            # bodyb.velocity -= v1
