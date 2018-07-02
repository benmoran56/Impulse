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


class Space:
    def __init__(self, gravity=0):
        self.gravity = Vec2(x=0, y=gravity)

        self.bodies = set()
        self.static_bodies = set()

    def add_body(self, body):
        if not body.mass:
            self.static_bodies.add(body)
        else:
            self.bodies.add(body)

    @_lru_cache()
    def _aabb_to_aabb(self, aleft, atop, aright, abottom, bleft, btop, bright, bbottom):
        return bleft < aright and bright > aleft and btop < abottom and bbottom > atop

    @_lru_cache()
    def _circle_to_circle(self, x1, y1, r1, x2, y2, r2):
        return (x2 - x1) ** 2 + (y1 - y2) ** 2 <= (r1 + r2) ** 2

    @_lru_cache()
    def _aabb_to_circle(self, aabb, circle_x, circle_y, circle_r):
        pass

    @_lru_cache()
    def degrees_to_vec(self, degrees):
        r = _math.radians(degrees)
        return Vec2(_math.cos(r), _math.sin(r))

    @_lru_cache()
    def _calc_angle(self, player_x, player_y, enemy_x, enemy_y):
        return _math.atan2(enemy_y - player_y, player_x - enemy_x)

    @_lru_cache()
    def _convert_to_polar(self, radians, length):
        return length * _math.cos(radians), length * _math.sin(radians)

    def quad_tree(self, bodies, region=None, depth=4):
        depth -= 1
        if depth == 0 or not bodies:
            return

        if not region:
            region_left = min(bodies, key=lambda b: b.position.x).position.x
            region_bottom = min(bodies, key=lambda b: b.position.y).position.y
            r_body = max(bodies, key=lambda b: b.position.x)
            region_right = r_body.position.x + r_body.width
            t_body = max(bodies, key=lambda b: b.position.y)
            region_top = t_body.position.y + t_body.height
        else:
            region_left, region_bottom, region_right, region_top = region

        center_x = (region_left + region_right) // 2
        center_y = (region_bottom + region_top) // 2

        current_items = []
        nw_items = set()
        ne_items = set()
        se_items = set()
        sw_items = set()

        for body in bodies:
            left, bottom, right, top = body.aabb

            in_nw = top >= center_y and left <= center_x
            in_sw = bottom <= center_y and left <= center_x
            in_ne = top >= center_y and right >= center_x
            in_se = bottom <= center_y and right >= center_x

            # If it overlaps all 4 quadrants, insert it at the current depth. Otherwise,
            # append it to a list to be inserted under every quadrant that it overlaps.
            if in_nw and in_ne and in_se and in_sw:
                current_items.append(body)
            else:
                if in_nw:
                    nw_items.add(body)
                if in_ne:
                    ne_items.add(body)
                if in_se:
                    se_items.add(body)
                if in_sw:
                    sw_items.add(body)

        # Create the sub-quadrants, recursively.
        if nw_items:
            self.quad_tree(nw_items, (region_left, center_y, center_x, region_top), depth)
        if ne_items:
            self.quad_tree(ne_items, (center_x, center_y, region_right, region_top), depth)
        if se_items:
            self.quad_tree(se_items, (center_x, region_bottom, region_right, center_y), depth)
        if sw_items:
            self.quad_tree(sw_items, (region_left, region_bottom, center_x, center_y), depth)

        # Collision check of all items in the current region:
        for i, bodya in enumerate(current_items):
            for bodyb in current_items[i+1:]:
                print(self._aabb_to_aabb(*bodya.aabb, *bodyb.aabb))

        # TODO: resolve collisions here, or return list of hits.

    def step(self, dt):
        # TODO: account for dt when calculating velocity
        gravity = self.gravity

        for item in self.bodies:
            item.position += item.velocity
            item.velocity -= gravity * item.mass

        self.quad_tree(self.bodies)

