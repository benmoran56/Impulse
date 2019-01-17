import dis as _dis
import math as _math

from itertools import combinations as _combinations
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
class Box:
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


@_autoslots
class Circle:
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


def _broad_phase(bodies, region=None, depth=4):
    depth -= 1
    if depth == 0:
        hits = set()
        for bodya, bodyb in _combinations(bodies, 2):
            if bodyb.x < bodya.x + bodya.width and bodyb.x + bodyb.width > bodya.x and\
               bodyb.y < bodya.y + bodya.height and bodyb.y + bodyb.height > bodya.y:
                hits.add((bodya, bodyb))
        return hits

    if region:
        region_l, region_b, region_r, region_t = region
    elif not bodies:
        return set()
    else:
        l_body = min(bodies, key=lambda b: b.x)
        b_body = min(bodies, key=lambda b: b.y)
        r_body = max(bodies, key=lambda b: b.x)
        t_body = max(bodies, key=lambda b: b.y)
        region_l = l_body.x - l_body.width
        region_b = b_body.y - b_body.height
        region_r = r_body.x + r_body.width
        region_t = t_body.y + t_body.height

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
        hits |= _broad_phase(nw_bodies, (region_l, center_y, center_x, region_t), depth)
    if ne_bodies:
        hits |= _broad_phase(ne_bodies, (center_x, center_y, region_r, region_t), depth)
    if se_bodies:
        hits |= _broad_phase(se_bodies, (center_x, region_b, region_r, center_y), depth)
    if sw_bodies:
        hits |= _broad_phase(sw_bodies, (region_l, region_b, center_x, center_y), depth)

    for bodya, bodyb in _combinations(current_bodies, 2):
        if (bodyb.x < bodya.x + bodya.width and
           bodyb.x + bodyb.width > bodya.x and
           bodyb.y < bodya.y + bodya.height and
           bodyb.y + bodyb.height > bodya.y):
            hits.add((bodya, bodyb))

    return hits


class Space:
    def __init__(self, gravity=0, drag=0):
        self.gravity = gravity
        self.terminal = -gravity * 8
        self.drag = drag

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
    def _circle_to_circle(self, x1, y1, r1, x2, y2, r2):
        """Return True if two Circles overlap."""
        return (x2 - x1) ** 2 + (y1 - y2) ** 2 <= (r1 + r2) ** 2

    @_lru_cache()
    def _degrees_to_vec(self, degrees):
        radians = _math.radians(degrees + 90)
        return round(-_math.cos(radians), 9), round(_math.sin(radians), 9)

    @_lru_cache()
    def _radians_to_vec(self, radians):
        return round(-_math.cos(radians), 9), round(_math.sin(radians), 9)

    @_lru_cache()
    def _calc_angle(self, player_x, player_y, enemy_x, enemy_y):
        return _math.atan2(enemy_y - player_y, player_x - enemy_x)

    @_lru_cache()
    def _convert_to_polar(self, radians, length):
        return length * _math.cos(radians), length * _math.sin(radians)

    def _circle_circle_response(self, bodya, bodyb):

        distance = ((bodya.x - bodyb.x) ** 2 + (bodya.y - bodyb.y) ** 2) ** 0.5
        overlap = bodya.radius + bodyb.radius - distance
        radians = _math.atan2(bodyb.y - bodya.y, bodya.x - bodyb.x)

        velx = -_math.cos(radians) * overlap
        vely = _math.sin(radians) * overlap

        return (velx / bodya.mass, vely / bodya.mass,
                velx / bodyb.mass, vely / bodyb.mass)

    @staticmethod
    def _check_overlap(body_a, body_b):
        aleft, atop, aright, abottom = body_a.aabb
        bleft, btop, bright, bbottom = body_b.aabb
        return bleft < aright and bright > aleft and btop < abottom and bbottom > atop

    @staticmethod
    def _get_max_overlap(static_body, moveable_body):
        aleft, atop, aright, abottom = static_body
        bleft, btop, bright, bbottom = moveable_body
        left = (aleft - bright, "left")
        top = (btop - abottom, "top")
        right = (-(aright - bleft), "right")
        bottom = (-(bbottom - atop), "bottom")
        return max(left, bottom, right, top)

    def _box_box_response(self, bodya, bodyb):
        overlap, side = self._get_max_overlap(bodya.aabb, bodyb.aabb)

        acx, acy = bodya.center_position
        bcx, bcy = bodyb.center_position

        radians = _math.atan2(bcy - acy, acx - bcx)

        velx = -_math.cos(radians) * overlap / 2
        vely = _math.sin(radians) * overlap / 2

        return (velx / bodya.mass, vely / bodya.mass,
                velx / bodyb.mass, vely / bodyb.mass)

    def _box_staticbox_response(self, bodya, bodyb):
        overlap, side = self._get_max_overlap(bodya.aabb, bodyb.aabb)

        acx, acy = bodya.center_position
        bcx, bcy = bodyb.center_position

        radians = _math.atan2(bcy - acy, acx - bcx)
        velx = -_math.cos(radians) * overlap / 2
        vely = _math.sin(radians) * overlap / 2

        return velx, vely

    def step(self, *_):

        # First, update all positions

        gravity = self.gravity
        terminal = self.terminal
        drag = self.drag

        for body in self.bodies:
            body.x += body.velx
            body.y += body.vely
            body.velx *= drag
            body.vely *= drag
            body.vely = max(body.vely - gravity * body.mass, terminal)

        # Second, check for collisions

        # hits =  _broad_phase(self.bodies, depth=1)
        # for bodya, bodyb in hits:
        #     vx1, vy1, vx2, vy2 = self._box_box_response(bodya, bodyb)
        #     bodya.x -= vx1
        #     bodya.y -= vy1
        #     bodyb.x -= vx2
        #     bodyb.y -= vy2

        for bodya in self.bodies:
            for bodyb in self.static_bodies:
                if self._check_overlap(bodya, bodyb):
                    vx, vy = self._box_staticbox_response(bodya, bodyb)
                    bodya.x += vx
                    bodya.y += vy

    ##### Circle - Circle collisions
        # for bodya, bodyb in _combinations(self.bodies, 2):
        #     if self._circle_to_circle(*bodya.xyr, *bodyb.xyr):
        #         vx1, vy1, vx2, vy2 = self._circle_circle_response(bodya, bodyb)
        #         bodya.x -= vx1
        #         bodya.y -= vy1
        #         bodyb.x += vx2
        #         bodyb.y += vy2
