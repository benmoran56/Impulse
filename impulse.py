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


class Space:
    def __init__(self, gravity=0, drag=0):
        self.gravity = gravity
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
    def _circle_circle_collision_response(self, vx1, vy1, m1, vx2, vy2, m2):
        velx1 = (vx1 * (m1 - m2) + (2 * m2 * vx2)) / (m1 + m2)
        vely1 = (vy1 * (m1 - m2) + (2 * m2 * vy2)) / (m1 + m2)
        velx2 = (vx2 * (m2 - m1) + (2 * m1 * vx1)) / (m1 + m2)
        vely2 = (vy2 * (m2 - m1) + (2 * m1 * vy1)) / (m1 + m2)
        return velx1, vely1,  velx2, vely2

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

    def _broad_phase(self, bodies, region=None, depth=4):
        depth -= 1
        if depth == 0:
            hits = set()
            for i, bodya in enumerate(bodies):
                for bodyb in bodies[i + 1:]:
                    aleft, abottom, aright, atop = bodya.aabb
                    bleft, bbottom, bright, btop = bodyb.aabb
                    if bleft < aright and bright > aleft and bbottom < atop and btop > abottom:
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
            region_l = l_body.x
            region_b = b_body.y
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
            hits |= self._broad_phase(nw_bodies, (region_l, center_y, center_x, region_t), depth)
        if ne_bodies:
            hits |= self._broad_phase(ne_bodies, (center_x, center_y, region_r, region_t), depth)
        if se_bodies:
            hits |= self._broad_phase(se_bodies, (center_x, region_b, region_r, center_y), depth)
        if sw_bodies:
            hits |= self._broad_phase(sw_bodies, (region_l, region_b, center_x, center_y), depth)

        for i, bodya in enumerate(current_bodies):
            for bodyb in current_bodies[i + 1:]:
                aleft, abottom, aright, atop = bodya.aabb
                bleft, bbottom, bright, btop = bodyb.aabb
                if bleft < aright and bright > aleft and bbottom < atop and btop > abottom:
                    hits.add((bodya, bodyb))
        return hits

    def step(self, *_):

        # First, update all positions

        gravity = self.gravity
        drag = self.drag

        for item in self.bodies:
            item.x += item.velx
            item.y += item.vely
            item.velx *= drag
            item.vely *= drag
            item.vely -= gravity * item.mass

        # Second, check for collisions

        hits = self._broad_phase(self.bodies)

        for bodya, bodyb in hits:
            if self._circle_to_circle(*bodya.xyr, *bodyb.xyr):
                resx, resy = self._radians_to_vec(self._calc_angle(bodya.x, bodya.y, bodyb.x, bodyb.y))
                bodya.velx -= resx
                bodya.vely -= resy
                bodyb.velx += resx
                bodyb.vely += resy

                # rx1, ry1, rx2, ry2 = self._circle_circle_collision_response(bodya.velx, bodya.vely,
                #                                                             bodya.mass, bodyb.velx,
                #                                                             bodyb.vely, bodyb.mass)
                # bodya.velx = rx1
                # bodya.vely = ry1
                # bodyb.velx = rx2
                # bodyb.vely = ry2
