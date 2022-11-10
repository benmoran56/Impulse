import dis as _dis
import math as _math

import pyglet

from itertools import combinations as _combinations
from functools import lru_cache as _lru_cache


# TODO: debug
my_point = pyglet.shapes.Circle(200, 200, 5, 20, (75, 75, 255))


def _autoslots(cls):
    """Class decorator to automatically add `__slots__`."""
    cls_dict = dict(cls.__dict__)

    if cls.__init__.__class__.__name__ == 'function':
        cls_dict.pop('__dict__', None)
        cls_dict.pop('__weakref__', None)
        cls_dict['__slots__'] = _dis.Bytecode(cls.__init__).codeobj.co_names

    return type(cls.__name__, cls.__bases__, cls_dict)


_BOX = 0
_CIRCLE = 1


@_autoslots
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


@_autoslots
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


class Space:
    def __init__(self, gravity=0, drag=0):
        self.gravity = gravity
        self.terminal = -gravity * 8
        self.drag = drag

        self.bodies = set()
        self.static_bodies = set()

    def _add_body(self, body):
        if not body.mass:
            self.static_bodies.add(body)
        else:
            self.bodies.add(body)

    def create_box(self, x, y, width, height, mass=1):
        box = Box(x, y, width, height, mass)
        self._add_body(box)
        return box

    def create_circle(self, x, y, radius, mass=1):
        circle = Circle(x, y, radius, mass)
        self._add_body(circle)
        return circle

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

    ########################
    # Check overlap methods
    ########################

    # @staticmethod
    # def _circle_circle_overlap(body_a, body_b):
    #     """Return True if two Circles overlap."""
    #     x1, y1, r1 = body_a.x, body_a.y, body_a.radius
    #     x2, y2, r2 = body_b.x, body_b.y, body_b.radius
    #     return (x2 - x1) ** 2 + (y1 - y2) ** 2 <= (r1 + r2) ** 2
    #
    # @staticmethod
    # def _box_box_overlap(body_a, body_b):
    #     """Return True if two Boxes overlap."""
    #     aleft, atop, aright, abottom = body_a.aabb
    #     bleft, btop, bright, bbottom = body_b.aabb
    #     return bleft < aright and bright > aleft and btop < abottom and bbottom > atop
    #
    # @staticmethod
    # def _get_max_aabb_overlap(static_body, moveable_body):
    #     aleft, atop, aright, abottom = static_body
    #     bleft, btop, bright, bbottom = moveable_body
    #     left = (aleft - bright, "left")
    #     top = (btop - abottom, "top")
    #     right = (-(aright - bleft), "right")
    #     bottom = (-(bbottom - atop), "bottom")
    #     return max(left, bottom, right, top)

    #########################
    # Shape response methods
    #########################

    # @staticmethod
    # def _circle_circle_response(bodya, bodyb):
    #
    #     distance = ((bodya.x - bodyb.x) ** 2 + (bodya.y - bodyb.y) ** 2) ** 0.5
    #     overlap = bodya.radius + bodyb.radius - distance
    #     radians = _math.atan2(bodyb.y - bodya.y, bodya.x - bodyb.x)
    #
    #     velx = -_math.cos(radians) * overlap
    #     vely = _math.sin(radians) * overlap
    #
    #     return velx / bodya.mass, vely / bodya.mass, velx / bodyb.mass, vely / bodyb.mass
    #
    # @staticmethod
    # def _circle_static_circle_response(bodya, bodyb):
    #
    #     distance = ((bodya.x - bodyb.x) ** 2 + (bodya.y - bodyb.y) ** 2) ** 0.5
    #     overlap = bodya.radius + bodyb.radius - distance
    #     radians = _math.atan2(bodyb.y - bodya.y, bodya.x - bodyb.x)
    #
    #     velx = -_math.cos(radians) * overlap
    #     vely = _math.sin(radians) * overlap
    #     return -velx, -vely
    #
    # def _box_static_box_response(self, bodya, bodyb):
    #     overlap, side = self._get_max_aabb_overlap(bodya.aabb, bodyb.aabb)
    #
    #     if side == "top":
    #         return 0, overlap
    #     if side == "bottom":
    #         return 0, -overlap
    #     if side == "left":
    #         return -overlap, 0
    #     if side == "right":
    #         return overlap, 0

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

        # Next, handle collision response

        for body in self.bodies:

            if body.typeid == _BOX:
                for static_body in self.static_bodies:

                    if static_body.typeid == _BOX:
                        res = self._box_static_box(body, static_body)
                    elif static_body.typeid == _CIRCLE:
                        print("Unsupported  box - static_circle")

            elif body.typeid == _CIRCLE:
                for static_body in self.static_bodies:

                    if static_body.typeid == _BOX:
                        res = self._circle_static_box(body, static_body)
                    elif static_body.typeid == _CIRCLE:
                        res = self._circle_static_circle(body, static_body)
