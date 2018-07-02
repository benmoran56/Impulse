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
    def __init__(self, x=0, y=0):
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

        self.boxes = set()
        self.circles = set()
        self.static_boxes = set()
        self.static_circles = set()

    def add_box(self, box):
        if not box.mass:
            self.static_boxes.add(box)
        else:
            self.boxes.add(box)

    def add_circle(self, circle):
        if not circle.mass:
            self.static_circles.add(circle)
        else:
            self.circles.add(circle)

    @_lru_cache()
    def _aabb_to_aabb(self, aabb1, aabb2):
        aleft, atop, aright, abottom = aabb1
        bleft, btop, bright, bbottom = aabb2
        return bleft < aright and bright > aleft and btop < abottom and bbottom > atop

    @_lru_cache()
    def _circle_to_circle(self, x1, y1, r1, x2, y2, r2):
        return (x2 - x1) ** 2 + (y1 - y2) ** 2 <= (r1 + r2) ** 2

    @_lru_cache()
    def _aabb_to_circle(self, aabb, circle_x, circle_y, circle_r):
        pass

    @staticmethod
    @_lru_cache()
    def degrees_to_vec(degrees):
        r = _math.radians(degrees)
        return Vec2(_math.cos(r), _math.sin(r))

    @staticmethod
    def _calc_angle(player_x, player_y, enemy_x, enemy_y):
        return _math.atan2(enemy_y - player_y, player_x - enemy_x)

    @staticmethod
    def _convert_to_polar(radians, velocity):
        return velocity * _math.cos(radians), velocity * _math.sin(radians)

    def step(self, dt):

        # TODO: account for dt when calculating velocity

        for box in self.boxes:
            box.position += box.velocity

        for circle in self.circles:
            circle.position += circle.velocity

        for boxa in self.boxes:
            for boxb in self.boxes:
                if not boxa == boxb:
                    if self._aabb_to_aabb(boxa.aabb, boxb.aabb):
                        boxa.position -= boxa.velocity * Vec2(1.1, 1.1) - boxb.velocity

                    # print(_math.degrees(self._face_player(*boxa.position, *boxb.position)))
