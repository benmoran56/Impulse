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
    def __init__(self, x, y):
        self.x = x
        self.y = y

    def __add__(self, other):
        return Vec2(self.x + other.x, self.y + other.y)

    def __sub__(self, other):
        return Vec2(self.x - other.x, self.y - other.y)

    def __mul__(self, other):
        return Vec2(self.x * other.x, self.y * other.y)

    def __iter__(self):
        yield self.x
        yield self.y

    def __repr__(self):
        return f"Vec2({self.x},{self.y})"


@_autoslots
class Box:
    def __init__(self, x, y, width, height, mass=None):
        self.position = Vec2(x, y)
        self.velocity = Vec2(0, 0)
        self.width = width
        self.height = height
        self.mass = mass

    @property
    def aabb(self):
        x, y = self.position
        return x, y, x + self.width, y + self.height


@_autoslots
class Circle:
    def __init__(self, x, y, radius, mass=None):
        self.position = Vec2(x, y)
        self.velocity = Vec2(0, 0)
        self.radius = radius
        self.mass = mass

    @property
    def aabb(self):
        x, y = self.position
        r = self.radius
        return x - r, y - r, x + r, y + r


class Space:
    def __init__(self, gravity=0):
        self.gravity = gravity

        self.boxes = set()
        self.circles = set()

        self.static_boxes = set()
        self.static_circles = set()

        self.next_id = 0

    def add_box(self, x, y, width, height, mass=None):
        if mass is None:
            self.static_boxes.add(Box(x, y, width, height, mass))
        else:
            self.boxes.add(Box(x, y, width, height, mass))

    def add_circle(self, x, y, radius, mass=None):
        if mass in None:
            self.static_circles.add(Circle(x, y, radius, mass))
        else:
            self.circles.add(Circle(x, y, radius, mass))

    @_lru_cache()
    def _aabb_to_aabb(self, aabb1, aabb2):
        aleft, atop, aright, abottom = aabb1
        bleft, btop, bright, bbottom = aabb2
        if not bleft < aright and bright > aleft and btop < abottom and bbottom > atop:
            left = (aleft - bright, "left")
            top = (btop - abottom, "top")
            right = (-(aright - bleft), "right")
            bottom = (-(bbottom - atop), "bottom")
            return max(left, bottom, right, top)
        return False

    @_lru_cache()
    def _circle_to_circle(self, x1, y1, r1, x2, y2, r2):
        return (x2 - x1) ** 2 + (y1 - y2) ** 2 <= (r1 + r2) ** 2

    def step(self, dt):
        for box in self.boxes:
            box.position += box.velocity

        for circle in self.circles:
            circle.position += circle.velocity
