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


@_autoslots
class Box:
    def __init__(self, x, y, width, height, mass=None):
        self.x = x
        self.y = y
        self.width = width
        self.height = height
        self.mass = mass

    @property
    def aabb(self):
        return self.x, self.y, self.x + self.width, self.y + self.height


@_autoslots
class Circle:
    def __init__(self, x, y, radius, mass=None):
        self.x = x
        self.y = y
        self.radius = radius
        self.mass = mass

    @property
    def aabb(self):
        r = self.radius
        return self.x - r, self.y - r, self.x + r, self.y + r


class Space:
    def __init__(self, gravity=0):
        self.gravity = gravity

        self.boxes = set()
        self.circles = set()

        self.static_boxes = set()
        self.static_circles = set()

        self.next_id = 0

    def add_box(self, x, y, width, height):
        self.boxes.add(Box(x, y, width, height))

    def add_circle(self, x, y, radius):
        self.circles.add(Circle(x, y, radius))

    @staticmethod
    def _aabb_to_aabb(box_a, box_b):
        aleft, atop, aright, abottom = box_a.aabb
        bleft, btop, bright, bbottom = box_b.aabb
        if not bleft < aright and bright > aleft and btop < abottom and bbottom > atop:
            left = (aleft - bright, "left")
            top = (btop - abottom, "top")
            right = (-(aright - bleft), "right")
            bottom = (-(bbottom - atop), "bottom")
            return max(left, bottom, right, top)
        return False

    @staticmethod
    def _circle_to_circle(circle_a, circle_b):
        x1, y1, r1 = circle_a.x, circle_a.y, circle_a.radius
        x2, y2, r2 = circle_b.x, circle_b.y, circle_b.radius
        return (x2 - x1) ** 2 + (y1 - y2) ** 2 <= (r1 + r2) ** 2

    def step(self, dt):
        pass
