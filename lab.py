import random
import math

import impulse
import pyglet
import esper

from functools import lru_cache


FPS = 60
RESOLUTION = 720, 480


class Shape:
    _x = _y = 0

    @property
    def position(self):
        return self._x, self._y

    @position.setter
    def position(self, value):
        self._x, self._y = value
        self._update_vlist()

    def _update_vlist(self):
        pass


class Circle(Shape):
    def __init__(self, x, y, radius, batch, color=(50, 50, 255)):
        self._x = x
        self._y = y
        self.radius = radius
        self.step = 0.5
        self.color = color
        self.vlist = batch.add(39, pyglet.gl.GL_TRIANGLES, None, 'v2f', 'c3B')
        self._update_vlist()

    @lru_cache()
    def _outer_points(self, radius, step):
        angle = 0
        points = []
        while angle < 2 * math.pi:
            # calculate x, y from a vector with known length and angle
            points.append(radius * math.cos(angle))  # x
            points.append(radius * math.sin(angle))  # y
            angle += step
        return points

    def _update_vlist(self):
        x = self._x
        y = self._y
        points = self._outer_points(self.radius, self.step)

        vertices = []
        last = None
        for point in zip(points[0::2], points[1::2]):
            if not last:
                last = point
                continue
            triangle = x, y, x + last[0], y + last[1], x + point[0], y + point[1]
            vertices.extend(triangle)
            last = point

        vertices.extend((x, y, x + points[0], y + points[1], x + points[-2], y + points[-1]))

        self.vlist.vertices[:] = vertices
        self.vlist.colors[:] = list(self.color * 39)


class Square(Shape):
    def __init__(self, x, y, width, height, batch, color=(50, 50, 255)):
        self._x = x
        self._y = y
        self._width = width
        self._height = height
        self.color = color
        self.vlist = batch.add(4, pyglet.gl.GL_QUADS, None, 'v2f', 'c3B')
        self._update_vlist()

    def _update_vlist(self):
        x = self._x
        y = self._y
        w = self._width
        h = self._height
        self.vlist.colors[:] = list(self.color * 4)
        self.vlist.vertices[:] = [x, y, x+w, y, x+w, y+h, x, y+h]


##################################
#  Define some Components:
##################################
class Velocity:
    def __init__(self, x=0.0, y=0.0):
        self.x = x
        self.y = y


class Command:
    def __init__(self):
        self.up = False
        self.down = False
        self.left = False
        self.right = False


class Player:
    pass


################################
#  Define some Processors:
################################
class CommandProcessor(esper.Processor):
    def __init__(self, minx, maxx, miny, maxy):
        super().__init__()
        self.minx = minx
        self.miny = miny
        self.maxx = maxx
        self.maxy = maxy

    @staticmethod
    def _calc_vel(left, right, up, down, length=1):
        vec_x = -left + right
        vec_y = -down + up
        d = math.atan2(vec_x, vec_y) / math.pi * 180
        vel_x = round(math.sin(math.radians(d)), 3) * length
        d = math.atan2(vec_y, vec_x) / math.pi * 180
        vel_y = round(math.sin(math.radians(d)), 3) * length

        return vel_x, vel_y

    def process(self, dt):
        # for ent, (shape, cmd, _) in self.world.get_components(impulse.Circle, Command, Player):
        for ent, (shape, cmd, _) in self.world.get_components(impulse.Box, Command, Player):
            velx, vely = self._calc_vel(cmd.left, cmd.right, cmd.up, cmd.down, length=3)
            shape.velx = velx
            shape.vely = vely


class PhysicsProcessor(esper.Processor):

    def process(self, dt):
        for ent, (box, square) in self.world.get_components(impulse.Box, Square):
            square.position = box.x, box.y

        for ent, (phys_circ, circle) in self.world.get_components(impulse.Circle, Circle):
            circle.position = phys_circ.x, phys_circ.y


###############################################
#  Initialize pyglet window and graphics batch:
###############################################
window = pyglet.window.Window(width=RESOLUTION[0],
                              height=RESOLUTION[1],
                              caption="Impulse example",
                              resizable=True)
batch = pyglet.graphics.Batch()
space = impulse.Space(gravity=0.005, drag=0.94)

# Initialize Esper world, and create a "player" Entity with a few Components:
SIZE = 30

world = esper.World()
player = world.create_entity()
world.add_component(player, Command())
world.add_component(player, Player())
world.add_component(player, Square(x=100, y=100, width=SIZE, height=SIZE, batch=batch))
world.add_component(player, space.create_box(x=100, y=100, width=30, height=30, mass=5))
#world.add_component(player, Circle(x=100, y=100, radius=SIZE/2, batch=batch))
#world.add_component(player, space.create_circle(x=100, y=100, radius=SIZE/2))

for i in range(10):
    x = random.randint(55, RESOLUTION[0])
    y = random.randint(55, RESOLUTION[1])
    world.create_entity(Square(x=x, y=y, width=SIZE, height=SIZE, batch=batch, color=(55, 55, 100)),
                        space.create_box(x, y, width=SIZE, height=SIZE, mass=None))
    # world.create_entity(Circle(x, y, radius=SIZE/2, batch=batch, color=(55, 11, 22)),
    #                     space.create_circle(x, y, 15))

x = y = 10
for i in range(10):
    world.create_entity(Square(x=x, y=x, width=SIZE, height=SIZE, batch=batch, color=(55, 55, 100)),
                        space.create_box(x, y, width=SIZE, height=SIZE, mass=None))
    y += SIZE

x = 10 + SIZE
y = 10
for i in range(10):
    world.create_entity(Square(x=x, y=x, width=SIZE, height=SIZE, batch=batch, color=(55, 55, 100)),
                        space.create_box(x, y, width=SIZE, height=SIZE, mass=None))
    x += SIZE


# Create some Processor instances, and asign them to the World to be processed:
world.add_processor(CommandProcessor(minx=0, miny=0, maxx=RESOLUTION[0], maxy=RESOLUTION[1]))
world.add_processor(PhysicsProcessor())


################################################
#  Set up pyglet events for input and rendering:
################################################

keymap = {pyglet.window.key.UP: "up",
          pyglet.window.key.DOWN: "down",
          pyglet.window.key.LEFT: "left",
          pyglet.window.key.RIGHT: "right"}


@window.event
def on_key_press(key, mod):
    if key in keymap:
        for ent, command in world.get_component(Command):
            setattr(command, keymap[key], True)


@window.event
def on_key_release(key, mod):
    if key in keymap.keys():
        for ent, command in world.get_component(Command):
            setattr(command, keymap[key], False)


@window.event
def on_draw():
    # Clear the window:
    window.clear()
    # Draw the batch of Renderables:
    batch.draw()


####################################################
#  Schedule a World update and start the pyglet app:
####################################################
if __name__ == "__main__":
    # NOTE!  schedule_interval will automatically pass a "delta time" argument
    #        to world.process, so you must make sure that your Processor classes
    #        account for this. See the example Processors above.
    pyglet.clock.schedule_interval(space.step, interval=1.0/FPS)
    pyglet.clock.schedule_interval(world.process, interval=1.0/FPS)
    pyglet.app.run()
