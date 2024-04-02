import random
import math

import impulse
import pyglet
import esper

from pyglet.shapes import Circle, Rectangle


FPS = 60
RESOLUTION = 720, 480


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
        for ent, (circle, cmd, _) in self.world.get_components(impulse.Circle, Command, Player):
            velx, vely = self._calc_vel(cmd.left, cmd.right, cmd.up, cmd.down, length=3)
            circle.velx = velx
            circle.vely = vely


class PhysicsProcessor(esper.Processor):

    def process(self, dt):
        for ent, (phyx_box, rectangle) in self.world.get_components(impulse.Box, Rectangle):
            rectangle.position = phyx_box.x, phyx_box.y

        for ent, (phys_circ, circle) in self.world.get_components(impulse.Circle, Circle):
            circle.position = phys_circ.x, phys_circ.y


###############################################
#  Initialize pyglet window and graphics batch:
###############################################
window = pyglet.window.Window(width=RESOLUTION[0], height=RESOLUTION[1], caption="Impulse example")
batch = pyglet.graphics.Batch()
space = impulse.Space(gravity=0.005, drag=0.94)

# Initialize Esper world, and create a "player" Entity with a few Components:
world = esper.World()
player = world.create_entity()
world.add_component(player, Circle(x=100, y=100, radius=25, batch=batch))
world.add_component(player, space.create_circle(x=100, y=100, radius=25))
world.add_component(player, Command())
world.add_component(player, Player())

for i in range(25):
    x = random.randint(0, RESOLUTION[0])
    y = random.randint(0, RESOLUTION[1])
    world.create_entity(Circle(x=x, y=x, radius=25, batch=batch, color=(55, 55, 100)),
                        space.create_circle(x, y, radius=25, mass=None))
    x = random.randint(0, RESOLUTION[0])
    y = random.randint(0, RESOLUTION[1])
    world.create_entity(Rectangle(x=x, y=y, width=25, height=25, batch=batch, color=(55, 100, 55)),
                        space.create_box(x, y, 25, 25, mass=None))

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
