import time
import struct
import multiprocessing

from random import randint
from weakref import WeakValueDictionary
from multiprocessing import Process, Pipe, Queue


ADD = 0
DEL = 1
UPD = 2


class Body:
    def __init__(self, x, y, ident, space):
        self._x = x
        self._y = y
        self.velx = 0
        self.vely = 0
        self.ident = ident
        self.space = space

    def _send_update(self):
        self.space.command_buffer += struct.pack('5f', UPD, self.ident, self._x, self._y, 0)

    @property
    def x(self):
        return self._x

    @x.setter
    def x(self, value):
        self._x = value
        self._send_update()

    @property
    def y(self):
        return self._y

    @y.setter
    def y(self, value):
        self._y = value
        self._send_update()

    @property
    def position(self):
        return self._x, self._y

    @position.setter
    def position(self, value):
        self._x, self._y = value
        self._send_update()

    def __del__(self):
        if self.space:
            self.space.command_buffer += struct.pack('5f', DEL, self.ident, 0, 0, 0)


class ProcessRectangle:
    def __init__(self, ident, x, y, width, height, mass=0):
        self.ident = ident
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


class Space(Process):
    def __init__(self, gravity=0, drag=0):
        self.cmd_pipe_local, self.cmd_pipe_process = Pipe(duplex=True)
        self.reply_queue = Queue()

        self.command_buffer = bytearray()
        self.command_buffer_out = bytearray()

        self._process_items = {}
        self._local_items = WeakValueDictionary()
        self.next_id = 0

        self.gravity = gravity
        self.terminal = -gravity * 8
        self.drag = drag

        self.bodies = set()
        self.static_bodies = set()

        # Create Process:
        super().__init__(daemon=True)
        self.start()

    def _parse_raw_bytes(self, commands):
        while commands:
            cmd, ident, x, y, mass = struct.unpack('5f', commands[0:20])
            if cmd == ADD:
                body = ProcessRectangle(ident, x, y, 30, 30, mass)
                if mass == 0:
                    self.static_bodies.add(body)
                else:
                    self.bodies.add(body)
                self._process_items[ident] = body

            elif cmd == DEL:
                del self._process_items[ident]

            elif cmd == UPD:
                self._process_items[ident].x = x
                self._process_items[ident].y = y

            commands = commands[20:]

    @staticmethod
    def _autopack(cmd, ident, x=0, y=0, mass=0):
        return struct.pack('5f', cmd, ident, x, y, mass)

    # @staticmethod
    # def _autopack_cmd(cmd, ident, *args):
    #     fmt = f"{2 + len(args)}f"
    #     return struct.pack(fmt, cmd, ident, *args)
    #
    # @staticmethod
    # def _autounpack_cmd(commands):
    #     while commands:
    #         cmd, length = commands[:8]
    #         num_bytes = length * 4
    #         args = struct.unpack(f'{length}f', commands[8:num_bytes])
    #         print(cmd, args)

    def create_box(self, x, y, width=0, height=0, mass=0):
        ident = self.next_id
        self.next_id += 1
        self.command_buffer += self._autopack(ADD, ident, x, y, mass)

        # Return created body:
        body = Body(x, y, ident, self)
        self._local_items[ident] = body
        return body

    def delete_item(self, ident):
        self.command_buffer += self._autopack(DEL, ident)

    def step(self, *dt):
        # Send pending commands to Remote Process:
        self.cmd_pipe_local.send_bytes(self.command_buffer)
        self.command_buffer.clear()

        # Handle commands received back:
        if self.cmd_pipe_local.poll():
            data_back = self.cmd_pipe_local.recv_bytes()
            print(data_back)

    def run(self):
        while self.is_alive():
            data_in = self.cmd_pipe_process.recv_bytes()
            self._parse_raw_bytes(data_in)
            self._update_bodies()

            if self.command_buffer_out:
                self.cmd_pipe_local.send_bytes(self.command_buffer_out)
                self.command_buffer_out.clear()

    def _update_bodies(self):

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

        box_box_overlap = self._box_box_overlap
        box_staticbox_response = self._box_staticbox_response

        for body in self.bodies:
            for static_body in self.static_bodies:
                if box_box_overlap(body, static_body):
                    resx, resy = box_staticbox_response(body, static_body)
                    body.x += resx
                    body.y += resy
                    self.command_buffer_out += self._autopack(UPD, body.ident, body.x, body.y)

    @staticmethod
    def _box_box_overlap(body_a, body_b):
        """Return True if two Boxes overlap."""
        aleft, atop, aright, abottom = body_a.aabb
        bleft, btop, bright, bbottom = body_b.aabb
        return bleft < aright and bright > aleft and btop < abottom and bbottom > atop

    @staticmethod
    def _get_max_aabb_overlap(static_body, moveable_body):
        aleft, atop, aright, abottom = static_body
        bleft, btop, bright, bbottom = moveable_body
        left = (aleft - bright, "left")
        top = (btop - abottom, "top")
        right = (-(aright - bleft), "right")
        bottom = (-(bbottom - atop), "bottom")
        return max(left, bottom, right, top)

    def _box_staticbox_response(self, bodya, bodyb):
        overlap, side = self._get_max_aabb_overlap(bodya.aabb, bodyb.aabb)

        if side == "top":
            return 0, overlap
        if side == "bottom":
            return 0, -overlap
        if side == "left":
            return -overlap, 0
        if side == "right":
            return overlap, 0


if __name__ == '__main__':
    space = Space()

    local_items = []
    local_shapes = []
    # ADD a bunch of new items:
    for i in range(10):
        itemx, itemy = randint(0, 100), randint(0, 100)
        local_items.append(space.create_box(itemx, itemy))

    # Update the simulation:
    space.step()
    time.sleep(1)

    local_items[0].position = 99, 99

    space.step()

    # Simulate "locally" deleted items:
    print("Delete local items:")
    local_items.pop(0)
    local_items.pop(3)
    local_items.pop(4)
    local_items.pop(6)

    # Update the simulation:
    space.step()

    time.sleep(4)
    print("Exiting.")
