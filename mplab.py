import time
import struct

from random import randint
from weakref import WeakValueDictionary
from multiprocessing import Process, Pipe


ADD = 0
DEL = 1
UPD = 2


class Body:
    def __init__(self, x, y, ident, space):
        self._x = x
        self._y = y
        self.ident = ident
        self.space = space

    def _send_update(self):
        self.space.command_buffer += struct.pack('4f', UPD, self.ident, self._x, self._y)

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
            self.space.command_buffer += struct.pack('4f', DEL, self.ident, 0, 0)


class ProcessRectangle:
    def __init__(self, x, y, width, height):
        self.x = x
        self.y = y
        self.width = width
        self.height = height

    @property
    def aabb(self):
        return self.x, self.y, self.x + self.width, self.y + self.height


class Space(Process):
    def __init__(self, gravity=0, drag=0):
        self.cmd_pipe_local, self.cmd_pipe_process = Pipe(duplex=True)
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
            cmd, ident, x, y = struct.unpack('4f', commands[0:16])

            if cmd == ADD:
                self._process_items[ident] = ProcessRectangle(x, y, 30, 30)

            elif cmd == DEL:
                del self._process_items[ident]

            elif cmd == UPD:
                self._process_items[ident].x = x
                self._process_items[ident].y = y

            commands = commands[16:]

    def run(self):
        while self.is_alive():
            commands = self.cmd_pipe_process.recv_bytes()
            self._parse_raw_bytes(commands)

            # print("Items in dict: ", self.items.keys())
            # Step physics world from here...
            # Anything that moves should send an UPD command back.

    @staticmethod
    def _autopack(cmd, ident, x=0, y=0):
        return struct.pack('4f', cmd, ident, x, y)

    def create_box(self, x, y, width=0, height=0, mass=None):
        ident = self.next_id
        self.next_id += 1
        self.command_buffer += self._autopack(ADD, ident, x, y)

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
            pass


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
