from random import randint
from multiprocessing import Process, Queue, Pipe
import struct
import sys
import time

ADD = 0
DEL = 1
UPD = 2


class Item:
    def __init__(self, x=0, y=0):
        self.ident = None
        self.space = None
        self._x = x
        self._y = y

    def _auto_upd_cmd(self):
        return struct.pack(b'BIii', UPD, self.ident, self._x, self._y)

    def _send_cmd(self):
        self.space.send_command(self._auto_upd_cmd())

    @property
    def x(self):
        return self._x

    @x.setter
    def x(self, value):
        self._x = value
        self._send_cmd()

    @property
    def y(self):
        return self._y

    @y.setter
    def y(self, value):
        self._y = value
        self._send_cmd()

    @property
    def position(self):
        return self._x, self._y

    @position.setter
    def position(self, value):
        self._x, self._y = value
        self._send_cmd()

    def __del__(self):
        if self.space:
            self.space.delete_item(self.ident)


class Space(Process):
    def __init__(self):
        super().__init__()
        self.daemon = True
        self.pipe_in, self.pipe_out = Pipe(duplex=True)
        self.items = {}
        self.next_id = 0
        self._pending_commands = []
        self._command_buffer = bytearray()
        self._command_buffer_out = bytearray()

    def _parse_raw_bytes(self, commands):  # commands is bytes-like
        print(commands)
        while commands:
            cmd = commands[0]
            if cmd == ADD:
                ident, x, y = struct.unpack(b'Iii', commands[1:13])
                self.items[ident] = Item(x, y)
                commands = commands[13:]
            elif cmd == DEL:
                (ident,) = struct.unpack(b'I', commands[1:5])
                del self.items[ident]
                commands = commands[5:]
            elif cmd == UPD:
                pass

    @staticmethod
    def _autopack(*command):
        cmd = command[0]
        # print(*command)
        if cmd == ADD:
            return struct.pack(b'cIii', cmd.to_bytes(1, byteorder=sys.byteorder), *command[1:4])
        elif cmd == DEL:
            return struct.pack(b'cI', cmd.to_bytes(1, byteorder=sys.byteorder), *command[1:2])

    def run(self):
        while True:
            if self.pipe_in.poll():
                commands = self.pipe_in.recv_bytes()
                self._parse_raw_bytes(commands)

            #print("Items in dict: ", self.items.keys())
            # Step physics world from here...
            # Anything that moves should send an UPD command back.

    def create_item(self, x=0, y=0):
        ident = self.next_id
        self.next_id += 1
        self._command_buffer += self._autopack(ADD, ident, x, y)
        item = Item(x, y)
        item.ident = ident
        item.space = self
        return item

    def add_command(self, bytes_like):
        self._command_buffer += bytes_like

    def add_command_out(self, bytes_like):
        self._command_buffer_out += bytes_like

    def delete_item(self, ident):
        print("deleting", ident)
        self._command_buffer += self._autopack(DEL, ident)

    def step(self):
        # Queue get here, and update movement locally
        #print(self._command_buffer)
        self.pipe_in.send_bytes(self._command_buffer)
        self._command_buffer.clear()

        self.pipe_out.send_bytes(self._command_buffer_out)
        self._command_buffer_out.clear()


class CommandIO:
    def __init__(self, b=b"", space=None):
        self.b = b
        if not space:
            self.space = Space()
        else:
            self.space = space
        self.write(self.b)

    def write(self, b):  # simple unbuffered write class
        self.space.add_command(b)
        return len(b)

    def readable(self):
        return False

    def read(self):
        return None


if __name__ == '__main__':
    space = Space()
    space.start()

    items = []
    # ADD a bunch of new items:
    for i in range(10):
        itemx, itemy = randint(0, 100), randint(0, 100)
        items.append(space.create_item(itemx, itemy))

    # Update the simulation:
    space.step()
    time.sleep(1)

    # Simulate "locally" deleted items:
    items.pop(0)
    items.pop(3)
    items.pop(4)
    items.pop(6)

    # Update the simulation:
    space.step()

    time.sleep(4)
    print("Exiting.")
