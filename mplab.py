import time

from random import randint
from multiprocessing import Process, Queue


ADD = 0
DEL = 1


class Item:
    def __init__(self, x=0, y=0):
        self.ident = None
        self.galaxy = None
        self.x = x
        self.y = y

    def __del__(self):
        if self.galaxy:
            self.galaxy.delete_item(self.ident)


class Space(Process):
    def __init__(self):
        super().__init__()
        self.daemon = True
        self.command_queue = Queue()
        self.event_queue = Queue()

        self.items = {}

        self.next_id = 0
        self._pending_commands = []

    def _parse_command(self, command):
        cmd, ident, *position = command
        if cmd == ADD:
            self.items[ident] = Item(*position)
        elif cmd == DEL:
            del self.items[ident]

    def run(self):
        while True:
            commands = self.command_queue.get()
            for cmd in commands:
                self._parse_command(cmd)
            print("Items in dict: ", self.items.keys())
            # Step physics world from here...

    def create_item(self, x=0, y=0):
        ident = self.next_id
        self.next_id += 1
        self._pending_commands.append((ADD, ident, (x, y)))
        item = Item(x, y)
        item.ident = ident
        item.galaxy = self
        return item

    def delete_item(self, ident):
        self._pending_commands.append((DEL, ident))

    def step(self):
        self.command_queue.put(self._pending_commands)


space = Space()
space.start()


items = []
# ADD a bunch of new items:
for i in range(10):
    x, y = randint(0, 100), randint(0, 100)
    items.append(space.create_item(x, y))


space.step()
time.sleep(1)

items.pop(0)
items.pop(3)
items.pop(4)
items.pop(6)

space.step()

time.sleep(4)
print("Exiting.")
