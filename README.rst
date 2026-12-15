Impulse is a pure Python 2D rigid-body physics library.

What is Impulse?
================
An extremely simple, single-file, pure Python physics library for 2D games.
Rigid body only (no deformations), no rotation of objects, and a select number
of body shapes (such as Circle and Box). Even though there are already many
excellent physics libraries already available, such as Pymunk, PyBox2D, etc.,
there is space for something much simpler for those needing only minimal
collision detection and resolution.

What can it do?
===============
Impulse only does the very basics. You create a ``Space``, and populate it
with simple rigid-body shapes, such as Boxes and Circles. These bodies can
have mass, and the ``Space`` can have gravity. Options are limited, but enough
control is available to provide some adjustments to how things feel.

Collision types and contacts
============================
Every body may carry a free-form ``type`` attribute (e.g. ``"wall"``, ``"player"``,
``"trigger"``) and an optional ``tag`` id (e.g. an entity id). Impulse doesn't
use these fields internally; they are simply carried on the contacts it reports,
so a caller can tell *what* collided with *what* and map the pair straight back
onto its own objects.

Each :meth:`Space.step` rebuilds ``Space.events`` with one ``Contact`` per
*tracked* touching pair -- ``a``, ``b``, the contact normal/depth, a ``sensor``
flag and a ``phase`` of ``"begin"``, ``"stay"`` or ``"end"``. Only the pairs you
care about are tracked:

* sensors (``sensor=True``) always report, so triggers simply work;
* solid bodies report only when they opt in with ``report=True``.

``type``, ``tag``, ``sensor`` and ``report`` are ordinary constructor arguments,
and :meth:`Box.from_aabb` builds a box straight from a ``(left, bottom, right,
top)`` rectangle. Everything else is resolved as usual but stays quiet, so a
space full of walls does not spam events. Contacts map straight back onto game
objects through the bodies' ``type``/``tag`` fields, without impulse knowing
anything about the surrounding engine.

.. code-block:: python

    space = impulse.Space()
    trigger = impulse.Box(100, 0, 20, 200, mass=None,
                          type="trigger", sensor=True)
    player = impulse.Circle(0, 0, 8, mass=1, type="player")
    space.add(trigger, player)

    ...
    space.step()
    for contact in space.events:
        if contact.phase == "begin":
            print(contact.a.type, "hit", contact.b.type, "depth", contact.depth)

``step()`` advances one fixed ``FIXED_DT`` (1/60 s) step. To run physics in
real time at any frame rate, pass the elapsed seconds instead:
``space.step(dt)`` accumulates them and runs the corresponding number of
substeps.

Proximity zones
===============
A body may also carry a ``trigger`` distance, which grows its own shape into a
non-solid *zone*: every dynamic body that comes within that extra distance is
reported as a sensor contact (``sensor=True``) each :meth:`Space.step`, with the
usual ``"begin"``/``"stay"``/``"end"`` phases. The zone is derived from the
body's live position, so it tracks a moving body for free and needs no separate
object. It never moves anything, sees only dynamic bodies, and a mutual pair of
zoned bodies reports once.

This is the natural way to make a moving body "aware" of its surroundings --
an NPC's talking range, an aggro radius, a pressure plate around a pushable
crate -- without a manual scan every frame:

.. code-block:: python

    npc = impulse.Circle(200, 200, 8, mass=100, type="npc", trigger=32)
    player = impulse.Circle(0, 0, 8, mass=1, type="player")
    space.add(npc, player)

    ...
    space.step()
    for contact in space.events:
        if contact.phase == "begin" and contact.other(player) is npc:
            print("player entered talking range")


Spatial queries
===============
:meth:`Space.step` reports *contacts*; sometimes you only want to ask "what is
near here". :meth:`Space.query_aabb` is the broadphase query: give it a
``(left, bottom, right, top)`` rectangle and it returns the bodies whose own
AABB overlaps it. By default it searches static and sensor bodies; pass
``dynamic=True`` to include the moving bodies too (as of the last ``step``).

.. code-block:: python

    # NPCs near the player's (slightly enlarged) box:
    for body in space.query_aabb(player_aabb, dynamic=True):
        if body.type == "npc":
            ...

The hits are broadphase candidates -- an AABB overlap test, not a verified
contact -- so re-test the shape when precision matters.



Project layout
==============
::

    impulse.py     the library (single module, no dependencies)
    benchmark.py   the benchmark suite (see below)
    tests/         the pytest suite
    pyproject.toml packaging and tool configuration
    LICENSE        MIT license

Running the tests
=================
The test suite is pytest-based and needs no installation:

.. code-block:: console

    python3 -m pytest

(Or ``pip install -e .[test]`` first, if you prefer an installed package.)

Benchmarking
============
``benchmark.py`` runs the benchmark suite: a body-count scaling curve with
120 fps capacity, stress scenes at several cell sizes, a hotel-like small
scene, a dense trigger-crowd event-path measurement and a static-wall
broadphase cost. It prints to stdout by default:

.. code-block:: console

    python3 benchmark.py                    # every scenario
    python3 benchmark.py --scenario crowd   # a subset (comma-separated)
    python3 benchmark.py --plot             # show the charts in a window
    python3 benchmark.py --profile 1600     # cProfile the trigger crowd

``--plot`` needs matplotlib (``pip install matplotlib``, or
``pip install -e .[plot]``). Every scene keeps strong references to its
bodies: ``Space`` stores bodies weakly, and an unretained body is collected
before it is ever measured.

Limitations
===========
Impulse is deliberately minimal; these limits are by design:

* Collision response is positional only -- no impulses, restitution,
  friction or momentum transfer, and a single solver pass (no iterative
  stacking).
* Velocities are in "per step" units. ``step()`` runs one fixed ``FIXED_DT``
  (1/60 s) substep; ``step(dt)`` runs as many substeps as the accumulated
  real time covers.
* ``drag`` is the *retained* velocity fraction: ``drag=1`` is frictionless,
  while the default ``drag=0`` consumes all velocity every step.
* Gravity is mass-independent (``vely -= gravity``), so every body free-falls
  at the same rate; the terminal-velocity clamp is ``-gravity * 8``.
* No continuous collision detection: fast bodies can tunnel through thin
  statics.
* Bodies are held weakly: keep a strong reference or the body leaves the
  simulation. This is intentional -- it pairs with GC/ECS worlds.
