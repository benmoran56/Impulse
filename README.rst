Impulse is a pure Python 2D rigid-body physics library.

What is Impulse?
================
An extremely simple, single-file, pure Python physics library for 2D games.
Rigid body only (no deformations), no rotation of objects, and a select number
of body shapes (such as Circle and Box). Even though there are already many
existing physics libraries available, such as Pymunk, PyBox2D, PyODE, etc.,
I felt that there was room for something more basic. In particular, for 2D
games that only need basic collision detection and resolution.

What can it do?
===============
Impulse only does the very basics. You can create a `Space`, and populate it
with simple rigid-body shapes, such as Boxes and Circles. These bodies can
have mass, and the `Space` can have gravity. Options are limited, but enough
control is available to provide some adjustments to how things feel.

