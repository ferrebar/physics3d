# physics3d

[ferrebar/physics3d](https://pkg.ferron-lang.dev/@ferrebar/physics3d) · `anvil add ferrebar/physics3d`

Rigid body simulation for Ferron, using Jolt Physics through a private C ABI.
The game owns the clock, the world and the mapping from bodies to entities.
Each world runs synchronously on the calling thread.

## Run the example

Use Ferron 0.11.0-alpha.5 and a C++17 compiler on Linux. Anvil builds the
vendored CPU library and bridge from source and caches the native archives.
On Linux, the final binary links shared libstdc++ and libgcc_s so the
exception runtime is shared with OpenAL Soft and other C++ libraries.
No network access, CMake, global Jolt installation, GPU or window is required.

```sh
anvil test --locked
cd examples/drop
anvil run --locked
anvil build --release --locked
target/drop
```

The [example](examples/drop/src/main.fer) drops a bouncing ball onto a
floor, reports the impacts and prints the final state after 360 ticks.
Add this dependency to `anvil.toml`.

```toml
[dependencies]
physics3d = { package = "ferrebar/physics3d", version = "^0.1.0" }
```

```fer
use std.geom.Vec3
use physics3d.{BodyInfo, Motion, PhysicsError, Shape, State, World}

fn simulate() -> Result[State, PhysicsError] {
  let world = World.new(Vec3.new(0.0, -9.81, 0.0))?
  let floor = BodyInfo.new(Motion.Static, Shape.Box(Vec3.new(20.0, 1.0, 20.0)), Vec3.new(0.0, -0.5, 0.0))
  world.add(floor)?
  var info = BodyInfo.new(Motion.Dynamic, Shape.Box(Vec3.new(1.0, 1.0, 1.0)), Vec3.new(0.0, 2.0, 0.0))
  info.mass = 2.0
  let cube = world.add(info)?
  world.impulse(cube, Vec3.new(1.0, 0.0, 0.0))?
  for _ in 0..120 {
    world.step(1.0 / 120.0)?
  }
  return world.state(cube)
}
```

## Using the simulation

- Use metres, kilograms, seconds and radians. A box takes **full XYZ
  dimensions**. A sphere takes its radius. A cylinder takes full height and
  radius. A capsule takes the height of the straight section and the radius,
  giving total height `height + 2 * radius`. The local axis is Y. Positions
  are centres. Orientations use `std.geom.Quat` in XYZW order.
- `Motion.Static` is fixed. `Motion.Dynamic` responds to gravity, contacts,
  forces and impulses. `Motion.Kinematic` follows commanded velocities.
  Call `move_kinematic(body, position, rotation, dt)` on each tick, including
  a stationary target when stopping. `teleport` changes the pose immediately
  and preserves velocities. Removing or moving a support wakes sleepers.
- `BodyInfo.new` starts with a mass of 1 kg, friction 0.5, zero restitution,
  gravity scale 1, linear and angular damping 0.05. Set `continuous = true`
  for fast solids. Jolt uses a linear sweep, so spinning thin shapes may
  still need smaller steps. A sensor generates events without a response.
- Tick at a fixed rate, e.g. 120 Hz. Apply `force` and `torque` each tick.
  `impulse` and `angular_impulse` act immediately. `set_velocity` and
  `set_angular_velocity` override the corresponding velocity. Read
  `state(body)` for position, rotation, velocity, angular velocity and the
  active flag. Interpolate successive states for rendering if needed.
- `category` and `mask` are eight-bit fields, initially 1 and 255. Each
  body's mask must include at least one bit of the other body's category.
  `contacts()` snapshots the last step. Read it after each step for
  `ContactKind.Begin`, `Stay` and `End`. Each event contains bodies `a` and
  `b`, a point on A, a normal from A toward B, and a sensor flag. End uses
  the last contact data. Jolt can end a contact on sleep or after removal.
  End alone does not prove that two shapes are spatially separated.
- `raycast(origin, delta)` finds the closest solid on the segment ending at
  `origin + delta`. The returned fraction is in [0, 1]. Starting inside a
  solid returns fraction zero with a normal opposite the ray.
  `raycast_filtered(origin, delta, mask, sensors)` tests membership bits
  and optionally includes sensors. Invalid or zero-length rays miss.
- `point_joint(a, b, anchor)` pins two bodies to a shared world point.
  `distance_joint(a, b, p, q, minimum, maximum)` constrains the separation
  of two world anchors. Use equal limits for a rod or zero minimum for a
  rope. At least one body must be dynamic. `detach(joint)` releases it.

## Ownership and limits

Keep access to a world on one thread. Its scope owns the native bodies
and joints. `world.close()` ends that scope early. Body and joint values
are opaque tokens. Removing a body also removes its joints. Using a stale
token or one from another world returns an error, even after slot reuse.

One world reserves capacity for 8,192 bodies, 32,768 body pairs and 16,384
contact constraints. A capacity error from `step` can follow a partial
simulation update. Dimensions must be in [0.001, 100000] metres, mass at
least 0.0001 kg, friction and damping nonnegative, restitution in [0, 1]
and the timestep in [0.000001, 1] seconds. Numeric inputs must be finite
with magnitude at most 1e9. Use realistic scales and unit quaternions.
Positions use Jolt double precision. Velocities and solver quantities use
single precision.

## Source provenance

[Upstream Jolt Physics v5.7.0](https://github.com/jrouwe/JoltPhysics/tree/cf16769bb0ede9c45d57d06068ff0689e9702f5c)
is pinned to commit `cf16769bb0ede9c45d57d06068ff0689e9702f5c`.
`vendor/Jolt` matches its `Jolt` Git tree exactly. Verify with
`git rev-parse HEAD:vendor/Jolt`, expected
`7a469b3e75e7a3aa06b57d93d3663232bb063bb7`. The upstream MIT license
is copied to [vendor/Jolt.LICENSE](vendor/Jolt.LICENSE). The package
and bridge are covered by [LICENSE](LICENSE).
