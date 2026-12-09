# Why the logic lives outside Unity

`RobotTwin.Core` has no reference to `UnityEngine`. The Unity layer is five
runtime classes plus one editor window, and every one of them delegates
rather than computes.

That split was not an aesthetic choice. Code inside a `MonoBehaviour` can
realistically only be checked by entering play mode and looking at it, and
"it looked right in the headset" is not a test — a mirrored robot looks
entirely plausible on a symmetric model. Moving the parser and the kinematics
out means the parts that can be *wrong in a way you cannot see* are the parts
covered by unit tests.

The concrete consequence: the 2R arm test compares forward kinematics against
`x = cos(q1) + cos(q1+q2)` written out by hand, over 64 joint-angle pairs.
That test is impossible to write against code that needs a scene graph.

## Boundaries

| Layer | Depends on | Verified by |
|---|---|---|
| `RobotTwin.Core.Math` | nothing | unit tests, analytic identities |
| `RobotTwin.Core.Urdf` | `System.Xml` | unit tests, negative cases |
| `RobotTwin.Core.Kinematics` | Math, Urdf | unit tests vs. closed form |
| `tools/UrdfCheck` | Core | runs on both sample URDFs in CI |
| `unity/Assets/Scripts` | Core + UnityEngine | **not executed** — see README |

## Two decisions worth stating

**Local transforms, not world poses.** `ApplyToHierarchy` writes only each
joint's own transform. Unity's transform hierarchy already composes parents
down the chain, so computing full forward kinematics and assigning world
poses would apply every parent transform twice. The `ForwardKinematics` class
still exists — it is what the tests check and what a future IK solver or a
pose query would use — but the per-frame render path does not call it.

**Conversion happens once, at the boundary.** All kinematics stay in the
ROS/URDF frame (right-handed, Z up). `CoordinateConvert` is applied only when
a finished pose is handed to a `Transform`. Converting part-way through a
chain is the standard way to produce a model that is correct at its base and
progressively wrong toward the end effector.
