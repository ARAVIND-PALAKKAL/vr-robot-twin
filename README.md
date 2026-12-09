# RobotTwin — a VR digital twin of a robot arm, in C#

Loads a URDF, builds the kinematic tree, and lets you drive the joints by
hand in VR. The parser, the maths and the forward kinematics are plain C#
with no Unity dependency; the Unity layer is a thin set of `MonoBehaviour`
wrappers over them.

```
make all          # build Core, run 50 tests, validate both URDFs, type-check Unity
make unity-plugin # publish RobotTwin.Core.dll into unity/Assets/Plugins/
```

---

## Verification status — read this first

I built this in a Linux container with the .NET 8 SDK and **no Unity
installation, no Unity licence and no GPU**. The split in the table below is
therefore not a disclaimer bolted on at the end; it is the reason the
architecture looks the way it does.

| Component | Lines | Status |
|---|---:|---|
| `RobotTwin.Core.Math` | 266 | **Built and tested.** 0 warnings under `TreatWarningsAsErrors`. |
| `RobotTwin.Core.Urdf` | 628 | **Built and tested.** 22 tests, 12 of them negative cases. |
| `RobotTwin.Core.Kinematics` | 181 | **Built and tested.** Checked against a closed-form solution. |
| `tools/UrdfCheck` | 158 | **Built and run.** Output below is real. |
| `unity/Assets/Scripts/**` | 725 | **Type-checked against a Unity API stub. Never compiled in Unity, never executed.** |

**The Unity layer has never run.** It is written against the Unity 2022.3 and
XR Interaction Toolkit 2.5 APIs, and `make unity-typecheck` compiles it
against a hand-written stub of the Unity API it uses — so it is known to be
valid C# that uses `RobotTwin.Core` correctly. But the stubs are my reading of
Unity's API, not Unity's assemblies: a signature I got wrong passes there and
fails in the editor. No `MonoBehaviour` lifecycle has run, no scene exists,
and nothing has been on a headset. Expect to fix things. The most likely
failures are API-surface mismatches in the XRI event wiring and the
material/render-pipeline assignment — not the kinematics, which are tested.

That check was worth building rather than skipping: it caught a defect that
would have broken the Unity compile outright. `using Core = RobotTwin.Core.Math;`
reads as correct, but at a use site inside `namespace RobotTwin.Unity` the
compiler resolves the identifier `Core` against the enclosing namespace first,
finds the *namespace* `RobotTwin.Core`, and binds to that rather than to the
alias — CS0234 on every `Core.Vector3` in the project. The alias is now
`CoreMath`. `tools/UnityShim/README.md` sets out exactly what the check does
and does not establish.

I am stating this plainly rather than shipping a README that implies a
working VR demo, because the gap between "logic verified, presentation layer
unexecuted" and "working VR application" is exactly the thing a reviewer
would want to know.

### What *is* actually verified

```
$ make test
...
50/50 passed in 83 ms
```

The substantive one is forward kinematics against an independently derived
closed form. For a planar 2R arm with unit links,

```
x = cos(q1) + cos(q1 + q2)
y = sin(q1) + sin(q1 + q2)
```

checked over 64 joint-angle pairs to 1e-10. Testing against a formula written
by hand, rather than against the code's own output, is what makes the test
worth anything.

Also covered: a 50-link chain that must land at exactly 5.0000 m (catches
accumulating error in transform composition), a culture-invariance test that
forces `de-DE` and asserts `0.5` still parses as one half, and that a
non-unit `<axis>` does not scale prismatic travel.

### Mutation testing

Passing tests prove nothing until you check they can fail. I planted four
faults and confirmed each was caught:

| Planted fault | Caught by |
|---|---|
| Reversed RPY quaternion multiplication order | fixed-joint rotation test |
| Swapped transform composition (`Origin * motion` → `motion * Origin`) | analytic 2R comparison |
| Scaled prismatic travel by the axis magnitude | axis-magnitude test |
| Removed `CultureInfo.InvariantCulture` from the parser | culture-invariance test |

All four were detected; all four were reverted. Two further faults were
planted in the Unity scripts to confirm the type check has teeth — a
misspelled Core method and an uncast `double` — and both were caught.

### The sample URDF, validated

```
$ ./tools/UrdfCheck/bin/Release/net8.0/urdfcheck samples/arm7dof.urdf \
    --pose shoulder_lift=1.5707963267948966

link                        x         y         z
-------------------------------------------------------
base_link                 0.0000    0.0000    0.0000
shoulder_link             0.0000    0.0000    0.0600
upper_arm_link            0.0000    0.0000    0.1600
forearm_mount             0.2900    0.0000    0.1600
forearm_link              0.3400    0.0000    0.1600
wrist_1_link              0.5900    0.0000    0.1600
wrist_2_link              0.6300    0.0000    0.1600
tool_mount                0.6700    0.0000    0.1600
tool_tip                  0.7000    0.0000    0.1600
```

With the shoulder lifted 90°, the chain above the shoulder should lie along
+X at the shoulder's height. The link offsets sum to 0.70 m above the
shoulder and the shoulder sits at 0.16 m, which is what came out.

---

## What the parser rejects

A URDF loader that accepts anything and produces a strange-looking robot is
worse than one that refuses to load. `UrdfParser` validates the kinematic
tree, not just the XML:

- a joint referencing a link that was never declared (names the link)
- a cycle in the joint graph
- a link with two parent joints — URDF is a tree, not a general graph
- a link not connected to the root
- `revolute` with no `<limit>` (the message points at `continuous`, which is
  what the author almost always meant)
- an actuated joint with a zero-length `<axis>`
- `lower > upper`
- duplicate link names

Each of these has a test asserting the failure, and several assert the error
message names the offending element — a diagnostic that says only "invalid
URDF" costs more time than it saves.

## Design decisions

**Double precision throughout `Core`, `float` only at the Unity boundary.**
Unity's `Vector3` is single precision, which is fine for rendering and not
fine for composing 50 transforms. The conversion happens in exactly one
place.

**Joint motion is written as a local transform, never a world pose.** Unity's
hierarchy already composes parents, so assigning world poses from forward
kinematics would apply every parent transform twice. `ForwardKinematics`
exists for queries and tests; the render path does not use it.

**Rate-limited joint stepping.** A VR user dragging a handle can jump a joint
target by a large angle in one frame. Snapping the robot there looks wrong
and makes the twin a poor guide to what the real arm would do, so
`RobotTwinController` moves toward targets at a bounded angular rate.

**Revolute joints are driven by swept angle about the joint axis, not by
controller displacement.** Displacement feels wrong: the same hand movement
means a different rotation depending on how far from the axis you grabbed.
`XRJointHandle` projects the controller position onto the plane normal to the
axis and measures the angle it sweeps.

**`XRJointHandle` does not subclass `XRGrabInteractable`.** It exposes
`BeginGrab`/`UpdateGrab`/`EndGrab`, which an XRI event, an OpenXR binding or
a mouse-driven editor test can all call. That keeps the project compiling
without the XR packages installed, and it is why `JointSliderBinding` can
exercise the whole stack on a desktop.

**No external test framework.** The container had no NuGet access, so
`tests/` uses a 131-line harness. It reports pass/fail per test with a message
and a non-zero exit code, which is all CI needs.

## Known gaps

- **The Unity layer is unexecuted.** Restated because it matters most. It
  type-checks; it has not run.
- **The XRI `UpdateGrab` bridge is not included.** It needs the interactor's
  transform every frame, which XRI's events do not supply. Writing it blind
  against an API I cannot compile against would mean guessing;
  `docs/unity-setup.md` §5 describes the ten lines required.
- **No mesh loading.** `<mesh>` geometry becomes an empty placeholder, so
  kinematics are correct on mesh-based URDFs but nothing is drawn. Primitives
  (box, cylinder, sphere) render.
- **No collision geometry, no dynamics, no inertial properties.** The twin is
  kinematic. Adding colliders from `<collision>` is the obvious next step and
  a precondition for any physics.
- **No inverse kinematics.** Joint-space control only. The hooks for IK are
  present (`ComputeRelativePose`, `JointChainTo`) but the solver is not.
- **No live connection to a real robot.** A ROS 2 or MQTT bridge pushing
  joint states into `SetJointTarget` is the piece that would turn this from a
  viewer into a twin.

## Layout

```
src/RobotTwin.Core/        parser, maths, kinematics — no Unity reference
tests/RobotTwin.Core.Tests/ 50 tests, custom harness
tools/UrdfCheck/           CLI validator and FK dump; CI smoke test
tools/UnityShim/           Unity API stub; type-checks the Unity scripts
unity/Assets/Scripts/      MonoBehaviour layer + editor validator window
samples/                   arm7dof.urdf (7-DOF), slider.urdf (prismatic)
docs/                      architecture.md, unity-setup.md
```

`docs/unity-setup.md` has the full scene-building procedure.

## Requirements

- .NET 8 SDK — for `Core`, the tests and `urdfcheck`
- Unity 2022.3 LTS with XR Interaction Toolkit 2.5 — for the VR layer
- An OpenXR headset, or XRI's device simulator
