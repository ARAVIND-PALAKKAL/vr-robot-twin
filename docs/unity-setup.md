# Setting up the Unity scene

This repository ships the C# that makes the twin work, not a Unity project
folder. There is no `ProjectSettings/` here, deliberately: those files are
serialised per Unity version, and a hand-written set from the wrong version
produces a project that opens with silently wrong render and XR settings. It
is faster and safer to create the project with the editor and drop these
assets in.

Everything below has been written from the Unity and XR Interaction Toolkit
APIs the scripts use; **I have not run it**, for the reasons set out in the
README's verification table.

## 1. Create the project

Unity **2022.3 LTS** or newer, from the **3D (URP)** template. URP matters for
standalone headsets: the built-in pipeline has no single-pass instanced
stereo path on Quest, which roughly doubles the draw-call cost.

## 2. Add the packages

Copy `unity/Packages/manifest.json`'s `dependencies` into your project's
`Packages/manifest.json`, or add them through **Window ▸ Package Manager**:

| Package | Why |
|---|---|
| XR Interaction Toolkit 2.5 | Controller input, interactors, rig prefabs |
| XR Plugin Management 4.4 | Loader selection per build target |
| OpenXR Plugin 1.10 | The runtime itself |
| Input System 1.7 | XRI's input backend |
| uGUI | The desktop slider panel |

Then **Edit ▸ Project Settings ▸ XR Plug-in Management**: enable **OpenXR**
for your target, and under **OpenXR** add the interaction profile for your
controllers. Leaving the profile out is the usual cause of a rig that tracks
the head but ignores the hands.

## 3. Build the Core assembly

From the repository root:

```
make unity-plugin
```

This publishes `RobotTwin.Core.dll` into `unity/Assets/Plugins/`. Copy
`unity/Assets/` into your project's `Assets/`. The scripts will not compile
until the DLL is present — `RobotTwin.Unity.asmdef` lists it as a
precompiled reference.

## 4. Build the scene

1. **GameObject ▸ XR ▸ XR Origin (VR)**. Delete the default `Main Camera`
   first; two enabled cameras tagged `MainCamera` is a cheap way to lose an
   hour.
2. Add an empty GameObject named `Robot`. Add **Robot Twin Controller** to it.
3. Drag `samples/arm7dof.urdf` into `Assets/` so Unity imports it as a
   `TextAsset`, then assign it to the controller's **Urdf Asset** field.
   (Unity only treats unknown extensions as text assets inside `Assets/`, so
   referencing the file in place via **Urdf Path** works in the editor but not
   in a built player.)
4. Assign a material to **Link Material**. Any URP Lit material works;
   without one the generated primitives render magenta.
5. Press **Play**. The console should log
   `Loaded 'arm7dof': 9 links, 7 actuated joints.`
   and a vertical stack of primitives should appear at the origin, 0.86 m tall.

## 5. Wire up grabbing

For each joint you want to drive:

1. Create a small GameObject as a child of the link that joint moves — the
   *child* link, since that is what rotates.
2. Give it a collider and an **XR Grab Interactable**.
3. Add **XR Joint Handle**, set **Joint Name** to the joint (e.g.
   `elbow_flex`), and leave **Robot** empty — it resolves through
   `GetComponentInParent`.
4. On the grab interactable's events, wire:
   - **Select Entered** → `XRJointHandle.BeginGrab`
   - **Select Exited** → `XRJointHandle.EndGrab`

   `UpdateGrab` needs the controller position every frame, which the
   interactable's events do not provide. The simplest bridge is a tiny
   `MonoBehaviour` that caches the interactor from `SelectEntered` and calls
   `UpdateGrab(interactor.transform.position)` from `Update`. That glue is
   intentionally not in this repository: it depends on which XRI version and
   interactor type you use, and I would be guessing at an API I cannot
   compile against here.

**Set the grab interactable's Movement Type to `VelocityTracking` and turn
`Track Position`/`Track Rotation` off.** Otherwise XRI moves the handle
itself, the handle is a child of the link, and the link is moved by the
controller — the two fight each other and the joint oscillates.

## 6. Desktop testing

VR iteration is slow. Build a Canvas with one `Slider` per joint, add
**Joint Slider Binding** to each, and set **Joint Name**. The binding maps
0–1 onto the joint's URDF limits, so the slider range always matches the real
range without being configured twice.

This is also the path I would use to check the coordinate conversion: drive
`shoulder_lift` to +90° and confirm the arm lies along Unity's **+Z**, since
`(x,y,z)_ros → (-y,z,x)_unity` sends ROS +X there. If it points along −Z the
handedness flip has been dropped somewhere.
