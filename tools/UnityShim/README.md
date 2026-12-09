# UnityShim — type-checking the Unity layer without Unity

This project compiles `unity/Assets/Scripts/**/*.cs` against a hand-written
stub of the slice of `UnityEngine` and `UnityEditor` those scripts use. Run it
with `make unity-typecheck`.

## What it proves

That the Unity scripts are **valid C# that is internally consistent and uses
`RobotTwin.Core` correctly**. Concretely it catches:

- misspelled or non-existent members on Core types
- type errors, including `double` assigned to a `float` without a cast
- namespace and alias resolution problems
- anything else the C# compiler would reject on its own

It is not a cosmetic exercise. It caught a real defect that would have broken
the Unity compile: `using Core = RobotTwin.Core.Math;` looks fine, but at a
use site inside `namespace RobotTwin.Unity`, the compiler resolves the
identifier `Core` against the enclosing namespace first, finds the
*namespace* `RobotTwin.Core`, and binds to that instead of to the alias.
Every `Core.Vector3` in the project failed with CS0234. The alias is now
`CoreMath`.

I also verified the check has teeth by planting two faults and confirming
each was caught:

| Planted fault | Detected |
|---|---|
| `GetJointValue` → `GetJointValues` | yes, CS1061 |
| `double` passed to a `float` parameter without a cast | yes, CS1503 |

Both were reverted.

## What it does not prove

- **That the scripts compile in Unity.** The stubs are my reading of Unity
  2022.3's API, not Unity's actual assemblies. A signature I got wrong is a
  signature this check cannot catch — it would pass here and fail there.
- **That anything behaves correctly.** No `MonoBehaviour` lifecycle runs, no
  scene exists, `Vector3.SignedAngle` returns 0 and `Quaternion.Euler`
  returns identity. This is a type check, not a test.
- **That the XR integration works.** None of XRI is stubbed, because none of
  it is referenced — `XRJointHandle` is deliberately toolkit-independent.

One known simplification: the real `EditorWindow` derives from
`ScriptableObject`; here it derives from `MonoBehaviour`. Nothing in
`UrdfValidatorWindow` depends on the difference, but it is the kind of gap
that makes the previous paragraph matter.

This project is excluded from `RobotTwin.sln` so it can never be confused
with the real Unity build.
