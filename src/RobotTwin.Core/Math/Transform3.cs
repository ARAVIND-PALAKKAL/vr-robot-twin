using System;

namespace RobotTwin.Core.Math
{
    /// <summary>
    /// A rigid body transform: rotation followed by translation.
    /// </summary>
    /// <remarks>
    /// <para>
    /// This type deliberately does not depend on UnityEngine. The kinematics in
    /// this library are pure functions over plain data, which means they can be
    /// unit tested with <c>dotnet test</c> on any machine -- no Unity install, no
    /// licence, no editor, no play mode. Unity's own <c>Transform</c> only exists
    /// attached to a live <c>GameObject</c> in a running scene, so any maths built
    /// on it can effectively only be verified by looking at the screen.
    /// </para>
    /// <para>
    /// Rotations are stored as quaternions rather than Euler angles. URDF
    /// specifies joint origins as roll-pitch-yaw, which is convenient to author
    /// and unusable to compose: chaining Euler angles requires a fixed convention
    /// at every step and is where sign errors in robot kinematics usually hide.
    /// </para>
    /// <para>
    /// This is right-handed, Z-up, matching URDF and ROS. Unity is left-handed and
    /// Y-up. The conversion happens once, at the Unity boundary
    /// (<c>CoordinateConvert</c>), never inside the kinematics -- mixing the two
    /// conventions through a chain is the single most common source of mirrored
    /// or rotated robot models.
    /// </para>
    /// </remarks>
    public readonly struct Transform3 : IEquatable<Transform3>
    {
        public Vector3 Translation { get; }
        public Quaternion Rotation { get; }

        public Transform3(Vector3 translation, Quaternion rotation)
        {
            Translation = translation;
            Rotation = rotation;
        }

        public static Transform3 Identity => new(Vector3.Zero, Quaternion.Identity);

        public static Transform3 FromTranslation(Vector3 t) => new(t, Quaternion.Identity);

        public static Transform3 FromRotation(Quaternion r) => new(Vector3.Zero, r);

        /// <summary>
        /// Builds a transform from a URDF &lt;origin&gt; element's xyz and rpy.
        /// </summary>
        /// <remarks>
        /// URDF defines rpy as a fixed-axis roll-pitch-yaw, applied X then Y then
        /// Z about the *fixed* frame. That is equivalent to the intrinsic
        /// Z-Y-X composition used here. Getting this order wrong produces a model
        /// that looks plausible at zero configuration and wrong everywhere else,
        /// which is why it is stated explicitly rather than inferred.
        /// </remarks>
        public static Transform3 FromUrdfOrigin(Vector3 xyz, Vector3 rpy)
            => new(xyz, Quaternion.FromRollPitchYaw(rpy.X, rpy.Y, rpy.Z));

        /// <summary>
        /// Composes two transforms: <c>a * b</c> applies <paramref name="b"/>
        /// first, then <paramref name="a"/>.
        /// </summary>
        public static Transform3 operator *(Transform3 a, Transform3 b)
            => new(a.Translation + a.Rotation.Rotate(b.Translation), a.Rotation * b.Rotation);

        /// <summary>Applies this transform to a point.</summary>
        public Vector3 TransformPoint(Vector3 p) => Translation + Rotation.Rotate(p);

        /// <summary>Applies only the rotation, as appropriate for a direction.</summary>
        public Vector3 TransformDirection(Vector3 d) => Rotation.Rotate(d);

        /// <summary>
        /// The inverse transform, such that <c>t * t.Inverse() == Identity</c>.
        /// </summary>
        public Transform3 Inverse()
        {
            var invRot = Rotation.Conjugate();
            return new Transform3(-invRot.Rotate(Translation), invRot);
        }

        public bool Equals(Transform3 other)
            => Translation.Equals(other.Translation) && Rotation.Equals(other.Rotation);

        public override bool Equals(object? obj) => obj is Transform3 t && Equals(t);

        public override int GetHashCode() => HashCode.Combine(Translation, Rotation);

        public bool ApproximatelyEquals(Transform3 other, double tolerance = 1e-9)
            => Translation.ApproximatelyEquals(other.Translation, tolerance)
               && Rotation.ApproximatelyEquals(other.Rotation, tolerance);

        public override string ToString() => $"T({Translation}, {Rotation})";
    }
}
