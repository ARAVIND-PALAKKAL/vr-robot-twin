using UnityEngine;
using CoreMath = RobotTwin.Core.Math;

namespace RobotTwin.Unity
{
    /// <summary>
    /// Converts between the ROS/URDF coordinate convention and Unity's.
    /// </summary>
    /// <remarks>
    /// <para>
    /// URDF and ROS use a right-handed, Z-up frame: X forward, Y left, Z up.
    /// Unity uses a left-handed, Y-up frame: X right, Y up, Z forward.
    /// </para>
    /// <para>
    /// The mapping is (x, y, z)_ros to (-y, z, x)_unity. Negating Y is what
    /// flips the handedness; without it the robot is mirrored, which is easy
    /// to miss on a symmetric model and then shows up as joints rotating the
    /// wrong way.
    /// </para>
    /// <para>
    /// Every conversion in the project goes through this class, and it is only
    /// ever applied at the boundary -- once, when a computed pose is handed to
    /// a Transform. The kinematics themselves stay entirely in the ROS frame.
    /// Converting part-way through a chain is the classic way to end up with a
    /// model that is correct at its base and progressively wrong toward the
    /// end effector.
    /// </para>
    /// </remarks>
    public static class CoordinateConvert
    {
        /// <summary>ROS position to Unity position.</summary>
        public static Vector3 ToUnityPosition(CoreMath.Vector3 v)
            => new Vector3((float)(-v.Y), (float)v.Z, (float)v.X);

        /// <summary>Unity position back to the ROS frame.</summary>
        public static CoreMath.Vector3 ToRosPosition(Vector3 v)
            => new CoreMath.Vector3(v.z, -v.x, v.y);

        /// <summary>
        /// ROS rotation to Unity rotation.
        /// </summary>
        /// <remarks>
        /// The axis components are permuted exactly as a position is, and the
        /// scalar part's sign is flipped to account for the handedness change.
        /// </remarks>
        public static Quaternion ToUnityRotation(CoreMath.Quaternion q)
            => new Quaternion((float)(-q.Y), (float)q.Z, (float)q.X, (float)(-q.W));

        /// <summary>Unity rotation back to the ROS frame.</summary>
        public static CoreMath.Quaternion ToRosRotation(Quaternion q)
            => new CoreMath.Quaternion(-q.w, q.z, -q.x, q.y);

        /// <summary>Applies a ROS-frame pose to a Unity transform, in local space.</summary>
        public static void ApplyLocal(Transform target, CoreMath.Transform3 pose)
        {
            target.localPosition = ToUnityPosition(pose.Translation);
            target.localRotation = ToUnityRotation(pose.Rotation);
        }
    }
}
