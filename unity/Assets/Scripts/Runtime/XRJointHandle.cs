using RobotTwin.Core.Urdf;
using UnityEngine;

namespace RobotTwin.Unity
{
    /// <summary>
    /// A grabbable handle that drives one joint from VR controller motion.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Deliberately decoupled from any specific XR toolkit. Rather than
    /// subclassing XRGrabInteractable, this exposes <see cref="BeginGrab"/>,
    /// <see cref="UpdateGrab"/> and <see cref="EndGrab"/>, which an
    /// XR Interaction Toolkit event, an OpenXR binding, or a mouse-driven
    /// editor test can all call. That keeps the project buildable without the
    /// XR packages installed and makes the interaction testable on a desktop.
    /// </para>
    /// <para>
    /// The joint value is derived from the angle the controller sweeps about
    /// the joint axis, not from raw controller displacement. Displacement
    /// feels wrong on a revolute joint because the same hand movement means a
    /// different rotation depending on how far from the axis you grabbed.
    /// </para>
    /// </remarks>
    public sealed class XRJointHandle : MonoBehaviour
    {
        [SerializeField] private RobotTwinController robot;
        [SerializeField] private string jointName = "";

        [Tooltip("Metres of controller travel per metre of prismatic joint travel.")]
        [SerializeField] private float prismaticGain = 1f;

        private bool _grabbed;
        private Vector3 _grabStartLocal;
        private double _valueAtGrab;
        private UrdfJoint _joint;

        private void Awake()
        {
            if (robot == null) robot = GetComponentInParent<RobotTwinController>();
        }

        /// <summary>Call when the controller grabs this handle.</summary>
        public void BeginGrab(Vector3 controllerWorldPosition)
        {
            if (robot == null || robot.Model == null || string.IsNullOrEmpty(jointName)) return;

            // Resolved from the actuated list rather than through
            // RobotModel.GetJoint, which throws on an unknown name. A handle
            // left pointing at a renamed joint should go inert, not throw
            // from inside a controller event every frame.
            _joint = null;
            foreach (var j in robot.ActuatedJoints)
            {
                if (j.Name == jointName) { _joint = j; break; }
            }

            if (_joint == null)
            {
                Debug.LogWarning(
                    $"[RobotTwin] No actuated joint named '{jointName}'.", this);
                return;
            }

            _valueAtGrab = robot.GetJointValue(jointName);
            _grabStartLocal = transform.InverseTransformPoint(controllerWorldPosition);
            _grabbed = true;
        }

        /// <summary>Call each frame while grabbed.</summary>
        public void UpdateGrab(Vector3 controllerWorldPosition)
        {
            if (!_grabbed || _joint == null) return;

            var now = transform.InverseTransformPoint(controllerWorldPosition);

            switch (_joint.Type)
            {
                case JointType.Revolute:
                case JointType.Continuous:
                {
                    // Project both positions onto the plane perpendicular to
                    // the joint axis and measure the swept angle. Vectors too
                    // close to the axis are ignored, because their projected
                    // angle is dominated by noise.
                    var axis = CoordinateConvert.ToUnityPosition(_joint.Axis).normalized;

                    var from = Vector3.ProjectOnPlane(_grabStartLocal, axis);
                    var to = Vector3.ProjectOnPlane(now, axis);

                    if (from.sqrMagnitude < 1e-6f || to.sqrMagnitude < 1e-6f) return;

                    var deltaDeg = Vector3.SignedAngle(from, to, axis);
                    robot.SetJointTarget(jointName, _valueAtGrab + deltaDeg * Mathf.Deg2Rad);
                    break;
                }

                case JointType.Prismatic:
                {
                    var axis = CoordinateConvert.ToUnityPosition(_joint.Axis).normalized;
                    var travel = Vector3.Dot(now - _grabStartLocal, axis) * prismaticGain;
                    robot.SetJointTarget(jointName, _valueAtGrab + travel);
                    break;
                }
            }
        }

        /// <summary>Call when the controller releases this handle.</summary>
        public void EndGrab()
        {
            _grabbed = false;
            _joint = null;
        }
    }
}
