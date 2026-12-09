using RobotTwin.Core.Math;

namespace RobotTwin.Core.Urdf
{
    /// <summary>A joint connecting a parent link to a child link.</summary>
    public sealed class UrdfJoint
    {
        public string Name { get; }
        public JointType Type { get; }
        public string ParentLink { get; }
        public string ChildLink { get; }

        public UrdfJoint(string name, JointType type, string parentLink, string childLink)
        {
            if (string.IsNullOrWhiteSpace(name))
                throw new System.ArgumentException("Joint name must not be empty.", nameof(name));
            Name = name;
            Type = type;
            ParentLink = parentLink
                ?? throw new System.ArgumentNullException(nameof(parentLink));
            ChildLink = childLink
                ?? throw new System.ArgumentNullException(nameof(childLink));
        }

        /// <summary>Fixed transform from the parent link frame to this joint's frame.</summary>
        public Transform3 Origin { get; init; } = Transform3.Identity;

        /// <summary>
        /// Axis of motion, in the joint frame. URDF defaults to (1,0,0) when the
        /// element is absent, which is a frequent source of surprise -- an omitted
        /// axis is not "no motion", it is motion about X.
        /// </summary>
        public Vector3 Axis { get; init; } = Vector3.UnitX;

        public double? LowerLimit { get; init; }
        public double? UpperLimit { get; init; }
        public double? Effort { get; init; }
        public double? Velocity { get; init; }

        /// <summary>True when the joint contributes a configurable degree of freedom.</summary>
        public bool IsActuated
            => Type is JointType.Revolute or JointType.Continuous or JointType.Prismatic;

        /// <summary>
        /// Clamps a joint value to its limits.
        /// </summary>
        /// <remarks>
        /// Continuous joints are explicitly exempt: they have no limits, and
        /// clamping them to a parsed default would silently prevent full rotation.
        /// </remarks>
        public double ClampToLimits(double value)
        {
            if (Type == JointType.Continuous) return value;
            if (LowerLimit.HasValue && value < LowerLimit.Value) return LowerLimit.Value;
            if (UpperLimit.HasValue && value > UpperLimit.Value) return UpperLimit.Value;
            return value;
        }

        /// <summary>
        /// The transform from parent link to child link at a given joint value.
        /// </summary>
        public Transform3 TransformAt(double value)
        {
            var motion = Type switch
            {
                JointType.Revolute or JointType.Continuous
                    => Transform3.FromRotation(Quaternion.FromAxisAngle(Axis, value)),
                JointType.Prismatic
                    => Transform3.FromTranslation(Axis.Normalized() * value),
                _ => Transform3.Identity,
            };

            // Origin first, then the joint's own motion in the joint frame.
            return Origin * motion;
        }
    }
}
