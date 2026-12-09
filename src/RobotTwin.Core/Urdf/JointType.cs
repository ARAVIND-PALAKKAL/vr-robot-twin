namespace RobotTwin.Core.Urdf
{
    /// <summary>URDF joint types.</summary>
    public enum JointType
    {
        /// <summary>Rotates about an axis, bounded by limits.</summary>
        Revolute,

        /// <summary>Rotates about an axis without limits.</summary>
        Continuous,

        /// <summary>Translates along an axis, bounded by limits.</summary>
        Prismatic,

        /// <summary>Rigid connection; contributes a constant transform only.</summary>
        Fixed,

        /// <summary>Six degrees of freedom. Parsed but not actuated by this library.</summary>
        Floating,

        /// <summary>Two rotational degrees of freedom. Parsed but not actuated.</summary>
        Planar,
    }
}
