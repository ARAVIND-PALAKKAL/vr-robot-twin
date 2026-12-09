using System;
using System.Collections.Generic;
using System.Linq;
using RobotTwin.Core.Math;
using RobotTwin.Core.Urdf;

namespace RobotTwin.Core.Kinematics
{
    /// <summary>
    /// Computes link poses from joint values.
    /// </summary>
    /// <remarks>
    /// Iterative rather than recursive. A deep kinematic chain is not usually deep
    /// enough to overflow the stack, but an iterative walk makes the traversal
    /// order explicit and keeps the whole computation allocation-light, which
    /// matters when this runs every frame inside a VR headset's 90 Hz budget.
    /// </remarks>
    public static class ForwardKinematics
    {
        /// <summary>
        /// Poses of every link, in the robot's base frame.
        /// </summary>
        /// <param name="model">The robot.</param>
        /// <param name="configuration">Joint values; missing joints are treated as 0.</param>
        /// <param name="clampToLimits">
        /// When true (the default), joint values outside their URDF limits are
        /// clamped. A VR controller dragging a joint handle will routinely request
        /// values past the stop, and showing the robot bent past its own limits
        /// would be a misleading digital twin.
        /// </param>
        public static IReadOnlyDictionary<string, Transform3> ComputeLinkPoses(
            RobotModel model,
            JointConfiguration configuration,
            bool clampToLimits = true)
        {
            ArgumentNullException.ThrowIfNull(model);
            ArgumentNullException.ThrowIfNull(configuration);

            var poses = new Dictionary<string, Transform3>(model.Links.Count)
            {
                [model.RootLink.Name] = Transform3.Identity,
            };

            // Breadth-first from the root: a link's pose is only computed once its
            // parent's pose is known, which the queue order guarantees.
            var queue = new Queue<string>();
            queue.Enqueue(model.RootLink.Name);

            while (queue.Count > 0)
            {
                var parentName = queue.Dequeue();
                var parentPose = poses[parentName];

                if (!model.ChildJoints.TryGetValue(parentName, out var joints)) continue;

                foreach (var joint in joints)
                {
                    var raw = configuration[joint.Name];
                    var value = clampToLimits ? joint.ClampToLimits(raw) : raw;

                    poses[joint.ChildLink] = parentPose * joint.TransformAt(value);
                    queue.Enqueue(joint.ChildLink);
                }
            }

            return poses;
        }

        /// <summary>Pose of a single link in the base frame.</summary>
        public static Transform3 ComputeLinkPose(
            RobotModel model, JointConfiguration configuration, string linkName,
            bool clampToLimits = true)
        {
            var poses = ComputeLinkPoses(model, configuration, clampToLimits);
            return poses.TryGetValue(linkName, out var p)
                ? p
                : throw new KeyNotFoundException($"No link named '{linkName}' in the model.");
        }

        /// <summary>
        /// Pose of <paramref name="toLink"/> expressed in the frame of
        /// <paramref name="fromLink"/>.
        /// </summary>
        public static Transform3 ComputeRelativePose(
            RobotModel model, JointConfiguration configuration,
            string fromLink, string toLink, bool clampToLimits = true)
        {
            var poses = ComputeLinkPoses(model, configuration, clampToLimits);

            if (!poses.TryGetValue(fromLink, out var a))
                throw new KeyNotFoundException($"No link named '{fromLink}' in the model.");
            if (!poses.TryGetValue(toLink, out var b))
                throw new KeyNotFoundException($"No link named '{toLink}' in the model.");

            return a.Inverse() * b;
        }

        /// <summary>
        /// The chain of joints from the root to <paramref name="linkName"/>, in order.
        /// </summary>
        public static IReadOnlyList<UrdfJoint> JointChainTo(RobotModel model, string linkName)
        {
            // Walk upward from the target by following each link's parent joint.
            var parentJointOf = model.Joints.ToDictionary(j => j.ChildLink);

            var chain = new List<UrdfJoint>();
            var current = linkName;

            if (!model.Links.Any(l => l.Name == current))
                throw new KeyNotFoundException($"No link named '{linkName}' in the model.");

            while (parentJointOf.TryGetValue(current, out var joint))
            {
                chain.Add(joint);
                current = joint.ParentLink;
            }

            chain.Reverse();
            return chain;
        }
    }
}
