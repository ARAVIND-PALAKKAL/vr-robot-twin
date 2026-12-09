using System;
using System.Collections.Generic;
using System.Linq;
using RobotTwin.Core.Kinematics;

namespace RobotTwin.Core.Urdf
{
    /// <summary>
    /// A validated robot: links, joints, and the kinematic tree connecting them.
    /// </summary>
    /// <remarks>
    /// Construction goes through <see cref="Build"/> rather than a public
    /// constructor, so a RobotModel that exists is guaranteed to be a single
    /// connected tree with exactly one root. Code downstream -- the kinematics,
    /// and the Unity hierarchy builder -- can then recurse without defensive
    /// checks for cycles or orphans.
    /// </remarks>
    public sealed class RobotModel
    {
        public string Name { get; }
        public IReadOnlyList<UrdfLink> Links { get; }
        public IReadOnlyList<UrdfJoint> Joints { get; }

        /// <summary>The single link with no parent joint.</summary>
        public UrdfLink RootLink { get; }

        /// <summary>Joints whose parent is the given link name.</summary>
        public IReadOnlyDictionary<string, IReadOnlyList<UrdfJoint>> ChildJoints { get; }

        /// <summary>Actuated joints, in a stable depth-first order from the root.</summary>
        public IReadOnlyList<UrdfJoint> ActuatedJoints { get; }

        private readonly Dictionary<string, UrdfLink> _linksByName;
        private readonly Dictionary<string, UrdfJoint> _jointsByName;

        private RobotModel(
            string name,
            IReadOnlyList<UrdfLink> links,
            IReadOnlyList<UrdfJoint> joints,
            UrdfLink rootLink,
            IReadOnlyDictionary<string, IReadOnlyList<UrdfJoint>> childJoints,
            IReadOnlyList<UrdfJoint> actuatedJoints)
        {
            Name = name;
            Links = links;
            Joints = joints;
            RootLink = rootLink;
            ChildJoints = childJoints;
            ActuatedJoints = actuatedJoints;
            _linksByName = links.ToDictionary(l => l.Name);
            _jointsByName = joints.ToDictionary(j => j.Name);
        }

        public UrdfLink GetLink(string name)
            => _linksByName.TryGetValue(name, out var l)
                ? l
                : throw new KeyNotFoundException($"No link named '{name}'.");

        public UrdfJoint GetJoint(string name)
            => _jointsByName.TryGetValue(name, out var j)
                ? j
                : throw new KeyNotFoundException($"No joint named '{name}'.");

        /// <summary>
        /// Builds and validates the tree. Throws <see cref="UrdfParseException"/>
        /// if the structure is not a single rooted tree.
        /// </summary>
        public static RobotModel Build(
            string name, IReadOnlyList<UrdfLink> links, IReadOnlyList<UrdfJoint> joints)
        {
            var childLinkNames = joints.Select(j => j.ChildLink).ToHashSet();
            var roots = links.Where(l => !childLinkNames.Contains(l.Name)).ToList();

            if (roots.Count == 0)
            {
                // Every link is some joint's child, so the graph must contain a cycle.
                throw new UrdfParseException(
                    "Robot has no root link: every link is the child of a joint, "
                    + "which means the joint graph contains a cycle.");
            }

            if (roots.Count > 1)
            {
                throw new UrdfParseException(
                    $"Robot has {roots.Count} root links "
                    + $"({string.Join(", ", roots.Select(r => $"'{r.Name}'"))}); "
                    + "a URDF must describe a single connected tree.");
            }

            var root = roots[0];

            var childJoints = joints
                .GroupBy(j => j.ParentLink)
                .ToDictionary(
                    g => g.Key,
                    g => (IReadOnlyList<UrdfJoint>)g.ToList());

            // Depth-first walk from the root. This both produces the stable joint
            // ordering used by the configuration vector and proves every link is
            // reachable -- a disconnected subtree would otherwise sit silently in
            // the model and never be rendered.
            var visited = new HashSet<string>();
            var actuated = new List<UrdfJoint>();
            var stack = new Stack<string>();
            stack.Push(root.Name);

            while (stack.Count > 0)
            {
                var linkName = stack.Pop();
                if (!visited.Add(linkName))
                {
                    throw new UrdfParseException(
                        $"Cycle detected in the joint tree at link '{linkName}'.");
                }

                if (!childJoints.TryGetValue(linkName, out var outgoing)) continue;

                // Reverse so the depth-first order matches document order.
                foreach (var j in outgoing.Reverse())
                {
                    stack.Push(j.ChildLink);
                }
            }

            if (visited.Count != links.Count)
            {
                var unreachable = links.Select(l => l.Name).Except(visited).ToList();
                throw new UrdfParseException(
                    $"{unreachable.Count} link(s) are not connected to the root "
                    + $"'{root.Name}': {string.Join(", ", unreachable.Select(n => $"'{n}'"))}.");
            }

            // Collect actuated joints in document order for a deterministic
            // configuration-vector layout.
            actuated.AddRange(joints.Where(j => j.IsActuated));

            return new RobotModel(name, links, joints, root, childJoints, actuated);
        }

        /// <summary>A configuration with every actuated joint at zero.</summary>
        public JointConfiguration ZeroConfiguration()
            => JointConfiguration.FromValues(
                ActuatedJoints.ToDictionary(j => j.Name, _ => 0.0));

        /// <summary>
        /// A configuration at the midpoint of each joint's limits, which is a
        /// safer default pose than zero for robots whose limits exclude zero.
        /// </summary>
        public JointConfiguration MidRangeConfiguration()
        {
            var values = new Dictionary<string, double>();
            foreach (var j in ActuatedJoints)
            {
                values[j.Name] = j.LowerLimit.HasValue && j.UpperLimit.HasValue
                    ? (j.LowerLimit.Value + j.UpperLimit.Value) * 0.5
                    : 0.0;
            }
            return JointConfiguration.FromValues(values);
        }
    }
}
