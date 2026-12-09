using System.Collections.Generic;
using RobotTwin.Core.Urdf;
using UnityEngine;

namespace RobotTwin.Unity
{
    /// <summary>
    /// Instantiates a Unity GameObject hierarchy from a parsed URDF model.
    /// </summary>
    /// <remarks>
    /// <para>
    /// The hierarchy mirrors the kinematic tree: one GameObject per link,
    /// parented according to the joints. Link poses are then written as
    /// <em>local</em> transforms, so Unity's own transform hierarchy performs
    /// the composition down the chain and the per-frame update only has to
    /// write each joint's own motion.
    /// </para>
    /// <para>
    /// Visual geometry is attached as a child of its link rather than to the
    /// link object itself. A URDF visual carries its own origin offset, and
    /// collapsing the two would make that offset indistinguishable from the
    /// link's pose -- so moving a joint would drag the mesh out of alignment.
    /// </para>
    /// </remarks>
    public static class RobotBuilder
    {
        /// <summary>The GameObjects created for one robot, indexed by link name.</summary>
        public sealed class BuiltRobot
        {
            public GameObject Root { get; }
            public IReadOnlyDictionary<string, Transform> LinkTransforms { get; }
            public RobotModel Model { get; }

            public BuiltRobot(
                GameObject root,
                IReadOnlyDictionary<string, Transform> linkTransforms,
                RobotModel model)
            {
                Root = root;
                LinkTransforms = linkTransforms;
                Model = model;
            }
        }

        /// <summary>
        /// Builds the hierarchy. Returns the created objects for later posing.
        /// </summary>
        /// <param name="model">A validated robot model.</param>
        /// <param name="parent">Optional parent for the robot root.</param>
        /// <param name="material">Material applied to generated primitives.</param>
        public static BuiltRobot Build(
            RobotModel model, Transform parent = null, Material material = null)
        {
            var root = new GameObject(model.Name);
            if (parent != null) root.transform.SetParent(parent, false);

            var transforms = new Dictionary<string, Transform>();

            // Breadth-first so a link's parent object always exists first.
            var rootLinkGo = new GameObject(model.RootLink.Name);
            rootLinkGo.transform.SetParent(root.transform, false);
            transforms[model.RootLink.Name] = rootLinkGo.transform;
            AttachVisuals(model.RootLink, rootLinkGo.transform, material);

            var queue = new Queue<string>();
            queue.Enqueue(model.RootLink.Name);

            while (queue.Count > 0)
            {
                var parentLink = queue.Dequeue();

                if (!model.ChildJoints.TryGetValue(parentLink, out var joints)) continue;

                foreach (var joint in joints)
                {
                    var go = new GameObject(joint.ChildLink);
                    go.transform.SetParent(transforms[parentLink], false);

                    // Pose at the joint's zero position; JointDriver updates it.
                    CoordinateConvert.ApplyLocal(go.transform, joint.TransformAt(0.0));

                    transforms[joint.ChildLink] = go.transform;
                    AttachVisuals(model.GetLink(joint.ChildLink), go.transform, material);

                    queue.Enqueue(joint.ChildLink);
                }
            }

            return new BuiltRobot(root, transforms, model);
        }

        private static void AttachVisuals(
            UrdfLink link, Transform linkTransform, Material material)
        {
            var index = 0;
            foreach (var visual in link.Visuals)
            {
                var go = CreatePrimitive(visual.Geometry);
                if (go == null) continue;

                go.name = $"{link.Name}_visual_{index++}";
                go.transform.SetParent(linkTransform, false);
                CoordinateConvert.ApplyLocal(go.transform, visual.Origin);

                ScaleToGeometry(go, visual.Geometry);

                if (material != null)
                {
                    var renderer = go.GetComponent<Renderer>();
                    if (renderer != null) renderer.sharedMaterial = material;
                }

                // Visual-only: colliders come from <collision>, which this
                // builder does not read. Leaving the primitive's default
                // collider would give the robot invisible physical bulk.
                var collider = go.GetComponent<Collider>();
                if (collider != null) Object.Destroy(collider);
            }
        }

        private static GameObject CreatePrimitive(UrdfGeometry geometry)
        {
            switch (geometry)
            {
                case UrdfBox _:
                    return GameObject.CreatePrimitive(PrimitiveType.Cube);
                case UrdfCylinder _:
                    return GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                case UrdfSphere _:
                    return GameObject.CreatePrimitive(PrimitiveType.Sphere);
                case UrdfMesh _:
                    // Loading external meshes (STL/DAE) is out of scope here;
                    // an empty placeholder keeps the hierarchy correct so the
                    // kinematics still work on mesh-based URDFs.
                    return new GameObject("mesh_placeholder");
                default:
                    return null;
            }
        }

        private static void ScaleToGeometry(GameObject go, UrdfGeometry geometry)
        {
            switch (geometry)
            {
                case UrdfBox box:
                    // Unity's cube is 1 unit per side, so scale is the size,
                    // permuted into Unity axes.
                    go.transform.localScale = new Vector3(
                        (float)box.Size.Y, (float)box.Size.Z, (float)box.Size.X);
                    break;

                case UrdfCylinder cyl:
                    // Unity's cylinder is 2 units tall and 1 unit across, and
                    // its long axis is Y. URDF cylinders are along Z, so the
                    // mesh is rotated a quarter turn about X as well as scaled.
                    go.transform.localScale = new Vector3(
                        (float)(cyl.Radius * 2.0),
                        (float)(cyl.Length * 0.5),
                        (float)(cyl.Radius * 2.0));
                    go.transform.localRotation *= Quaternion.Euler(90f, 0f, 0f);
                    break;

                case UrdfSphere sph:
                    var d = (float)(sph.Radius * 2.0);
                    go.transform.localScale = new Vector3(d, d, d);
                    break;
            }
        }
    }
}
