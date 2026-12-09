using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using RobotTwin.Core.Math;

namespace RobotTwin.Core.Urdf
{
    /// <summary>Raised when a URDF document is malformed or inconsistent.</summary>
    public sealed class UrdfParseException : Exception
    {
        public UrdfParseException(string message) : base(message) { }
    }

    /// <summary>
    /// Parses URDF XML into a <see cref="RobotModel"/>.
    /// </summary>
    /// <remarks>
    /// <para>
    /// The parser validates structure rather than trusting it. A URDF that
    /// references a link that does not exist, or that contains a cycle, will load
    /// "successfully" in several popular tools and then produce a robot that is
    /// subtly wrong or that hangs a tree traversal. Those cases are rejected here
    /// with a message naming the offending element.
    /// </para>
    /// <para>
    /// Numbers are parsed with <see cref="CultureInfo.InvariantCulture"/>
    /// throughout. This is not pedantry: on a machine with a German locale --
    /// which is the likely case here -- <c>double.Parse("0.5")</c> against the
    /// current culture yields 5, because the dot is read as a thousands
    /// separator. The robot then loads with limbs ten times too long.
    /// </para>
    /// </remarks>
    public static class UrdfParser
    {
        public static RobotModel ParseFile(string path)
        {
            if (!File.Exists(path))
                throw new UrdfParseException($"URDF file not found: {path}");
            return Parse(File.ReadAllText(path));
        }

        public static RobotModel Parse(string xml)
        {
            XDocument doc;
            try
            {
                doc = XDocument.Parse(xml);
            }
            catch (Exception ex)
            {
                throw new UrdfParseException($"URDF is not well-formed XML: {ex.Message}");
            }

            var root = doc.Root
                ?? throw new UrdfParseException("URDF document has no root element.");

            if (root.Name.LocalName != "robot")
                throw new UrdfParseException(
                    $"URDF root element must be <robot>, found <{root.Name.LocalName}>.");

            var robotName = root.Attribute("name")?.Value ?? "robot";

            var links = root.Elements("link").Select(ParseLink).ToList();
            var joints = root.Elements("joint").Select(ParseJoint).ToList();

            if (links.Count == 0)
                throw new UrdfParseException("URDF contains no <link> elements.");

            ValidateNameUniqueness(links, joints);
            ValidateJointReferences(links, joints);

            return RobotModel.Build(robotName, links, joints);
        }

        // --------------------------------------------------------------- links --

        private static UrdfLink ParseLink(XElement el)
        {
            var name = RequiredAttribute(el, "name", "link");

            var visuals = el.Elements("visual").Select(ParseVisual).ToList();

            double? mass = null;
            var massEl = el.Element("inertial")?.Element("mass");
            if (massEl?.Attribute("value") is { } massAttr)
                mass = ParseDouble(massAttr.Value, $"link '{name}' mass");

            return new UrdfLink(name) { Visuals = visuals, Mass = mass };
        }

        private static UrdfVisual ParseVisual(XElement el)
        {
            var geomEl = el.Element("geometry")
                ?? throw new UrdfParseException("<visual> element has no <geometry> child.");

            return new UrdfVisual(ParseGeometry(geomEl))
            {
                Origin = ParseOrigin(el.Element("origin")),
                MaterialName = el.Element("material")?.Attribute("name")?.Value,
            };
        }

        private static UrdfGeometry ParseGeometry(XElement el)
        {
            if (el.Element("box") is { } box)
                return new UrdfBox(
                    ParseVector(box.Attribute("size")?.Value ?? "1 1 1", "box size"));

            if (el.Element("cylinder") is { } cyl)
                return new UrdfCylinder(
                    ParseDouble(RequiredAttribute(cyl, "radius", "cylinder"), "cylinder radius"),
                    ParseDouble(RequiredAttribute(cyl, "length", "cylinder"), "cylinder length"));

            if (el.Element("sphere") is { } sph)
                return new UrdfSphere(
                    ParseDouble(RequiredAttribute(sph, "radius", "sphere"), "sphere radius"));

            if (el.Element("mesh") is { } mesh)
                return new UrdfMesh(RequiredAttribute(mesh, "filename", "mesh"))
                {
                    Scale = mesh.Attribute("scale") is { } sc
                        ? ParseVector(sc.Value, "mesh scale")
                        : new Vector3(1, 1, 1),
                };

            throw new UrdfParseException(
                "<geometry> must contain one of <box>, <cylinder>, <sphere> or <mesh>.");
        }

        // -------------------------------------------------------------- joints --

        private static UrdfJoint ParseJoint(XElement el)
        {
            var name = RequiredAttribute(el, "name", "joint");
            var typeStr = RequiredAttribute(el, "type", $"joint '{name}'");

            var type = typeStr.ToLowerInvariant() switch
            {
                "revolute" => JointType.Revolute,
                "continuous" => JointType.Continuous,
                "prismatic" => JointType.Prismatic,
                "fixed" => JointType.Fixed,
                "floating" => JointType.Floating,
                "planar" => JointType.Planar,
                _ => throw new UrdfParseException(
                    $"Joint '{name}' has unknown type '{typeStr}'."),
            };

            var parent = el.Element("parent")?.Attribute("link")?.Value
                ?? throw new UrdfParseException($"Joint '{name}' has no <parent link=...>.");
            var child = el.Element("child")?.Attribute("link")?.Value
                ?? throw new UrdfParseException($"Joint '{name}' has no <child link=...>.");

            // URDF default axis is (1,0,0) when <axis> is omitted.
            var axis = el.Element("axis")?.Attribute("xyz") is { } axisAttr
                ? ParseVector(axisAttr.Value, $"joint '{name}' axis")
                : Vector3.UnitX;

            if (type is JointType.Revolute or JointType.Continuous or JointType.Prismatic
                && axis.LengthSquared < 1e-18)
            {
                throw new UrdfParseException(
                    $"Joint '{name}' is actuated but its axis is the zero vector.");
            }

            double? lower = null, upper = null, effort = null, velocity = null;
            if (el.Element("limit") is { } limit)
            {
                lower = OptionalDouble(limit, "lower", $"joint '{name}' lower limit");
                upper = OptionalDouble(limit, "upper", $"joint '{name}' upper limit");
                effort = OptionalDouble(limit, "effort", $"joint '{name}' effort");
                velocity = OptionalDouble(limit, "velocity", $"joint '{name}' velocity");
            }

            if (lower.HasValue && upper.HasValue && lower.Value > upper.Value)
            {
                throw new UrdfParseException(
                    $"Joint '{name}' has lower limit {lower} greater than upper limit {upper}.");
            }

            // A revolute joint without limits is a modelling error: URDF requires
            // <limit> for revolute and prismatic, and the correct type for an
            // unbounded rotation is 'continuous'.
            if (type is JointType.Revolute or JointType.Prismatic
                && (!lower.HasValue || !upper.HasValue))
            {
                throw new UrdfParseException(
                    $"Joint '{name}' is {typeStr} and must declare both lower and upper "
                    + "limits; use type='continuous' for an unbounded rotation.");
            }

            return new UrdfJoint(name, type, parent, child)
            {
                Origin = ParseOrigin(el.Element("origin")),
                Axis = axis,
                LowerLimit = lower,
                UpperLimit = upper,
                Effort = effort,
                Velocity = velocity,
            };
        }

        // ---------------------------------------------------------- validation --

        private static void ValidateNameUniqueness(
            IReadOnlyList<UrdfLink> links, IReadOnlyList<UrdfJoint> joints)
        {
            var dupLink = links.GroupBy(l => l.Name).FirstOrDefault(g => g.Count() > 1);
            if (dupLink is not null)
                throw new UrdfParseException($"Duplicate link name '{dupLink.Key}'.");

            var dupJoint = joints.GroupBy(j => j.Name).FirstOrDefault(g => g.Count() > 1);
            if (dupJoint is not null)
                throw new UrdfParseException($"Duplicate joint name '{dupJoint.Key}'.");
        }

        private static void ValidateJointReferences(
            IReadOnlyList<UrdfLink> links, IReadOnlyList<UrdfJoint> joints)
        {
            var names = links.Select(l => l.Name).ToHashSet();

            foreach (var j in joints)
            {
                if (!names.Contains(j.ParentLink))
                    throw new UrdfParseException(
                        $"Joint '{j.Name}' references parent link '{j.ParentLink}', "
                        + "which is not defined.");
                if (!names.Contains(j.ChildLink))
                    throw new UrdfParseException(
                        $"Joint '{j.Name}' references child link '{j.ChildLink}', "
                        + "which is not defined.");
                if (j.ParentLink == j.ChildLink)
                    throw new UrdfParseException(
                        $"Joint '{j.Name}' connects link '{j.ParentLink}' to itself.");
            }

            // A link may be the child of at most one joint, or the "tree" is a graph.
            var multiParent = joints.GroupBy(j => j.ChildLink).FirstOrDefault(g => g.Count() > 1);
            if (multiParent is not null)
            {
                throw new UrdfParseException(
                    $"Link '{multiParent.Key}' is the child of more than one joint "
                    + $"({string.Join(", ", multiParent.Select(j => $"'{j.Name}'"))}); "
                    + "URDF requires a tree.");
            }
        }

        // ------------------------------------------------------------- helpers --

        private static Transform3 ParseOrigin(XElement? el)
        {
            if (el is null) return Transform3.Identity;

            var xyz = el.Attribute("xyz") is { } x
                ? ParseVector(x.Value, "origin xyz")
                : Vector3.Zero;
            var rpy = el.Attribute("rpy") is { } r
                ? ParseVector(r.Value, "origin rpy")
                : Vector3.Zero;

            return Transform3.FromUrdfOrigin(xyz, rpy);
        }

        private static Vector3 ParseVector(string s, string context)
        {
            var parts = s.Split(
                new[] { ' ', '\t', '\n', '\r' }, StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length != 3)
                throw new UrdfParseException(
                    $"Expected 3 numbers for {context}, found {parts.Length} in '{s}'.");

            return new Vector3(
                ParseDouble(parts[0], context),
                ParseDouble(parts[1], context),
                ParseDouble(parts[2], context));
        }

        private static double ParseDouble(string s, string context)
        {
            // InvariantCulture is load-bearing -- see the class remarks.
            if (!double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out var v))
                throw new UrdfParseException($"Could not parse '{s}' as a number for {context}.");
            if (double.IsNaN(v) || double.IsInfinity(v))
                throw new UrdfParseException($"Value '{s}' for {context} is not finite.");
            return v;
        }

        private static double? OptionalDouble(XElement el, string attr, string context)
            => el.Attribute(attr) is { } a ? ParseDouble(a.Value, context) : null;

        private static string RequiredAttribute(XElement el, string attr, string context)
            => el.Attribute(attr)?.Value
               ?? throw new UrdfParseException($"<{context}> is missing required attribute '{attr}'.");
    }
}
