using System;
using System.Collections.Generic;
using RobotTwin.Core.Math;

namespace RobotTwin.Core.Urdf
{
    /// <summary>Geometry primitives attached to a link, for visualisation.</summary>
    public abstract class UrdfGeometry { }

    public sealed class UrdfBox : UrdfGeometry
    {
        public Vector3 Size { get; }
        public UrdfBox(Vector3 size) => Size = size;
    }

    public sealed class UrdfCylinder : UrdfGeometry
    {
        public double Radius { get; }
        public double Length { get; }

        public UrdfCylinder(double radius, double length)
        {
            Radius = radius;
            Length = length;
        }
    }

    public sealed class UrdfSphere : UrdfGeometry
    {
        public double Radius { get; }
        public UrdfSphere(double radius) => Radius = radius;
    }

    public sealed class UrdfMesh : UrdfGeometry
    {
        public string Filename { get; }
        public Vector3 Scale { get; init; } = new Vector3(1, 1, 1);

        public UrdfMesh(string filename)
            => Filename = filename ?? throw new ArgumentNullException(nameof(filename));
    }

    /// <summary>A visual element: geometry placed at an offset within a link.</summary>
    public sealed class UrdfVisual
    {
        public UrdfGeometry Geometry { get; }
        public Transform3 Origin { get; init; } = Transform3.Identity;
        public string? MaterialName { get; init; }

        public UrdfVisual(UrdfGeometry geometry)
            => Geometry = geometry ?? throw new ArgumentNullException(nameof(geometry));
    }

    /// <summary>A rigid body in the robot.</summary>
    public sealed class UrdfLink
    {
        public string Name { get; }
        public IReadOnlyList<UrdfVisual> Visuals { get; init; } = new List<UrdfVisual>();
        public double? Mass { get; init; }

        public UrdfLink(string name)
        {
            if (string.IsNullOrWhiteSpace(name))
                throw new ArgumentException("Link name must not be empty.", nameof(name));
            Name = name;
        }
    }
}
