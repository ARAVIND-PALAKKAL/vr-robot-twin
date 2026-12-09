using System;

namespace RobotTwin.Core.Math
{
    /// <summary>A 3D vector in double precision.</summary>
    /// <remarks>
    /// Double rather than float. Unity uses 32-bit floats throughout, which is
    /// correct for rendering but accumulates visible error when composing a chain
    /// of transforms down a 7-DOF arm. The kinematics are computed in double and
    /// narrowed to float once, at the Unity boundary.
    /// </remarks>
    public readonly struct Vector3 : IEquatable<Vector3>
    {
        public double X { get; }
        public double Y { get; }
        public double Z { get; }

        public Vector3(double x, double y, double z) { X = x; Y = y; Z = z; }

        public static Vector3 Zero => new(0, 0, 0);
        public static Vector3 UnitX => new(1, 0, 0);
        public static Vector3 UnitY => new(0, 1, 0);
        public static Vector3 UnitZ => new(0, 0, 1);

        public static Vector3 operator +(Vector3 a, Vector3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Vector3 operator -(Vector3 a, Vector3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static Vector3 operator -(Vector3 v) => new(-v.X, -v.Y, -v.Z);
        public static Vector3 operator *(Vector3 v, double s) => new(v.X * s, v.Y * s, v.Z * s);
        public static Vector3 operator *(double s, Vector3 v) => v * s;
        public static Vector3 operator /(Vector3 v, double s) => new(v.X / s, v.Y / s, v.Z / s);

        public double Dot(Vector3 o) => X * o.X + Y * o.Y + Z * o.Z;

        public Vector3 Cross(Vector3 o)
            => new(Y * o.Z - Z * o.Y, Z * o.X - X * o.Z, X * o.Y - Y * o.X);

        public double Length => System.Math.Sqrt(X * X + Y * Y + Z * Z);
        public double LengthSquared => X * X + Y * Y + Z * Z;

        /// <summary>
        /// Returns a unit-length copy. Throws on a zero vector rather than
        /// returning NaN, because a zero joint axis in a URDF is a malformed file
        /// and should fail loudly at load rather than produce a robot whose joints
        /// silently do nothing.
        /// </summary>
        public Vector3 Normalized()
        {
            var len = Length;
            if (len < 1e-12)
                throw new InvalidOperationException("Cannot normalize a zero-length vector.");
            return this / len;
        }

        public bool Equals(Vector3 o) => X.Equals(o.X) && Y.Equals(o.Y) && Z.Equals(o.Z);
        public override bool Equals(object? obj) => obj is Vector3 v && Equals(v);
        public override int GetHashCode() => HashCode.Combine(X, Y, Z);

        public bool ApproximatelyEquals(Vector3 o, double tol = 1e-9)
            => System.Math.Abs(X - o.X) < tol
            && System.Math.Abs(Y - o.Y) < tol
            && System.Math.Abs(Z - o.Z) < tol;

        public override string ToString() => $"({X:F6}, {Y:F6}, {Z:F6})";
    }
}
