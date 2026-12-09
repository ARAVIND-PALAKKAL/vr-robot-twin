using System;

namespace RobotTwin.Core.Math
{
    /// <summary>A unit quaternion representing a 3D rotation (w, x, y, z).</summary>
    public readonly struct Quaternion : IEquatable<Quaternion>
    {
        public double W { get; }
        public double X { get; }
        public double Y { get; }
        public double Z { get; }

        public Quaternion(double w, double x, double y, double z)
        { W = w; X = x; Y = y; Z = z; }

        public static Quaternion Identity => new(1, 0, 0, 0);

        /// <summary>Rotation of <paramref name="angleRad"/> about <paramref name="axis"/>.</summary>
        public static Quaternion FromAxisAngle(Vector3 axis, double angleRad)
        {
            var a = axis.Normalized();
            var half = angleRad * 0.5;
            var s = System.Math.Sin(half);
            return new Quaternion(System.Math.Cos(half), a.X * s, a.Y * s, a.Z * s);
        }

        /// <summary>
        /// Builds a rotation from URDF fixed-axis roll-pitch-yaw.
        /// </summary>
        /// <remarks>
        /// URDF applies roll about fixed X, then pitch about fixed Y, then yaw
        /// about fixed Z. Composing fixed-axis rotations in that order is the same
        /// as the quaternion product Rz * Ry * Rx, which is what this computes.
        /// </remarks>
        public static Quaternion FromRollPitchYaw(double roll, double pitch, double yaw)
        {
            var qx = FromAxisAngle(Vector3.UnitX, roll);
            var qy = FromAxisAngle(Vector3.UnitY, pitch);
            var qz = FromAxisAngle(Vector3.UnitZ, yaw);
            return qz * qy * qx;
        }

        /// <summary>Hamilton product. <c>a * b</c> applies b first, then a.</summary>
        public static Quaternion operator *(Quaternion a, Quaternion b)
            => new(
                a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z,
                a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
                a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
                a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W);

        public Quaternion Conjugate() => new(W, -X, -Y, -Z);

        public double Norm => System.Math.Sqrt(W * W + X * X + Y * Y + Z * Z);

        /// <summary>
        /// Renormalises. Long kinematic chains drift away from unit length through
        /// accumulated rounding; left uncorrected this shows up as a model that
        /// slowly scales as joints move.
        /// </summary>
        public Quaternion Normalized()
        {
            var n = Norm;
            if (n < 1e-12)
                throw new InvalidOperationException("Cannot normalize a zero quaternion.");
            return new Quaternion(W / n, X / n, Y / n, Z / n);
        }

        /// <summary>Rotates a vector by this quaternion.</summary>
        public Vector3 Rotate(Vector3 v)
        {
            // v' = v + 2 * cross(q.xyz, cross(q.xyz, v) + q.w * v)
            // Cheaper and better conditioned than building a rotation matrix.
            var u = new Vector3(X, Y, Z);
            var t = u.Cross(v) * 2.0;
            return v + t * W + u.Cross(t);
        }

        public bool Equals(Quaternion o)
            => W.Equals(o.W) && X.Equals(o.X) && Y.Equals(o.Y) && Z.Equals(o.Z);

        public override bool Equals(object? obj) => obj is Quaternion q && Equals(q);
        public override int GetHashCode() => HashCode.Combine(W, X, Y, Z);

        /// <summary>
        /// Compares rotations, treating q and -q as equal.
        /// </summary>
        /// <remarks>
        /// A quaternion and its negation represent the same rotation. Comparing
        /// components directly makes correct code fail its own tests roughly half
        /// the time, depending on which branch a square root took.
        /// </remarks>
        public bool ApproximatelyEquals(Quaternion o, double tol = 1e-9)
        {
            // `this` is copied to a local because a local function in a struct
            // cannot capture instance members.
            var self = this;
            bool Same(Quaternion b) =>
                System.Math.Abs(self.W - b.W) < tol && System.Math.Abs(self.X - b.X) < tol
                && System.Math.Abs(self.Y - b.Y) < tol && System.Math.Abs(self.Z - b.Z) < tol;
            return Same(o) || Same(new Quaternion(-o.W, -o.X, -o.Y, -o.Z));
        }

        public override string ToString() => $"[w={W:F6}, ({X:F6}, {Y:F6}, {Z:F6})]";
    }
}
