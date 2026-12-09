using System;
using RobotTwin.Core.Math;
using static RobotTwin.Core.Tests.TestHarness;

namespace RobotTwin.Core.Tests
{
    public static class MathTests
    {
        private const double Pi = System.Math.PI;

        public static void Register()
        {
            // ------------------------------------------------------ vectors --

            Test("Vector3 cross product follows the right-hand rule", () =>
            {
                var c = Vector3.UnitX.Cross(Vector3.UnitY);
                True(c.ApproximatelyEquals(Vector3.UnitZ), $"x cross y should be z, got {c}");
            });

            Test("Vector3 normalize of a zero vector throws", () =>
                Throws<InvalidOperationException>(() => Vector3.Zero.Normalized()));

            Test("Vector3 length is Euclidean", () =>
                Close(5.0, new Vector3(3, 4, 0).Length));

            // -------------------------------------------------- quaternions --

            Test("Quaternion rotates a vector 90 degrees about Z", () =>
            {
                var q = Quaternion.FromAxisAngle(Vector3.UnitZ, Pi / 2);
                var r = q.Rotate(Vector3.UnitX);
                True(r.ApproximatelyEquals(Vector3.UnitY, 1e-12),
                    $"expected +Y, got {r}");
            });

            Test("Quaternion rotation of 360 degrees is identity on vectors", () =>
            {
                var q = Quaternion.FromAxisAngle(Vector3.UnitY, 2 * Pi);
                var v = new Vector3(1, 2, 3);
                True(q.Rotate(v).ApproximatelyEquals(v, 1e-12));
            });

            Test("Quaternion conjugate undoes a rotation", () =>
            {
                var q = Quaternion.FromAxisAngle(new Vector3(1, 2, 3), 0.7);
                var v = new Vector3(-4, 0.5, 2);
                var round = q.Conjugate().Rotate(q.Rotate(v));
                True(round.ApproximatelyEquals(v, 1e-12), $"round trip gave {round}");
            });

            Test("Quaternion composition applies the right-hand operand first", () =>
            {
                // Rotate +X by 90 deg about Z gives +Y; then 90 deg about X
                // leaves +Y -> +Z.
                var rz = Quaternion.FromAxisAngle(Vector3.UnitZ, Pi / 2);
                var rx = Quaternion.FromAxisAngle(Vector3.UnitX, Pi / 2);
                var r = (rx * rz).Rotate(Vector3.UnitX);
                True(r.ApproximatelyEquals(Vector3.UnitZ, 1e-12),
                    $"expected +Z, got {r}");
            });

            Test("Quaternion ApproximatelyEquals treats q and -q as the same rotation", () =>
            {
                var q = Quaternion.FromAxisAngle(Vector3.UnitZ, 1.1);
                var neg = new Quaternion(-q.W, -q.X, -q.Y, -q.Z);
                True(q.ApproximatelyEquals(neg),
                    "q and -q denote the same rotation and must compare equal");
            });

            Test("Quaternion stays unit length after composition", () =>
            {
                var q = Quaternion.Identity;
                for (var i = 0; i < 1000; i++)
                    q = q * Quaternion.FromAxisAngle(new Vector3(1, 1, 1), 0.01);
                Close(1.0, q.Norm, 1e-9, "norm after 1000 compositions");
            });

            // ---------------------------------- URDF roll-pitch-yaw ordering --

            Test("FromRollPitchYaw matches fixed-axis XYZ composition", () =>
            {
                const double r = 0.3, p = -0.7, y = 1.2;
                var actual = Quaternion.FromRollPitchYaw(r, p, y);

                // Fixed-axis roll, then pitch, then yaw is Rz * Ry * Rx.
                var expected =
                    Quaternion.FromAxisAngle(Vector3.UnitZ, y)
                    * Quaternion.FromAxisAngle(Vector3.UnitY, p)
                    * Quaternion.FromAxisAngle(Vector3.UnitX, r);

                True(actual.ApproximatelyEquals(expected, 1e-12),
                    $"expected {expected}, got {actual}");
            });

            Test("Yaw of 90 degrees maps +X to +Y", () =>
            {
                var q = Quaternion.FromRollPitchYaw(0, 0, Pi / 2);
                True(q.Rotate(Vector3.UnitX).ApproximatelyEquals(Vector3.UnitY, 1e-12));
            });

            Test("Pitch of 90 degrees maps +X to -Z", () =>
            {
                // Right-handed rotation about +Y takes +X toward -Z.
                var q = Quaternion.FromRollPitchYaw(0, Pi / 2, 0);
                var r = q.Rotate(Vector3.UnitX);
                True(r.ApproximatelyEquals(new Vector3(0, 0, -1), 1e-12),
                    $"expected -Z, got {r}");
            });

            // --------------------------------------------------- transforms --

            Test("Transform3 composition applies the right operand first", () =>
            {
                // Translate +1 along X, then rotate 90 deg about Z.
                var t = Transform3.FromTranslation(Vector3.UnitX);
                var r = Transform3.FromRotation(
                    Quaternion.FromAxisAngle(Vector3.UnitZ, Pi / 2));

                var p = (r * t).TransformPoint(Vector3.Zero);
                True(p.ApproximatelyEquals(Vector3.UnitY, 1e-12),
                    $"rotate-after-translate should give +Y, got {p}");

                var p2 = (t * r).TransformPoint(Vector3.Zero);
                True(p2.ApproximatelyEquals(Vector3.UnitX, 1e-12),
                    $"translate-after-rotate should give +X, got {p2}");
            });

            Test("Transform3 inverse round-trips to identity", () =>
            {
                var t = new Transform3(
                    new Vector3(1.5, -2, 0.25),
                    Quaternion.FromRollPitchYaw(0.2, 0.4, -0.9));

                var id = t * t.Inverse();
                True(id.ApproximatelyEquals(Transform3.Identity, 1e-12),
                    $"t * t^-1 should be identity, got {id}");
            });

            Test("Transform3 TransformDirection ignores translation", () =>
            {
                var t = new Transform3(new Vector3(100, 200, 300), Quaternion.Identity);
                var d = t.TransformDirection(Vector3.UnitX);
                True(d.ApproximatelyEquals(Vector3.UnitX),
                    "a direction must not be displaced by translation");
            });
        }
    }
}
