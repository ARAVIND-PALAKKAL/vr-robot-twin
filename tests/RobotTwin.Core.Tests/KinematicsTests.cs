using System.Collections.Generic;
using System.Linq;
using RobotTwin.Core.Kinematics;
using RobotTwin.Core.Math;
using RobotTwin.Core.Urdf;
using static RobotTwin.Core.Tests.TestHarness;

namespace RobotTwin.Core.Tests
{
    public static class KinematicsTests
    {
        private const double Pi = System.Math.PI;

        /// <summary>
        /// A planar two-link arm with unit-length links, both revolute about Z.
        /// </summary>
        /// <remarks>
        /// Chosen because its forward kinematics have a closed form that can be
        /// written down by hand:
        ///   x = cos(q1) + cos(q1 + q2)
        ///   y = sin(q1) + sin(q1 + q2)
        /// Testing against an independently derived formula, rather than
        /// against the code's own output, is what makes these tests meaningful.
        /// </remarks>
        private const string PlanarArm = @"
<robot name='planar_2r'>
  <link name='base_link'/>
  <link name='link1'/>
  <link name='link2'/>
  <joint name='q1' type='continuous'>
    <parent link='base_link'/><child link='link1'/>
    <origin xyz='0 0 0'/><axis xyz='0 0 1'/>
  </joint>
  <joint name='q2' type='continuous'>
    <parent link='link1'/><child link='link2'/>
    <origin xyz='1 0 0'/><axis xyz='0 0 1'/>
  </joint>
</robot>";

        private static Vector3 AnalyticTip(double q1, double q2)
            => new Vector3(
                System.Math.Cos(q1) + System.Math.Cos(q1 + q2),
                System.Math.Sin(q1) + System.Math.Sin(q1 + q2),
                0);

        /// <summary>The tip is one unit along +X from the link2 frame.</summary>
        private static Vector3 TipFromModel(RobotModel m, JointConfiguration c)
            => ForwardKinematics
                .ComputeLinkPose(m, c, "link2")
                .TransformPoint(Vector3.UnitX);

        public static void Register()
        {
            Test("FK at zero configuration places links along +X", () =>
            {
                var m = UrdfParser.Parse(PlanarArm);
                var poses = ForwardKinematics.ComputeLinkPoses(m, m.ZeroConfiguration());

                True(poses["base_link"].ApproximatelyEquals(Transform3.Identity, 1e-12),
                    "root must be at the origin");
                True(poses["link1"].Translation.ApproximatelyEquals(Vector3.Zero, 1e-12),
                    $"link1 origin, got {poses["link1"].Translation}");
                True(poses["link2"].Translation.ApproximatelyEquals(Vector3.UnitX, 1e-12),
                    $"link2 should be 1 along +X, got {poses["link2"].Translation}");
            });

            Test("FK matches the analytic 2R solution across the workspace", () =>
            {
                var m = UrdfParser.Parse(PlanarArm);

                var angles = new[] { 0.0, 0.3, Pi / 4, Pi / 2, 2.0, Pi, -0.7, -2.2 };
                foreach (var q1 in angles)
                {
                    foreach (var q2 in angles)
                    {
                        var c = JointConfiguration.FromValues(
                            new Dictionary<string, double> { ["q1"] = q1, ["q2"] = q2 });

                        var actual = TipFromModel(m, c);
                        var expected = AnalyticTip(q1, q2);

                        True(actual.ApproximatelyEquals(expected, 1e-10),
                            $"q1={q1:F3} q2={q2:F3}: expected {expected}, got {actual}");
                    }
                }
            });

            Test("FK composes rotation down the chain", () =>
            {
                var m = UrdfParser.Parse(PlanarArm);
                var c = JointConfiguration.FromValues(
                    new Dictionary<string, double> { ["q1"] = Pi / 2, ["q2"] = Pi / 2 });

                // link2's frame is rotated by q1+q2 = 180 degrees about Z.
                var rot = ForwardKinematics.ComputeLinkPose(m, c, "link2").Rotation;
                var expected = Quaternion.FromAxisAngle(Vector3.UnitZ, Pi);
                True(rot.ApproximatelyEquals(expected, 1e-12),
                    $"expected a 180 degree rotation, got {rot}");
            });

            Test("Prismatic joints translate along their axis", () =>
            {
                var m = UrdfParser.Parse(@"
<robot name='slider'>
  <link name='base_link'/><link name='carriage'/>
  <joint name='s' type='prismatic'>
    <parent link='base_link'/><child link='carriage'/>
    <axis xyz='0 0 1'/>
    <limit lower='0' upper='2' effort='1' velocity='1'/>
  </joint>
</robot>");
                var c = JointConfiguration.FromValues(
                    new Dictionary<string, double> { ["s"] = 1.25 });
                var p = ForwardKinematics.ComputeLinkPose(m, c, "carriage").Translation;
                True(p.ApproximatelyEquals(new Vector3(0, 0, 1.25), 1e-12),
                    $"expected 1.25 along Z, got {p}");
            });

            Test("Prismatic motion is independent of axis magnitude", () =>
            {
                // A non-unit axis must not scale the travel; URDF axes are
                // directions, and the joint value is the distance.
                var m = UrdfParser.Parse(@"
<robot name='slider'>
  <link name='a'/><link name='b'/>
  <joint name='s' type='prismatic'>
    <parent link='a'/><child link='b'/>
    <axis xyz='0 0 5'/>
    <limit lower='0' upper='2' effort='1' velocity='1'/>
  </joint>
</robot>");
                var c = JointConfiguration.FromValues(
                    new Dictionary<string, double> { ["s"] = 1.0 });
                var p = ForwardKinematics.ComputeLinkPose(m, c, "b").Translation;
                Close(1.0, p.Z, 1e-12, "travel should be 1.0, not 5.0");
            });

            Test("Fixed joints contribute their origin and nothing else", () =>
            {
                var m = UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/>
  <joint name='f' type='fixed'>
    <parent link='a'/><child link='b'/>
    <origin xyz='0 0.3 0' rpy='0 0 1.5707963267948966'/>
  </joint>
</robot>");
                // A value for a fixed joint must be ignored entirely.
                var c = JointConfiguration.FromValues(
                    new Dictionary<string, double> { ["f"] = 99.0 });
                var pose = ForwardKinematics.ComputeLinkPose(m, c, "b");

                True(pose.Translation.ApproximatelyEquals(new Vector3(0, 0.3, 0), 1e-12));
                True(pose.Rotation.ApproximatelyEquals(
                        Quaternion.FromAxisAngle(Vector3.UnitZ, Pi / 2), 1e-12),
                    "fixed joint rotation should come from its origin only");
            });

            Test("FK clamps joint values to limits by default", () =>
            {
                var m = UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/>
  <joint name='j' type='revolute'>
    <parent link='a'/><child link='b'/>
    <origin xyz='1 0 0'/><axis xyz='0 0 1'/>
    <limit lower='0' upper='0' effort='1' velocity='1'/>
  </joint>
</robot>");
                var c = JointConfiguration.FromValues(
                    new Dictionary<string, double> { ["j"] = Pi });

                var clamped = ForwardKinematics.ComputeLinkPose(m, c, "b");
                True(clamped.Rotation.ApproximatelyEquals(Quaternion.Identity, 1e-12),
                    "a joint pinned to [0,0] must not rotate");

                var unclamped = ForwardKinematics.ComputeLinkPose(
                    m, c, "b", clampToLimits: false);
                False(unclamped.Rotation.ApproximatelyEquals(Quaternion.Identity, 1e-6),
                    "with clamping disabled the joint should actually rotate");
            });

            Test("Missing joint values are treated as zero", () =>
            {
                var m = UrdfParser.Parse(PlanarArm);
                var partial = JointConfiguration.FromValues(
                    new Dictionary<string, double> { ["q1"] = Pi / 2 });

                var actual = TipFromModel(m, partial);
                var expected = AnalyticTip(Pi / 2, 0.0);
                True(actual.ApproximatelyEquals(expected, 1e-10),
                    $"expected {expected}, got {actual}");
            });

            Test("Relative pose between two links is frame-correct", () =>
            {
                var m = UrdfParser.Parse(PlanarArm);
                var c = JointConfiguration.FromValues(
                    new Dictionary<string, double> { ["q1"] = 0.6, ["q2"] = -1.1 });

                var rel = ForwardKinematics.ComputeRelativePose(m, c, "link1", "link2");

                // link2 sits 1 unit along link1's X, rotated by q2.
                True(rel.Translation.ApproximatelyEquals(Vector3.UnitX, 1e-12),
                    $"expected unit offset along X, got {rel.Translation}");
                True(rel.Rotation.ApproximatelyEquals(
                        Quaternion.FromAxisAngle(Vector3.UnitZ, -1.1), 1e-12));
            });

            Test("JointChainTo returns the path from the root in order", () =>
            {
                var m = UrdfParser.Parse(PlanarArm);
                var chain = ForwardKinematics.JointChainTo(m, "link2")
                    .Select(j => j.Name).ToList();
                Equal(2, chain.Count, "chain length");
                Equal("q1", chain[0], "first joint");
                Equal("q2", chain[1], "second joint");
            });

            Test("JointChainTo for the root link is empty", () =>
            {
                var m = UrdfParser.Parse(PlanarArm);
                Equal(0, ForwardKinematics.JointChainTo(m, "base_link").Count, "root chain");
            });

            Test("JointConfiguration.With does not mutate the original", () =>
            {
                var a = JointConfiguration.FromValues(
                    new Dictionary<string, double> { ["q1"] = 1.0 });
                var b = a.With("q1", 2.0);

                Close(1.0, a["q1"], 1e-12, "original must be unchanged");
                Close(2.0, b["q1"], 1e-12, "copy must carry the new value");
            });

            Test("A deep chain stays numerically stable", () =>
            {
                // 50 links, each offset 0.1 along X with no rotation. The tip
                // must land at exactly 5.0; drift here would indicate the
                // transform composition is accumulating error.
                var sb = new System.Text.StringBuilder();
                sb.Append("<robot name='chain'><link name='l0'/>");
                for (var i = 1; i <= 50; i++)
                {
                    sb.Append($"<link name='l{i}'/>");
                    sb.Append($"<joint name='j{i}' type='continuous'>");
                    sb.Append($"<parent link='l{i - 1}'/><child link='l{i}'/>");
                    sb.Append("<origin xyz='0.1 0 0'/><axis xyz='0 0 1'/>");
                    sb.Append("</joint>");
                }
                sb.Append("</robot>");

                var m = UrdfParser.Parse(sb.ToString());
                var pose = ForwardKinematics.ComputeLinkPose(m, m.ZeroConfiguration(), "l50");
                Close(5.0, pose.Translation.X, 1e-12, "tip position after 50 links");
            });
        }
    }
}
