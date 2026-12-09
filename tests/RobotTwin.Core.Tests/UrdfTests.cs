using System.Globalization;
using System.Linq;
using System.Threading;
using RobotTwin.Core.Math;
using RobotTwin.Core.Urdf;
using static RobotTwin.Core.Tests.TestHarness;

namespace RobotTwin.Core.Tests
{
    public static class UrdfTests
    {
        /// <summary>A two-link arm with one revolute joint.</summary>
        private const string SimpleArm = @"
<robot name='simple_arm'>
  <link name='base_link'/>
  <link name='link1'/>
  <joint name='joint1' type='revolute'>
    <parent link='base_link'/>
    <child link='link1'/>
    <origin xyz='0 0 0.5' rpy='0 0 0'/>
    <axis xyz='0 0 1'/>
    <limit lower='-1.57' upper='1.57' effort='10' velocity='1'/>
  </joint>
</robot>";

        public static void Register()
        {
            // ----------------------------------------------------- parsing --

            Test("Parses links and joints", () =>
            {
                var m = UrdfParser.Parse(SimpleArm);
                Equal("simple_arm", m.Name, "robot name");
                Equal(2, m.Links.Count, "link count");
                Equal(1, m.Joints.Count, "joint count");
                Equal("base_link", m.RootLink.Name, "root link");
            });

            Test("Parses joint origin and axis", () =>
            {
                var j = UrdfParser.Parse(SimpleArm).GetJoint("joint1");
                True(j.Origin.Translation.ApproximatelyEquals(new Vector3(0, 0, 0.5)));
                True(j.Axis.ApproximatelyEquals(Vector3.UnitZ));
                Equal(JointType.Revolute, j.Type, "joint type");
            });

            Test("Parses joint limits", () =>
            {
                var j = UrdfParser.Parse(SimpleArm).GetJoint("joint1");
                Close(-1.57, j.LowerLimit!.Value, 1e-12);
                Close(1.57, j.UpperLimit!.Value, 1e-12);
                Close(10, j.Effort!.Value, 1e-12);
            });

            Test("Omitted axis defaults to +X per the URDF spec", () =>
            {
                var m = UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/>
  <joint name='j' type='continuous'>
    <parent link='a'/><child link='b'/>
  </joint>
</robot>");
                True(m.GetJoint("j").Axis.ApproximatelyEquals(Vector3.UnitX),
                    "an omitted <axis> means rotation about X, not no motion");
            });

            Test("Decimal parsing is culture-invariant", () =>
            {
                // On a German locale, double.Parse("0.5") against the current
                // culture yields 5. This test pins the behaviour by forcing
                // that culture during the parse.
                var original = Thread.CurrentThread.CurrentCulture;
                try
                {
                    Thread.CurrentThread.CurrentCulture = new CultureInfo("de-DE");
                    var j = UrdfParser.Parse(SimpleArm).GetJoint("joint1");
                    Close(0.5, j.Origin.Translation.Z, 1e-12,
                        "0.5 must parse as one half under a comma-decimal locale");
                }
                finally
                {
                    Thread.CurrentThread.CurrentCulture = original;
                }
            });

            Test("Parses geometry primitives", () =>
            {
                var m = UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'>
    <visual>
      <origin xyz='1 2 3'/>
      <geometry><cylinder radius='0.1' length='0.4'/></geometry>
    </visual>
  </link>
</robot>");
                var v = m.GetLink("a").Visuals.Single();
                var cyl = (UrdfCylinder)v.Geometry;
                Close(0.1, cyl.Radius, 1e-12);
                Close(0.4, cyl.Length, 1e-12);
                True(v.Origin.Translation.ApproximatelyEquals(new Vector3(1, 2, 3)));
            });

            // -------------------------------------------------- validation --

            Test("Rejects a joint referencing an undefined link", () =>
            {
                var ex = Throws<UrdfParseException>(() => UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/>
  <joint name='j' type='fixed'>
    <parent link='a'/><child link='ghost'/>
  </joint>
</robot>"));
                True(ex.Message.Contains("ghost"), "message should name the missing link");
            });

            Test("Rejects a cycle in the joint graph", () =>
            {
                var ex = Throws<UrdfParseException>(() => UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/>
  <joint name='j1' type='fixed'><parent link='a'/><child link='b'/></joint>
  <joint name='j2' type='fixed'><parent link='b'/><child link='a'/></joint>
</robot>"));
                True(ex.Message.Contains("cycle") || ex.Message.Contains("root"),
                    $"expected a cycle or root diagnostic, got: {ex.Message}");
            });

            Test("Rejects a link with two parent joints", () =>
            {
                var ex = Throws<UrdfParseException>(() => UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/><link name='c'/>
  <joint name='j1' type='fixed'><parent link='a'/><child link='c'/></joint>
  <joint name='j2' type='fixed'><parent link='b'/><child link='c'/></joint>
</robot>"));
                True(ex.Message.Contains("'c'"), "message should name the over-parented link");
            });

            Test("Rejects a disconnected link", () =>
            {
                var ex = Throws<UrdfParseException>(() => UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/><link name='island'/>
  <joint name='j' type='fixed'><parent link='a'/><child link='b'/></joint>
</robot>"));
                True(ex.Message.Contains("root") || ex.Message.Contains("island"),
                    $"expected a connectivity diagnostic, got: {ex.Message}");
            });

            Test("Rejects a revolute joint with no limits", () =>
            {
                var ex = Throws<UrdfParseException>(() => UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/>
  <joint name='j' type='revolute'>
    <parent link='a'/><child link='b'/><axis xyz='0 0 1'/>
  </joint>
</robot>"));
                True(ex.Message.Contains("continuous"),
                    "the message should point at the correct joint type");
            });

            Test("Rejects an actuated joint with a zero axis", () =>
                Throws<UrdfParseException>(() => UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/>
  <joint name='j' type='continuous'>
    <parent link='a'/><child link='b'/><axis xyz='0 0 0'/>
  </joint>
</robot>")));

            Test("Rejects inverted joint limits", () =>
                Throws<UrdfParseException>(() => UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/>
  <joint name='j' type='revolute'>
    <parent link='a'/><child link='b'/><axis xyz='0 0 1'/>
    <limit lower='1.0' upper='-1.0' effort='1' velocity='1'/>
  </joint>
</robot>")));

            Test("Rejects duplicate link names", () =>
                Throws<UrdfParseException>(() => UrdfParser.Parse(
                    "<robot name='r'><link name='a'/><link name='a'/></robot>")));

            Test("Rejects malformed XML", () =>
                Throws<UrdfParseException>(() => UrdfParser.Parse("<robot><link")));

            Test("Rejects a non-robot root element", () =>
                Throws<UrdfParseException>(() => UrdfParser.Parse("<thing/>")));

            Test("Rejects a document with no links", () =>
                Throws<UrdfParseException>(() => UrdfParser.Parse("<robot name='r'/>")));

            Test("Rejects a non-numeric dimension", () =>
                Throws<UrdfParseException>(() => UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'>
    <visual><geometry><sphere radius='big'/></geometry></visual>
  </link>
</robot>")));

            // ------------------------------------------------ model/joints --

            Test("Fixed joints are not actuated", () =>
            {
                var m = UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/><link name='c'/>
  <joint name='fixed1' type='fixed'><parent link='a'/><child link='b'/></joint>
  <joint name='cont1' type='continuous'>
    <parent link='b'/><child link='c'/><axis xyz='0 1 0'/>
  </joint>
</robot>");
                Equal(1, m.ActuatedJoints.Count, "actuated joint count");
                Equal("cont1", m.ActuatedJoints[0].Name, "actuated joint");
            });

            Test("ClampToLimits bounds a revolute joint", () =>
            {
                var j = UrdfParser.Parse(SimpleArm).GetJoint("joint1");
                Close(1.57, j.ClampToLimits(10.0), 1e-12, "upper clamp");
                Close(-1.57, j.ClampToLimits(-10.0), 1e-12, "lower clamp");
                Close(0.5, j.ClampToLimits(0.5), 1e-12, "in-range value unchanged");
            });

            Test("ClampToLimits leaves continuous joints unbounded", () =>
            {
                var m = UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/>
  <joint name='j' type='continuous'>
    <parent link='a'/><child link='b'/><axis xyz='0 0 1'/>
    <limit lower='-1' upper='1' effort='1' velocity='1'/>
  </joint>
</robot>");
                Close(100.0, m.GetJoint("j").ClampToLimits(100.0), 1e-12,
                    "a continuous joint must rotate freely even if limits are present");
            });

            Test("MidRangeConfiguration sits between the limits", () =>
            {
                var m = UrdfParser.Parse(@"
<robot name='r'>
  <link name='a'/><link name='b'/>
  <joint name='j' type='revolute'>
    <parent link='a'/><child link='b'/><axis xyz='0 0 1'/>
    <limit lower='1.0' upper='3.0' effort='1' velocity='1'/>
  </joint>
</robot>");
                Close(2.0, m.MidRangeConfiguration()["j"], 1e-12);
            });
        }
    }
}
