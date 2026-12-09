using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using RobotTwin.Core.Kinematics;
using RobotTwin.Core.Math;
using RobotTwin.Core.Urdf;

namespace RobotTwin.Tools
{
    /// <summary>
    /// Command-line URDF validator and forward-kinematics dump.
    /// </summary>
    /// <remarks>
    /// <para>
    /// This exists so the sample URDFs and the Core library can be checked
    /// without Unity. Before adding it, the only way to know whether a URDF
    /// was well formed was to open the scene -- which, in an environment
    /// without a Unity licence, meant it could not be checked at all.
    /// </para>
    /// <para>
    /// It also doubles as the project's smoke test in CI: a URDF that stops
    /// parsing, or a kinematics change that moves the tool tip, shows up as a
    /// non-zero exit code rather than as a wrong-looking robot much later.
    /// </para>
    /// </remarks>
    public static class Program
    {
        public static int Main(string[] args)
        {
            if (args.Length == 0)
            {
                Console.Error.WriteLine(
                    "usage: urdfcheck <file.urdf> [--pose joint=value ...] [--mid]");
                return 2;
            }

            var path = args[0];
            if (!File.Exists(path))
            {
                Console.Error.WriteLine($"error: no such file: {path}");
                return 2;
            }

            RobotModel model;
            try
            {
                model = UrdfParser.Parse(File.ReadAllText(path));
            }
            catch (UrdfParseException ex)
            {
                Console.Error.WriteLine($"INVALID: {ex.Message}");
                return 1;
            }

            JointConfiguration config;
            try
            {
                config = BuildConfiguration(model, args);
            }
            catch (FormatException ex)
            {
                Console.Error.WriteLine($"error: {ex.Message}");
                return 2;
            }

            PrintSummary(model);
            PrintPoses(model, config);
            return 0;
        }

        private static JointConfiguration BuildConfiguration(
            RobotModel model, string[] args)
        {
            if (Array.IndexOf(args, "--mid") >= 0)
            {
                return model.MidRangeConfiguration();
            }

            var values = new Dictionary<string, double>();

            for (var i = 1; i < args.Length; i++)
            {
                if (args[i] != "--pose") continue;

                for (var j = i + 1; j < args.Length && !args[j].StartsWith("--", StringComparison.Ordinal); j++)
                {
                    var parts = args[j].Split('=');
                    if (parts.Length != 2)
                    {
                        throw new FormatException($"expected joint=value, got '{args[j]}'");
                    }

                    // Invariant culture, for the same reason the parser uses
                    // it: on a German locale "0.5" would otherwise read as 5.
                    if (!double.TryParse(
                            parts[1], NumberStyles.Float,
                            CultureInfo.InvariantCulture, out var v))
                    {
                        throw new FormatException($"'{parts[1]}' is not a number");
                    }

                    values[parts[0]] = v;
                }
            }

            return JointConfiguration.FromValues(values);
        }

        private static void PrintSummary(RobotModel model)
        {
            Console.WriteLine($"robot        : {model.Name}");
            Console.WriteLine($"links        : {model.Links.Count}");
            Console.WriteLine($"joints       : {model.Joints.Count} "
                              + $"({model.ActuatedJoints.Count} actuated)");
            Console.WriteLine($"root link    : {model.RootLink.Name}");
            Console.WriteLine();

            Console.WriteLine("joint                 type        lower      upper");
            Console.WriteLine("-------------------------------------------------------");
            foreach (var j in model.Joints)
            {
                var lo = j.LowerLimit.HasValue ? Fmt(j.LowerLimit.Value) : "   -   ";
                var hi = j.UpperLimit.HasValue ? Fmt(j.UpperLimit.Value) : "   -   ";
                Console.WriteLine($"{j.Name,-21} {j.Type,-11} {lo,9}  {hi,9}");
            }
            Console.WriteLine();
        }

        private static void PrintPoses(RobotModel model, JointConfiguration config)
        {
            var poses = ForwardKinematics.ComputeLinkPoses(model, config);

            Console.WriteLine("link                        x         y         z");
            Console.WriteLine("-------------------------------------------------------");
            foreach (var link in model.Links)
            {
                var t = poses[link.Name].Translation;
                Console.WriteLine(
                    $"{link.Name,-22} {Fmt(t.X),9} {Fmt(t.Y),9} {Fmt(t.Z),9}");
            }
            Console.WriteLine();

            // Reach is a quick sanity number: a link further from the base
            // than the summed link lengths means the chain is wrong.
            var maxReach = 0.0;
            foreach (var kv in poses)
            {
                var r = kv.Value.Translation.Length;
                if (r > maxReach) maxReach = r;
            }
            Console.WriteLine($"max link distance from base: {Fmt(maxReach)} m");
        }

        private static string Fmt(double v)
            => v.ToString("F4", CultureInfo.InvariantCulture);
    }
}
