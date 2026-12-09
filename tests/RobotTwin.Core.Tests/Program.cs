using System;
using static RobotTwin.Core.Tests.TestHarness;

namespace RobotTwin.Core.Tests
{
    /// <summary>
    /// Test entry point. Exits non-zero on any failure so CI can gate on it.
    /// </summary>
    public static class Program
    {
        public static int Main()
        {
            Console.WriteLine("RobotTwin.Core test suite");
            Console.WriteLine(new string('-', 60));

            MathTests.Register();
            UrdfTests.Register();
            KinematicsTests.Register();

            return Run();
        }
    }
}
