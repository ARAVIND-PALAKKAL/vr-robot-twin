using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace RobotTwin.Core.Tests
{
    /// <summary>
    /// A minimal test harness.
    /// </summary>
    /// <remarks>
    /// <para>
    /// This exists instead of xUnit or NUnit because the build environment has
    /// no access to a NuGet feed, and a test suite that cannot run is worth
    /// nothing. It supports the handful of things these tests actually need:
    /// named cases, assertions with useful failure messages, expected
    /// exceptions, and a non-zero exit code on failure so CI can gate on it.
    /// </para>
    /// <para>
    /// Swapping to xUnit later is mechanical -- the test bodies are already
    /// plain methods with assertions. On a machine with network access,
    /// <c>dotnet add package xunit</c> and a <c>[Fact]</c> attribute per case
    /// is the whole migration.
    /// </para>
    /// </remarks>
    public static class TestHarness
    {
        private sealed class Case
        {
            public string Name { get; }
            public Action Body { get; }
            public Case(string name, Action body) { Name = name; Body = body; }
        }

        private static readonly List<Case> Cases = new List<Case>();
        private static readonly List<string> Failures = new List<string>();

        public static void Test(string name, Action body)
            => Cases.Add(new Case(name, body));

        public static int Run()
        {
            var sw = Stopwatch.StartNew();
            var passed = 0;

            foreach (var c in Cases)
            {
                try
                {
                    c.Body();
                    passed++;
                    Console.WriteLine($"  PASS  {c.Name}");
                }
                catch (Exception ex)
                {
                    Failures.Add($"{c.Name}: {ex.Message}");
                    Console.WriteLine($"  FAIL  {c.Name}");
                    Console.WriteLine($"        {ex.Message}");
                }
            }

            sw.Stop();
            Console.WriteLine();
            Console.WriteLine(
                $"{passed}/{Cases.Count} passed in {sw.ElapsedMilliseconds} ms");

            if (Failures.Count > 0)
            {
                Console.WriteLine();
                Console.WriteLine($"{Failures.Count} failure(s):");
                foreach (var f in Failures) Console.WriteLine($"  - {f}");
                return 1;
            }

            return 0;
        }

        // ------------------------------------------------------ assertions --

        public static void True(bool condition, string message = "expected true")
        {
            if (!condition) throw new Exception(message);
        }

        public static void False(bool condition, string message = "expected false")
        {
            if (condition) throw new Exception(message);
        }

        public static void Equal<T>(T expected, T actual, string? context = null)
        {
            if (!EqualityComparer<T>.Default.Equals(expected, actual))
            {
                throw new Exception(
                    $"{context ?? "values differ"}: expected <{expected}>, got <{actual}>");
            }
        }

        public static void Close(
            double expected, double actual, double tol = 1e-9, string? context = null)
        {
            if (System.Math.Abs(expected - actual) > tol)
            {
                throw new Exception(
                    $"{context ?? "values differ"}: expected {expected:R} "
                    + $"within {tol:R}, got {actual:R} "
                    + $"(difference {System.Math.Abs(expected - actual):R})");
            }
        }

        /// <summary>Asserts that <paramref name="body"/> throws TException.</summary>
        public static TException Throws<TException>(Action body)
            where TException : Exception
        {
            try
            {
                body();
            }
            catch (TException ex)
            {
                return ex;
            }
            catch (Exception ex)
            {
                throw new Exception(
                    $"expected {typeof(TException).Name}, got {ex.GetType().Name}: {ex.Message}");
            }

            throw new Exception($"expected {typeof(TException).Name}, but nothing was thrown");
        }
    }
}
