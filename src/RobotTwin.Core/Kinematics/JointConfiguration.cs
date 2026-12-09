using System.Collections.Generic;
using System.Linq;

namespace RobotTwin.Core.Kinematics
{
    /// <summary>
    /// Joint values by joint name.
    /// </summary>
    /// <remarks>
    /// Immutable, and keyed by name rather than index. An index-keyed vector is
    /// faster but couples every caller to the joint ordering; when someone later
    /// adds a joint to the URDF, an index-based configuration silently shifts
    /// every value by one and the robot folds in on itself. Naming them makes
    /// that failure impossible.
    /// </remarks>
    public sealed class JointConfiguration
    {
        private readonly Dictionary<string, double> _values;

        private JointConfiguration(Dictionary<string, double> values) => _values = values;

        public static JointConfiguration Empty() => new(new Dictionary<string, double>());

        public static JointConfiguration FromValues(IDictionary<string, double> values)
            => new(new Dictionary<string, double>(values));

        public IReadOnlyCollection<string> JointNames => _values.Keys;

        public int Count => _values.Count;

        /// <summary>Value for a joint, or 0 when unset.</summary>
        public double this[string jointName]
            => _values.TryGetValue(jointName, out var v) ? v : 0.0;

        public bool Contains(string jointName) => _values.ContainsKey(jointName);

        /// <summary>Returns a copy with one joint changed.</summary>
        public JointConfiguration With(string jointName, double value)
        {
            var copy = new Dictionary<string, double>(_values) { [jointName] = value };
            return new JointConfiguration(copy);
        }

        /// <summary>Returns a copy with several joints changed.</summary>
        public JointConfiguration With(IDictionary<string, double> updates)
        {
            var copy = new Dictionary<string, double>(_values);
            foreach (var (k, v) in updates) copy[k] = v;
            return new JointConfiguration(copy);
        }

        public IReadOnlyDictionary<string, double> ToDictionary()
            => new Dictionary<string, double>(_values);

        public override string ToString()
            => "{" + string.Join(", ",
                _values.OrderBy(kv => kv.Key).Select(kv => $"{kv.Key}={kv.Value:F4}")) + "}";
    }
}
