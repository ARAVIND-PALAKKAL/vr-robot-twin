using System;
using System.Collections.Generic;
using System.IO;
using RobotTwin.Core.Kinematics;
using RobotTwin.Core.Urdf;
using UnityEngine;

namespace RobotTwin.Unity
{
    /// <summary>
    /// Loads a URDF, builds the robot in the scene, and drives its joints.
    /// </summary>
    /// <remarks>
    /// <para>
    /// This is the only MonoBehaviour that owns robot state. Everything it
    /// does is delegated to <c>RobotTwin.Core</c>, which is plain C# and
    /// covered by the unit tests; this class is deliberately thin, because
    /// code inside a MonoBehaviour can realistically only be verified by
    /// entering play mode and looking at it.
    /// </para>
    /// <para>
    /// Joint updates are applied in <c>LateUpdate</c> so that anything moving
    /// joint targets during <c>Update</c> -- an XR interactor, a slider, a
    /// network message -- has already run for this frame.
    /// </para>
    /// </remarks>
    [DisallowMultipleComponent]
    public sealed class RobotTwinController : MonoBehaviour
    {
        [Header("Model")]
        [Tooltip("Path to a .urdf file, absolute or relative to the project folder.")]
        [SerializeField] private string urdfPath = "";

        [Tooltip("Optional: load from this text asset instead of a file path.")]
        [SerializeField] private TextAsset urdfAsset;

        [Header("Appearance")]
        [SerializeField] private Material linkMaterial;

        [Header("Behaviour")]
        [Tooltip("Clamp joint targets to the limits declared in the URDF.")]
        [SerializeField] private bool clampToLimits = true;

        [Tooltip("Degrees per second of joint motion toward the target. 0 = instant.")]
        [SerializeField] private float maxJointSpeedDeg = 180f;

        private RobotModel _model;
        private RobotBuilder.BuiltRobot _built;

        private readonly Dictionary<string, double> _target = new Dictionary<string, double>();
        private readonly Dictionary<string, double> _current = new Dictionary<string, double>();

        /// <summary>Raised once the robot has been loaded and built.</summary>
        public event Action<RobotModel> RobotLoaded;

        /// <summary>The loaded model, or null before <see cref="LoadRobot"/> succeeds.</summary>
        public RobotModel Model => _model;

        /// <summary>Names of the joints that can be driven.</summary>
        public IReadOnlyList<UrdfJoint> ActuatedJoints
            => _model != null ? _model.ActuatedJoints : Array.Empty<UrdfJoint>();

        private void Start()
        {
            if (urdfAsset != null || !string.IsNullOrWhiteSpace(urdfPath))
            {
                LoadRobot();
            }
        }

        /// <summary>
        /// Parses the URDF and builds the scene hierarchy. Safe to call again
        /// to reload; the previous robot is destroyed first.
        /// </summary>
        public void LoadRobot()
        {
            try
            {
                var xml = urdfAsset != null
                    ? urdfAsset.text
                    : File.ReadAllText(urdfPath);

                _model = UrdfParser.Parse(xml);
            }
            catch (UrdfParseException ex)
            {
                // A parse failure is a content error, not a crash: report it
                // and leave the scene empty rather than throwing out of Start
                // and disabling the component.
                Debug.LogError($"[RobotTwin] URDF could not be loaded: {ex.Message}", this);
                return;
            }
            catch (IOException ex)
            {
                Debug.LogError($"[RobotTwin] Could not read URDF file: {ex.Message}", this);
                return;
            }

            if (_built != null && _built.Root != null)
            {
                Destroy(_built.Root);
            }

            _built = RobotBuilder.Build(_model, transform, linkMaterial);

            _target.Clear();
            _current.Clear();
            foreach (var joint in _model.ActuatedJoints)
            {
                _target[joint.Name] = 0.0;
                _current[joint.Name] = 0.0;
            }

            Debug.Log(
                $"[RobotTwin] Loaded '{_model.Name}': {_model.Links.Count} links, "
                + $"{_model.ActuatedJoints.Count} actuated joints.", this);

            RobotLoaded?.Invoke(_model);
        }

        /// <summary>Sets the target value for one joint, in radians or metres.</summary>
        public void SetJointTarget(string jointName, double value)
        {
            if (_model == null) return;
            if (!_target.ContainsKey(jointName)) return;

            _target[jointName] = clampToLimits
                ? _model.GetJoint(jointName).ClampToLimits(value)
                : value;
        }

        /// <summary>Sets a joint from a normalised 0..1 slider position.</summary>
        public void SetJointNormalized(string jointName, float t)
        {
            if (_model == null || !_target.ContainsKey(jointName)) return;

            var joint = _model.GetJoint(jointName);
            if (!joint.LowerLimit.HasValue || !joint.UpperLimit.HasValue)
            {
                // Continuous joints have no range to normalise against, so map
                // the slider onto a full revolution instead.
                SetJointTarget(jointName, (t - 0.5) * 2.0 * Math.PI);
                return;
            }

            var lo = joint.LowerLimit.Value;
            var hi = joint.UpperLimit.Value;
            SetJointTarget(jointName, lo + (hi - lo) * Mathf.Clamp01(t));
        }

        /// <summary>Current value of a joint.</summary>
        public double GetJointValue(string jointName)
            => _current.TryGetValue(jointName, out var v) ? v : 0.0;

        /// <summary>Moves every joint to the midpoint of its limits.</summary>
        public void GoToMidRange()
        {
            if (_model == null) return;
            foreach (var kv in _model.MidRangeConfiguration().ToDictionary())
            {
                SetJointTarget(kv.Key, kv.Value);
            }
        }

        private void LateUpdate()
        {
            if (_model == null || _built == null) return;

            StepTowardTargets(Time.deltaTime);
            ApplyToHierarchy();
        }

        /// <summary>
        /// Moves current joint values toward their targets at a bounded rate.
        /// </summary>
        /// <remarks>
        /// Rate limiting is not cosmetic. A VR user dragging a handle can jump
        /// a joint target by a large angle in one frame, and snapping the robot
        /// there both looks wrong and makes the twin a poor guide to what the
        /// real arm would do.
        /// </remarks>
        private void StepTowardTargets(float dt)
        {
            if (maxJointSpeedDeg <= 0f)
            {
                foreach (var joint in _model.ActuatedJoints)
                {
                    _current[joint.Name] = _target[joint.Name];
                }
                return;
            }

            var maxStep = maxJointSpeedDeg * Mathf.Deg2Rad * dt;

            foreach (var joint in _model.ActuatedJoints)
            {
                var cur = _current[joint.Name];
                var tgt = _target[joint.Name];
                var delta = tgt - cur;

                if (Math.Abs(delta) <= maxStep)
                {
                    _current[joint.Name] = tgt;
                }
                else
                {
                    _current[joint.Name] = cur + Math.Sign(delta) * maxStep;
                }
            }
        }

        /// <summary>
        /// Writes each joint's motion to its link's local transform.
        /// </summary>
        /// <remarks>
        /// Only the joint's own transform is written, not the accumulated world
        /// pose: Unity's transform hierarchy already composes parents down the
        /// chain, so computing full FK here and assigning world poses would
        /// apply every parent transform twice.
        /// </remarks>
        private void ApplyToHierarchy()
        {
            foreach (var joint in _model.Joints)
            {
                if (!_built.LinkTransforms.TryGetValue(joint.ChildLink, out var t)) continue;

                var value = joint.IsActuated ? _current[joint.Name] : 0.0;
                CoordinateConvert.ApplyLocal(t, joint.TransformAt(value));
            }
        }
    }
}
