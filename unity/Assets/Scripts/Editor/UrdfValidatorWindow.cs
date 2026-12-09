using System.IO;
using RobotTwin.Core.Kinematics;
using RobotTwin.Core.Urdf;
using UnityEditor;
using UnityEngine;

namespace RobotTwin.Editor
{
    /// <summary>
    /// Editor window that parses a URDF and reports its structure.
    /// </summary>
    /// <remarks>
    /// The same checks the command-line <c>urdfcheck</c> tool performs, but
    /// reachable from inside Unity. The point is to find out that a URDF is
    /// malformed before entering play mode: a parse error at runtime leaves an
    /// empty scene, which looks identical to a dozen other problems.
    /// </remarks>
    public sealed class UrdfValidatorWindow : EditorWindow
    {
        private TextAsset _asset;
        private string _path = "";
        private string _report = "";
        private bool _valid;
        private Vector2 _scroll;

        [MenuItem("Tools/RobotTwin/URDF Validator")]
        private static void Open()
            => GetWindow<UrdfValidatorWindow>("URDF Validator");

        private void OnGUI()
        {
            EditorGUILayout.LabelField("Source", EditorStyles.boldLabel);
            _asset = (TextAsset)EditorGUILayout.ObjectField(
                "Text asset", _asset, typeof(TextAsset), false);

            using (new EditorGUI.DisabledScope(_asset != null))
            {
                _path = EditorGUILayout.TextField("Or file path", _path);
            }

            EditorGUILayout.Space();

            if (GUILayout.Button("Validate"))
            {
                Validate();
            }

            if (string.IsNullOrEmpty(_report)) return;

            EditorGUILayout.Space();
            EditorGUILayout.HelpBox(
                _valid ? "URDF parsed successfully." : "URDF is invalid.",
                _valid ? MessageType.Info : MessageType.Error);

            _scroll = EditorGUILayout.BeginScrollView(_scroll);
            EditorGUILayout.TextArea(_report, GUILayout.ExpandHeight(true));
            EditorGUILayout.EndScrollView();
        }

        private void Validate()
        {
            string xml;
            try
            {
                xml = _asset != null ? _asset.text : File.ReadAllText(_path);
            }
            catch (IOException ex)
            {
                _valid = false;
                _report = $"Could not read the file:\n{ex.Message}";
                return;
            }

            try
            {
                var model = UrdfParser.Parse(xml);
                _valid = true;
                _report = Describe(model);
            }
            catch (UrdfParseException ex)
            {
                _valid = false;
                _report = ex.Message;
            }
        }

        private static string Describe(RobotModel model)
        {
            var sb = new System.Text.StringBuilder();
            sb.AppendLine($"robot      : {model.Name}");
            sb.AppendLine($"links      : {model.Links.Count}");
            sb.AppendLine($"joints     : {model.Joints.Count} "
                          + $"({model.ActuatedJoints.Count} actuated)");
            sb.AppendLine($"root link  : {model.RootLink.Name}");
            sb.AppendLine();
            sb.AppendLine("Link poses at the zero configuration (ROS frame):");

            var poses = ForwardKinematics.ComputeLinkPoses(
                model, model.ZeroConfiguration());

            foreach (var link in model.Links)
            {
                var t = poses[link.Name].Translation;
                sb.AppendLine($"  {link.Name,-22} "
                              + $"{t.X,9:F4} {t.Y,9:F4} {t.Z,9:F4}");
            }

            return sb.ToString();
        }
    }
}
