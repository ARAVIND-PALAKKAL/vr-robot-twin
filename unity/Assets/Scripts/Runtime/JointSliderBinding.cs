using UnityEngine;
using UnityEngine.UI;

namespace RobotTwin.Unity
{
    /// <summary>
    /// Binds a UI slider to one joint, for desktop testing without a headset.
    /// </summary>
    /// <remarks>
    /// Having a non-VR control path matters more than it looks: it lets the
    /// kinematics and the scene hierarchy be checked in the editor without
    /// putting a headset on for every change, which is most of the iteration
    /// loop on a project like this.
    /// </remarks>
    public sealed class JointSliderBinding : MonoBehaviour
    {
        [SerializeField] private RobotTwinController robot;
        [SerializeField] private Slider slider;
        [SerializeField] private string jointName = "";
        [SerializeField] private Text label;

        private void Awake()
        {
            if (robot == null) robot = GetComponentInParent<RobotTwinController>();
            if (slider == null) slider = GetComponent<Slider>();

            if (slider != null)
            {
                slider.minValue = 0f;
                slider.maxValue = 1f;
                slider.onValueChanged.AddListener(OnSliderChanged);
            }
        }

        private void OnDestroy()
        {
            if (slider != null) slider.onValueChanged.RemoveListener(OnSliderChanged);
        }

        private void OnSliderChanged(float t)
        {
            if (robot == null || string.IsNullOrEmpty(jointName)) return;

            robot.SetJointNormalized(jointName, t);

            if (label != null)
            {
                label.text = $"{jointName}: {robot.GetJointValue(jointName) * Mathf.Rad2Deg:F1} deg";
            }
        }
    }
}
