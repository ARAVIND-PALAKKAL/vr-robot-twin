// Minimal stand-in for the slice of UnityEngine the project uses.
//
// Signatures were written to match Unity 2022.3's documented API. Where a
// method's behaviour matters to the scripts it is implemented; where only its
// existence and signature matter, the body is a stub. Nothing here runs at
// runtime -- the real UnityEngine replaces it inside the editor.

using System;
using System.Collections.Generic;

namespace UnityEngine
{
    public struct Vector3
    {
        public float x, y, z;

        public Vector3(float x, float y, float z) { this.x = x; this.y = y; this.z = z; }

        public static Vector3 zero => new Vector3(0, 0, 0);
        public static Vector3 one => new Vector3(1, 1, 1);

        public float sqrMagnitude => x * x + y * y + z * z;
        public float magnitude => (float)System.Math.Sqrt(sqrMagnitude);

        public Vector3 normalized
        {
            get
            {
                var m = magnitude;
                return m > 1e-9f ? new Vector3(x / m, y / m, z / m) : zero;
            }
        }

        public static float Dot(Vector3 a, Vector3 b) => a.x * b.x + a.y * b.y + a.z * b.z;

        public static Vector3 ProjectOnPlane(Vector3 v, Vector3 normal)
        {
            var n = normal.normalized;
            var d = Dot(v, n);
            return v - new Vector3(n.x * d, n.y * d, n.z * d);
        }

        public static float SignedAngle(Vector3 from, Vector3 to, Vector3 axis) => 0f;

        public static Vector3 operator -(Vector3 a, Vector3 b)
            => new Vector3(a.x - b.x, a.y - b.y, a.z - b.z);

        public static Vector3 operator +(Vector3 a, Vector3 b)
            => new Vector3(a.x + b.x, a.y + b.y, a.z + b.z);

        public override string ToString() => $"({x}, {y}, {z})";
    }

    public struct Vector2
    {
        public float x, y;
        public Vector2(float x, float y) { this.x = x; this.y = y; }
        public static Vector2 zero => new Vector2(0, 0);
    }

    public struct Quaternion
    {
        public float x, y, z, w;

        public Quaternion(float x, float y, float z, float w)
        { this.x = x; this.y = y; this.z = z; this.w = w; }

        public static Quaternion identity => new Quaternion(0, 0, 0, 1);

        public static Quaternion Euler(float x, float y, float z) => identity;

        public static Quaternion operator *(Quaternion a, Quaternion b) => identity;

        public override string ToString() => $"({x}, {y}, {z}, {w})";
    }

    public static class Mathf
    {
        public const float Deg2Rad = 0.0174532924f;
        public const float Rad2Deg = 57.29578f;

        public static float Clamp01(float v) => v < 0f ? 0f : (v > 1f ? 1f : v);
        public static float Clamp(float v, float lo, float hi) => v < lo ? lo : (v > hi ? hi : v);
    }

    public static class Time
    {
        public static float deltaTime => 0.016f;
    }

    public static class Debug
    {
        public static void Log(object message) { }
        public static void Log(object message, Object context) { }
        public static void LogWarning(object message) { }
        public static void LogWarning(object message, Object context) { }
        public static void LogError(object message) { }
        public static void LogError(object message, Object context) { }
    }

    public class Object
    {
        public string name { get; set; }
        public static void Destroy(Object o) { }
        public static void DestroyImmediate(Object o) { }
    }

    public sealed class Transform : Component
    {
        public Vector3 localPosition { get; set; }
        public Quaternion localRotation { get; set; }
        public Vector3 localScale { get; set; }
        public Vector3 position { get; set; }
        public Quaternion rotation { get; set; }

        public void SetParent(Transform parent) { }
        public void SetParent(Transform parent, bool worldPositionStays) { }

        public Vector3 InverseTransformPoint(Vector3 world) => world;
        public Vector3 TransformPoint(Vector3 local) => local;
    }

    public enum PrimitiveType { Sphere, Capsule, Cylinder, Cube, Plane, Quad }

    public class GameObject : Object
    {
        public GameObject() { }
        public GameObject(string n) { name = n; }

        public Transform transform { get; } = new Transform();

        public static GameObject CreatePrimitive(PrimitiveType type) => new GameObject();

        public T GetComponent<T>() where T : class => null;
        public T AddComponent<T>() where T : Component, new() => new T();
    }

    public class Component : Object
    {
        public Transform transform { get; } = new Transform();
        public GameObject gameObject { get; } = null;

        public T GetComponent<T>() where T : class => null;
        public T GetComponentInParent<T>() where T : class => null;
    }

    public class Behaviour : Component { }

    public class MonoBehaviour : Behaviour { }

    public class Material : Object { }

    public class Renderer : Component
    {
        public Material sharedMaterial { get; set; }
    }

    public class Collider : Component { }

    public class TextAsset : Object
    {
        public string text => "";
    }

    // --- attributes ---------------------------------------------------------

    [AttributeUsage(AttributeTargets.Field)]
    public sealed class SerializeField : Attribute { }

    [AttributeUsage(AttributeTargets.Field)]
    public sealed class HeaderAttribute : Attribute
    {
        public HeaderAttribute(string header) { }
    }

    [AttributeUsage(AttributeTargets.Field)]
    public sealed class TooltipAttribute : Attribute
    {
        public TooltipAttribute(string tooltip) { }
    }

    [AttributeUsage(AttributeTargets.Class)]
    public sealed class DisallowMultipleComponent : Attribute { }

    // --- layout helpers used by the editor window ---------------------------

    public sealed class GUILayoutOption { }

    public static class GUILayout
    {
        public static bool Button(string text) => false;
        public static GUILayoutOption ExpandHeight(bool expand) => new GUILayoutOption();
    }

    public class GUIStyle { }
}

namespace UnityEngine.Events
{
    public class UnityEvent<T>
    {
        public void AddListener(Action<T> call) { }
        public void RemoveListener(Action<T> call) { }
        public void Invoke(T arg) { }
    }
}

namespace UnityEngine.UI
{
    using UnityEngine.Events;

    public class Slider : UnityEngine.MonoBehaviour
    {
        public float minValue { get; set; }
        public float maxValue { get; set; }
        public float value { get; set; }
        public UnityEvent<float> onValueChanged { get; } = new UnityEvent<float>();
    }

    public class Text : UnityEngine.MonoBehaviour
    {
        public string text { get; set; }
    }
}
