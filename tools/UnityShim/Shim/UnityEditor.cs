// Minimal stand-in for the slice of UnityEditor the editor window uses.

using System;
using UnityEngine;

namespace UnityEditor
{
    public enum MessageType { None, Info, Warning, Error }

    [AttributeUsage(AttributeTargets.Method)]
    public sealed class MenuItem : Attribute
    {
        public MenuItem(string itemName) { }
    }

    public static class EditorStyles
    {
        public static GUIStyle boldLabel { get; } = new GUIStyle();
    }

    public static class EditorGUI
    {
        public sealed class DisabledScope : IDisposable
        {
            public DisabledScope(bool disabled) { }
            public void Dispose() { }
        }
    }

    public static class EditorGUILayout
    {
        public static void LabelField(string label) { }
        public static void LabelField(string label, GUIStyle style) { }

        public static UnityEngine.Object ObjectField(
            string label, UnityEngine.Object obj, Type objType, bool allowSceneObjects)
            => obj;

        public static string TextField(string label, string text) => text;
        public static string TextArea(string text, params GUILayoutOption[] options) => text;

        public static void Space() { }
        public static void HelpBox(string message, MessageType type) { }

        public static UnityEngine.Vector2 BeginScrollView(UnityEngine.Vector2 pos)
            => pos;
        public static void EndScrollView() { }
    }

    public class EditorWindow : UnityEngine.MonoBehaviour
    {
        public string titleContent { get; set; }
        public static T GetWindow<T>(string title) where T : EditorWindow, new()
            => new T();
    }
}
