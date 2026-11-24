// 월드 생성 스크립트들이 같이 쓰는 도우미: 난수, 재질, 기본 도형 배치, 폴더.

using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

public static class SarBuildUtil
{
    public const string GenDir = "Assets/SARGenerated";

    static readonly Dictionary<string, Material> MatCache = new Dictionary<string, Material>();
    public static System.Random Rng = new System.Random(0);

    public static void Begin(int seed)
    {
        Rng = new System.Random(seed);
        MatCache.Clear();
        EnsureFolder(GenDir + "/Materials");
        EnsureFolder(GenDir + "/Textures");
    }

    // ── 난수 ──
    public static float Rand(float a, float b) => a + (float)Rng.NextDouble() * (b - a);
    public static bool Chance(float p) => Rng.NextDouble() < p;
    public static T Pick<T>(T[] arr) => arr[Rng.Next(arr.Length)];
    public static Quaternion RandRot(float maxTilt) =>
        Quaternion.Euler(Rand(-maxTilt, maxTilt), Rand(0, 360), Rand(-maxTilt, maxTilt));

    // ── 폴더 ──
    public static void EnsureFolder(string path)
    {
        if (AssetDatabase.IsValidFolder(path)) return;
        string parent = Path.GetDirectoryName(path).Replace('\\', '/');
        EnsureFolder(parent);
        AssetDatabase.CreateFolder(parent, Path.GetFileName(path));
    }

    // ── 재질 ──
    static Material GetOrCreate(string name, string shader)
    {
        if (MatCache.TryGetValue(name, out var m)) return m;
        string path = $"{GenDir}/Materials/{name}.mat";
        m = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (m == null || m.shader.name != shader)
        {
            if (m != null) AssetDatabase.DeleteAsset(path);
            m = new Material(Shader.Find(shader));
            AssetDatabase.CreateAsset(m, path);
        }
        MatCache[name] = m;
        return m;
    }

    public static Material Mat(string name, Color color, float smooth = 0.1f, float metallic = 0f)
    {
        var m = GetOrCreate(name, "Universal Render Pipeline/Lit");
        m.SetColor("_BaseColor", color);
        m.SetFloat("_Smoothness", smooth);
        m.SetFloat("_Metallic", metallic);
        m.enableInstancing = true;
        EditorUtility.SetDirty(m);
        return m;
    }

    public static Material Emissive(string name, Color baseColor, Color emission)
    {
        var m = Mat(name, baseColor, 0.6f);
        m.EnableKeyword("_EMISSION");
        m.SetColor("_EmissionColor", emission);
        m.globalIlluminationFlags = MaterialGlobalIlluminationFlags.RealtimeEmissive;
        EditorUtility.SetDirty(m);
        return m;
    }

    public static Material ParticleMat(string name, bool additive)
    {
        var m = GetOrCreate(name, "Universal Render Pipeline/Particles/Unlit");
        m.SetTexture("_BaseMap", SoftCircle());
        m.SetColor("_BaseColor", Color.white);
        m.SetFloat("_Surface", 1f);                 // Transparent
        m.SetFloat("_Blend", additive ? 2f : 0f);   // 2 = Additive, 0 = Alpha
        m.SetOverrideTag("RenderType", "Transparent");
        m.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
        m.SetFloat("_DstBlend", (float)(additive ? BlendMode.One : BlendMode.OneMinusSrcAlpha));
        m.SetFloat("_ZWrite", 0f);
        m.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
        m.renderQueue = (int)RenderQueue.Transparent;
        EditorUtility.SetDirty(m);
        return m;
    }

    static Texture2D _softCircle;
    public static Texture2D SoftCircle()
    {
        if (_softCircle != null) return _softCircle;
        string path = GenDir + "/Textures/SoftPuff.asset";
        _softCircle = AssetDatabase.LoadAssetAtPath<Texture2D>(path);
        if (_softCircle != null) return _softCircle;

        const int s = 128;
        var tex = new Texture2D(s, s, TextureFormat.RGBA32, true) { wrapMode = TextureWrapMode.Clamp };
        for (int y = 0; y < s; y++)
        for (int x = 0; x < s; x++)
        {
            float dx = (x + 0.5f) / s * 2 - 1, dy = (y + 0.5f) / s * 2 - 1;
            float r = Mathf.Sqrt(dx * dx + dy * dy);
            float a = Mathf.Clamp01(1f - r);
            a = a * a * (3 - 2 * a);
            a *= 0.65f + 0.35f * Mathf.PerlinNoise(x * 0.08f, y * 0.08f);
            tex.SetPixel(x, y, new Color(1, 1, 1, a));
        }
        tex.Apply();
        AssetDatabase.CreateAsset(tex, path);
        _softCircle = tex;
        return tex;
    }

    // ── 도형 ──
    public static GameObject Part(PrimitiveType type, Transform parent, Vector3 pos, Vector3 scale, Material m,
                                  string name, bool collider = false)
    {
        var g = GameObject.CreatePrimitive(type);
        g.name = name;
        if (!collider) Object.DestroyImmediate(g.GetComponent<Collider>());
        g.transform.SetParent(parent, false);
        g.transform.localPosition = pos;
        g.transform.localScale = scale;
        g.GetComponent<Renderer>().sharedMaterial = m;
        return g;
    }

    public static GameObject Box(Transform parent, Vector3 pos, Vector3 size, Material m, string name,
                                 bool collider = false, Quaternion? rot = null)
    {
        var g = Part(PrimitiveType.Cube, parent, pos, size, m, name, collider);
        if (rot.HasValue) g.transform.localRotation = rot.Value;
        return g;
    }

    public static Transform Joint(string name, Transform parent, Vector3 pos)
    {
        var j = new GameObject(name).transform;
        j.SetParent(parent, false);
        j.localPosition = pos;
        return j;
    }

    public static void MakeStatic(GameObject root)
    {
        foreach (var t in root.GetComponentsInChildren<Transform>(true))
            GameObjectUtility.SetStaticEditorFlags(t.gameObject, StaticEditorFlags.BatchingStatic);
    }
}
