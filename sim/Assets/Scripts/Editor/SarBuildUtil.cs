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
    // 선택 기능(Mixamo 사람 등)용 난수: Rng와 따로 두어 켜고 꺼도 같은 시드의 도시 배치가 바뀌지 않게
    public static System.Random ExtraRng = new System.Random(1);

    public const string AssetDir = "Assets/SARAssets";   // tools/fetch_unity_assets.py 로 받은 실사 텍스처

    static readonly Dictionary<Vector3Int, Mesh> CubeCache = new Dictionary<Vector3Int, Mesh>();
    static readonly Dictionary<Vector2Int, Mesh> SphereCache = new Dictionary<Vector2Int, Mesh>();

    public static void Begin(int seed)
    {
        Rng = new System.Random(seed);
        ExtraRng = new System.Random(seed * 31 + 7);
        MatCache.Clear();
        CubeCache.Clear();
        SphereCache.Clear();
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

    public static bool HasPbr(string folder) => System.IO.File.Exists($"{AssetDir}/Textures/{folder}/albedo.jpg");

    /// <summary>
    /// 실사 PBR 재질 (Poly Haven 텍스처). metersPerTile: 텍스처 한 장이 덮는 실제 크기(m).
    /// 텍스처가 없으면 tint 색의 단색 재질.
    /// </summary>
    public static Material Pbr(string name, string folder, Color tint, float metersPerTile, float smoothScale = 1f, float normalScale = 1f)
    {
        if (!HasPbr(folder)) return Mat(name, tint);
        string dir = $"{AssetDir}/Textures/{folder}";
        SetImporter($"{dir}/normal.jpg", ti => { ti.textureType = TextureImporterType.NormalMap; });
        SetImporter($"{dir}/ms.png", ti => { ti.sRGBTexture = false; });

        var m = GetOrCreate(name, "Universal Render Pipeline/Lit");
        m.SetTexture("_BaseMap", AssetDatabase.LoadAssetAtPath<Texture2D>($"{dir}/albedo.jpg"));
        m.SetColor("_BaseColor", tint);
        m.SetTexture("_BumpMap", AssetDatabase.LoadAssetAtPath<Texture2D>($"{dir}/normal.jpg"));
        m.SetFloat("_BumpScale", normalScale);
        m.EnableKeyword("_NORMALMAP");
        m.SetTexture("_MetallicGlossMap", AssetDatabase.LoadAssetAtPath<Texture2D>($"{dir}/ms.png"));
        m.EnableKeyword("_METALLICSPECGLOSSMAP");
        m.SetFloat("_Metallic", 0f);
        m.SetFloat("_Smoothness", smoothScale);
        m.SetTextureScale("_BaseMap", Vector2.one / metersPerTile);   // 메시 UV가 미터 단위
        m.enableInstancing = true;
        EditorUtility.SetDirty(m);
        return m;
    }

    /// <summary>기존 재질(무늬 텍스처 등)에 실사 텍스처 폴더의 노멀 맵만 더한다.</summary>
    public static void AddNormal(Material m, string folder, float scale)
    {
        string path = $"{AssetDir}/Textures/{folder}/normal.jpg";
        SetImporter(path, ti => { ti.textureType = TextureImporterType.NormalMap; });
        m.SetTexture("_BumpMap", AssetDatabase.LoadAssetAtPath<Texture2D>(path));
        m.SetFloat("_BumpScale", scale);
        m.EnableKeyword("_NORMALMAP");
        EditorUtility.SetDirty(m);
    }

    static void SetImporter(string path, System.Action<TextureImporter> apply)
    {
        var ti = AssetImporter.GetAtPath(path) as TextureImporter;
        if (ti == null) return;
        var before = EditorJsonUtility.ToJson(ti);
        apply(ti);
        if (EditorJsonUtility.ToJson(ti) != before) ti.SaveAndReimport();
    }

    /// <summary>단위 상자 메시. UV가 실제 크기(m) 단위라 텍스처가 늘어나지 않는다. 0.1 m 단위로 공유.</summary>
    public static Mesh UVCube(Vector3 size)
    {
        var key = new Vector3Int(Mathf.RoundToInt(size.x * 10), Mathf.RoundToInt(size.y * 10), Mathf.RoundToInt(size.z * 10));
        if (CubeCache.TryGetValue(key, out var mesh) && mesh != null) return mesh;
        Vector3 s = new Vector3(key.x, key.y, key.z) / 10f;

        var v = new List<Vector3>(); var n = new List<Vector3>(); var uv = new List<Vector2>(); var tri = new List<int>();
        void Face(Vector3 normal, Vector3 u, Vector3 w, float su, float sw)
        {
            int b = v.Count;
            Vector3 c = normal * 0.5f;
            v.Add(c - u * 0.5f - w * 0.5f); v.Add(c + u * 0.5f - w * 0.5f); v.Add(c + u * 0.5f + w * 0.5f); v.Add(c - u * 0.5f + w * 0.5f);
            uv.Add(new Vector2(0, 0)); uv.Add(new Vector2(su, 0)); uv.Add(new Vector2(su, sw)); uv.Add(new Vector2(0, sw));
            for (int i = 0; i < 4; i++) n.Add(normal);
            tri.Add(b); tri.Add(b + 2); tri.Add(b + 1); tri.Add(b); tri.Add(b + 3); tri.Add(b + 2);
        }
        Face(Vector3.forward, Vector3.left, Vector3.up, s.x, s.y);
        Face(Vector3.back, Vector3.right, Vector3.up, s.x, s.y);
        Face(Vector3.right, Vector3.forward, Vector3.up, s.z, s.y);
        Face(Vector3.left, Vector3.back, Vector3.up, s.z, s.y);
        Face(Vector3.up, Vector3.right, Vector3.forward, s.x, s.z);
        Face(Vector3.down, Vector3.left, Vector3.forward, s.x, s.z);

        mesh = new Mesh { name = $"UVCube_{s.x}x{s.y}x{s.z}" };
        mesh.SetVertices(v); mesh.SetNormals(n); mesh.SetUVs(0, uv); mesh.SetTriangles(tri, 0);
        mesh.RecalculateTangents();
        mesh.RecalculateBounds();
        CubeCache[key] = mesh;
        return mesh;
    }

    /// <summary>구 메시 (UV를 둘레 길이(m)로 늘림) — 잔해 더미 언덕용.</summary>
    public static Mesh UVSphere(float radius, float height)
    {
        var key = new Vector2Int(Mathf.RoundToInt(radius * 2), Mathf.RoundToInt(height * 2));
        if (SphereCache.TryGetValue(key, out var mesh) && mesh != null) return mesh;
        var tmp = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        var src = tmp.GetComponent<MeshFilter>().sharedMesh;
        mesh = Object.Instantiate(src);
        Object.DestroyImmediate(tmp);
        var uvs = mesh.uv;
        for (int i = 0; i < uvs.Length; i++) uvs[i] = new Vector2(uvs[i].x * 2 * Mathf.PI * radius, uvs[i].y * Mathf.PI * Mathf.Max(radius, height) * 0.5f);
        mesh.uv = uvs;
        mesh.name = $"UVMound_{key.x}_{key.y}";
        mesh.RecalculateTangents();
        SphereCache[key] = mesh;
        return mesh;
    }

    /// <summary>절차적으로 만든 무늬 텍스처 재질 (meters: 무늬 한 장이 덮는 크기).</summary>
    public static Material PatternMat(string name, Texture2D tex, float meters, float smooth)
    {
        var m = GetOrCreate(name, "Universal Render Pipeline/Lit");
        m.SetTexture("_BaseMap", tex);
        m.SetColor("_BaseColor", Color.white);
        m.SetFloat("_Smoothness", smooth);
        m.SetFloat("_Metallic", 0f);
        m.SetTextureScale("_BaseMap", Vector2.one / meters);
        EditorUtility.SetDirty(m);
        return m;
    }

    static Texture2D SaveTex(string name, int w, int h, System.Func<int, int, Color> f)
    {
        string path = $"{GenDir}/Textures/{name}.asset";
        var old = AssetDatabase.LoadAssetAtPath<Texture2D>(path);
        if (old != null) return old;
        var tex = new Texture2D(w, h, TextureFormat.RGBA32, true) { wrapMode = TextureWrapMode.Repeat };
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) tex.SetPixel(x, y, f(x, y));
        tex.Apply();
        AssetDatabase.CreateAsset(tex, path);
        return tex;
    }

    /// <summary>노랑·검정 사선 경고 줄무늬.</summary>
    public static Texture2D HazardTexture() => SaveTex("Hazard", 64, 64, (x, y) =>
        ((x + y) / 16) % 2 == 0 ? new Color(0.9f, 0.7f, 0.05f) : new Color(0.06f, 0.06f, 0.06f));

    /// <summary>고무 궤도 돌기 무늬.</summary>
    public static Texture2D TrackTexture() => SaveTex("TrackRubber", 64, 64, (x, y) =>
    {
        float lug = (x % 16) < 6 ? 0.13f : 0.06f;
        float n = Mathf.PerlinNoise(x * 0.3f, y * 0.3f) * 0.03f;
        return new Color(lug + n, lug + n, lug + n);
    });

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
        g.GetComponent<MeshFilter>().sharedMesh = UVCube(size);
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
