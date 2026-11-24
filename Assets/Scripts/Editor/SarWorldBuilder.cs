// 메뉴 SAR > Build World : 수색 시뮬레이션 월드를 코드로 생성해 Assets/Scenes/SARWorld.unity 로 저장한다.
//
//   배경  : 400 x 400 m 언덕 지형(풀/흙/바위), 숲(침엽수·활엽수), 덤불, 바위, 하늘, 안개
//   사람  : 다양한 자세(서 있음/손 흔듦/앉음/쓰러짐/웅크림)와 옷·피부색의 조난자
//   로봇  : 카메라 짐벌을 단 쿼드콥터 드론 (DroneController + FrameStreamer)
//
// 생성물은 Assets/SARGenerated/ 아래에 저장된다. 다시 실행하면 같은 시드로 새로 만든다.

using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

public static class SarWorldBuilder
{
    const string GenDir = "Assets/SARGenerated";
    const string ScenePath = "Assets/Scenes/SARWorld.unity";

    const float TerrainSize = 400f;
    const float TerrainHeight = 60f;
    const int Seed = 1234;
    const int PeopleCount = 30;

    static readonly Dictionary<string, Material> MatCache = new Dictionary<string, Material>();
    static System.Random _rng;

    [MenuItem("SAR/Build World")]
    public static void Build()
    {
        _rng = new System.Random(Seed);
        MatCache.Clear();
        EnsureFolder(GenDir);
        EnsureFolder(GenDir + "/Materials");
        EnsureFolder(GenDir + "/Meshes");
        EnsureFolder(GenDir + "/Prefabs");
        EnsureFolder(GenDir + "/Terrain");

        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

        try
        {
            EditorUtility.DisplayProgressBar("SAR", "환경(하늘·조명)", 0.05f);
            SetupEnvironment();

            EditorUtility.DisplayProgressBar("SAR", "지형", 0.15f);
            var terrain = BuildTerrain();

            EditorUtility.DisplayProgressBar("SAR", "숲·바위", 0.4f);
            var obstacles = BuildVegetation(terrain);

            EditorUtility.DisplayProgressBar("SAR", "사람", 0.75f);
            BuildPeople(terrain, obstacles);

            EditorUtility.DisplayProgressBar("SAR", "드론", 0.9f);
            BuildDrone(terrain);
        }
        finally
        {
            EditorUtility.ClearProgressBar();
        }

        EnsureFolder("Assets/Scenes");
        EditorSceneManager.SaveScene(scene, ScenePath);
        EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
        AssetDatabase.SaveAssets();
        Debug.Log($"[SAR] 월드 생성 완료: {ScenePath}");
    }

    // ───────────────────────── 환경 ─────────────────────────
    static void SetupEnvironment()
    {
        var sky = new Material(Shader.Find("Skybox/Procedural"));
        sky.SetFloat("_SunSize", 0.04f);
        sky.SetFloat("_AtmosphereThickness", 1.0f);
        sky.SetColor("_SkyTint", new Color(0.5f, 0.55f, 0.6f));
        sky.SetFloat("_Exposure", 1.2f);
        AssetDatabase.CreateAsset(sky, GenDir + "/Materials/Sky.mat");
        RenderSettings.skybox = sky;

        var sunGo = new GameObject("Sun");
        var sun = sunGo.AddComponent<Light>();
        sun.type = LightType.Directional;
        sun.intensity = 1.3f;
        sun.color = new Color(1f, 0.96f, 0.88f);
        sun.shadows = LightShadows.Soft;
        sunGo.transform.rotation = Quaternion.Euler(50f, -30f, 0f);
        RenderSettings.sun = sun;

        RenderSettings.ambientMode = AmbientMode.Trilight;
        RenderSettings.ambientSkyColor = new Color(0.55f, 0.62f, 0.72f);
        RenderSettings.ambientEquatorColor = new Color(0.45f, 0.48f, 0.45f);
        RenderSettings.ambientGroundColor = new Color(0.22f, 0.22f, 0.18f);

        RenderSettings.fog = true;
        RenderSettings.fogMode = FogMode.Exponential;
        RenderSettings.fogDensity = 0.0035f;
        RenderSettings.fogColor = new Color(0.7f, 0.74f, 0.78f);
    }

    // ───────────────────────── 지형 ─────────────────────────
    static float Fbm(float x, float z, float baseFreq, int octaves, float ox, float oz)
    {
        float n = 0, amp = 1, freq = baseFreq, sum = 0;
        for (int i = 0; i < octaves; i++)
        {
            n += amp * Mathf.PerlinNoise(x * freq + ox, z * freq + oz);
            sum += amp;
            amp *= 0.5f;
            freq *= 2f;
        }
        return n / sum;
    }

    static Terrain BuildTerrain()
    {
        const int res = 513;
        var td = new TerrainData { heightmapResolution = res };
        td.size = new Vector3(TerrainSize, TerrainHeight, TerrainSize);

        var h = new float[res, res];
        for (int y = 0; y < res; y++)
        for (int x = 0; x < res; x++)
        {
            float wx = x / (float)(res - 1) * TerrainSize;
            float wz = y / (float)(res - 1) * TerrainSize;
            float hills = Fbm(wx, wz, 1f / 140f, 5, 37.1f, 91.7f);
            float ridges = 1f - Mathf.Abs(Fbm(wx, wz, 1f / 90f, 3, 11.3f, 5.9f) * 2f - 1f);
            float dist = new Vector2(wx - TerrainSize / 2, wz - TerrainSize / 2).magnitude / (TerrainSize / 2);
            float edge = Mathf.SmoothStep(0.55f, 1.0f, dist);  // 가장자리는 높게 (계곡 느낌)
            float v = hills * 0.45f + ridges * 0.15f * hills + edge * 0.35f;
            h[y, x] = Mathf.Clamp01(v);
        }
        td.SetHeights(0, 0, h);

        // 레이어: 풀, 마른 풀/흙, 바위
        var grass = MakeLayer("Grass", new Color(0.30f, 0.38f, 0.18f), new Color(0.22f, 0.30f, 0.12f), 6f);
        var dirt = MakeLayer("Dirt", new Color(0.45f, 0.38f, 0.26f), new Color(0.35f, 0.29f, 0.20f), 5f);
        var rock = MakeLayer("Rock", new Color(0.46f, 0.45f, 0.43f), new Color(0.33f, 0.32f, 0.31f), 8f);
        td.terrainLayers = new[] { grass, dirt, rock };

        int ares = 512;
        td.alphamapResolution = ares;
        var a = new float[ares, ares, 3];
        for (int y = 0; y < ares; y++)
        for (int x = 0; x < ares; x++)
        {
            float nx = x / (float)(ares - 1), nz = y / (float)(ares - 1);
            float steep = td.GetSteepness(nx, nz);
            float rockW = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(22f, 35f, steep));
            float patch = Fbm(nx * TerrainSize, nz * TerrainSize, 1f / 25f, 3, 3.3f, 7.7f);
            float dirtW = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(0.52f, 0.65f, patch)) * (1f - rockW);
            float grassW = Mathf.Max(0f, 1f - rockW - dirtW);
            a[y, x, 0] = grassW;
            a[y, x, 1] = dirtW;
            a[y, x, 2] = rockW;
        }
        td.SetAlphamaps(0, 0, a);

        AssetDatabase.CreateAsset(td, GenDir + "/Terrain/TerrainData.asset");

        var go = Terrain.CreateTerrainGameObject(td);
        go.name = "Terrain";
        go.transform.position = new Vector3(-TerrainSize / 2, 0, -TerrainSize / 2);
        var terrain = go.GetComponent<Terrain>();
        var terrainMat = new Material(Shader.Find("Universal Render Pipeline/Terrain/Lit"));
        AssetDatabase.CreateAsset(terrainMat, GenDir + "/Materials/Terrain.mat");
        terrain.materialTemplate = terrainMat;
        terrain.basemapDistance = 400f;
        return terrain;
    }

    static TerrainLayer MakeLayer(string name, Color c1, Color c2, float tile)
    {
        const int s = 256;
        var tex = new Texture2D(s, s, TextureFormat.RGBA32, true);
        float ox = (float)_rng.NextDouble() * 100f;
        for (int y = 0; y < s; y++)
        for (int x = 0; x < s; x++)
        {
            // 타일링되도록 원형 좌표에서 노이즈 샘플
            float u = x / (float)s * Mathf.PI * 2, v = y / (float)s * Mathf.PI * 2;
            float n = Mathf.PerlinNoise(Mathf.Cos(u) * 3 + ox, Mathf.Sin(u) * 3 + Mathf.Cos(v) * 3) * 0.6f
                    + Mathf.PerlinNoise(Mathf.Sin(v) * 8 + ox, Mathf.Cos(u) * 8 + 50) * 0.4f;
            float grain = (float)_rng.NextDouble() * 0.12f;
            tex.SetPixel(x, y, Color.Lerp(c2, c1, Mathf.Clamp01(n + grain - 0.06f)));
        }
        tex.Apply();
        AssetDatabase.CreateAsset(tex, $"{GenDir}/Terrain/{name}.asset");

        var layer = new TerrainLayer { diffuseTexture = tex, tileSize = new Vector2(tile, tile) };
        AssetDatabase.CreateAsset(layer, $"{GenDir}/Terrain/{name}.terrainlayer");
        return layer;
    }

    static Vector3 OnGround(Terrain t, float x, float z)
    {
        var p = new Vector3(x, 0, z);
        p.y = t.SampleHeight(p) + t.transform.position.y;
        return p;
    }

    static float Slope(Terrain t, float x, float z)
    {
        var td = t.terrainData;
        var lp = new Vector3(x, 0, z) - t.transform.position;
        return td.GetSteepness(lp.x / td.size.x, lp.z / td.size.z);
    }

    // ───────────────────────── 재질·메시 ─────────────────────────
    static Material Mat(string name, Color color, float smooth = 0.15f)
    {
        if (MatCache.TryGetValue(name, out var m)) return m;
        string path = $"{GenDir}/Materials/{name}.mat";
        m = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (m == null)
        {
            m = new Material(Shader.Find("Universal Render Pipeline/Lit"));
            AssetDatabase.CreateAsset(m, path);
        }
        m.SetColor("_BaseColor", color);
        m.SetFloat("_Smoothness", smooth);
        m.enableInstancing = true;
        EditorUtility.SetDirty(m);
        MatCache[name] = m;
        return m;
    }

    static Mesh ConeMesh()
    {
        string path = GenDir + "/Meshes/Cone.asset";
        var existing = AssetDatabase.LoadAssetAtPath<Mesh>(path);
        if (existing != null) return existing;

        const int seg = 10;
        var verts = new List<Vector3>();
        var tris = new List<int>();
        for (int i = 0; i < seg; i++)
        {
            float a0 = i / (float)seg * Mathf.PI * 2, a1 = (i + 1) / (float)seg * Mathf.PI * 2;
            var p0 = new Vector3(Mathf.Cos(a0), 0, Mathf.Sin(a0));
            var p1 = new Vector3(Mathf.Cos(a1), 0, Mathf.Sin(a1));
            int b = verts.Count;
            verts.Add(p0); verts.Add(Vector3.up); verts.Add(p1);       // 옆면
            tris.Add(b); tris.Add(b + 1); tris.Add(b + 2);
            b = verts.Count;
            verts.Add(p0); verts.Add(p1); verts.Add(Vector3.zero);     // 바닥
            tris.Add(b); tris.Add(b + 1); tris.Add(b + 2);
        }
        var mesh = new Mesh { name = "Cone" };
        mesh.SetVertices(verts);
        mesh.SetTriangles(tris, 0);
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        AssetDatabase.CreateAsset(mesh, path);
        return mesh;
    }

    static Mesh RockMesh(int variant)
    {
        string path = $"{GenDir}/Meshes/Rock{variant}.asset";
        var existing = AssetDatabase.LoadAssetAtPath<Mesh>(path);
        if (existing != null) return existing;

        var tmp = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        var src = tmp.GetComponent<MeshFilter>().sharedMesh;
        var verts = src.vertices;
        float o = variant * 17.3f;
        for (int i = 0; i < verts.Length; i++)
        {
            var v = verts[i];
            float n = Mathf.PerlinNoise(v.x * 2.5f + o, v.y * 2.5f + v.z * 1.7f + o) - 0.5f;
            verts[i] = v * (1f + n * 0.7f);
            verts[i].y *= 0.6f;
        }
        var mesh = new Mesh { name = $"Rock{variant}", vertices = verts, triangles = src.triangles };
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        Object.DestroyImmediate(tmp);
        AssetDatabase.CreateAsset(mesh, path);
        return mesh;
    }

    static GameObject Part(PrimitiveType type, Transform parent, Vector3 pos, Vector3 scale, Material m, string name)
    {
        var g = GameObject.CreatePrimitive(type);
        g.name = name;
        Object.DestroyImmediate(g.GetComponent<Collider>());
        g.transform.SetParent(parent, false);
        g.transform.localPosition = pos;
        g.transform.localScale = scale;
        g.GetComponent<Renderer>().sharedMaterial = m;
        return g;
    }

    static GameObject MeshPart(Mesh mesh, Transform parent, Vector3 pos, Vector3 scale, Material m, string name)
    {
        var g = new GameObject(name);
        g.transform.SetParent(parent, false);
        g.transform.localPosition = pos;
        g.transform.localScale = scale;
        g.AddComponent<MeshFilter>().sharedMesh = mesh;
        g.AddComponent<MeshRenderer>().sharedMaterial = m;
        return g;
    }

    // ───────────────────────── 숲·바위 ─────────────────────────
    static GameObject SavePrefab(GameObject go, string name)
    {
        var prefab = PrefabUtility.SaveAsPrefabAsset(go, $"{GenDir}/Prefabs/{name}.prefab");
        Object.DestroyImmediate(go);
        return prefab;
    }

    static List<GameObject> MakeVegetationPrefabs(out List<GameObject> rocks, out List<GameObject> bushes)
    {
        var bark = Mat("Bark", new Color(0.30f, 0.22f, 0.15f));
        var pineA = Mat("PineLeaves", new Color(0.13f, 0.25f, 0.13f));
        var pineB = Mat("PineLeavesDark", new Color(0.09f, 0.19f, 0.11f));
        var leafA = Mat("Leaves", new Color(0.24f, 0.38f, 0.14f));
        var leafB = Mat("LeavesYellow", new Color(0.38f, 0.42f, 0.16f));
        var rockMat = Mat("RockMat", new Color(0.42f, 0.41f, 0.39f), 0.05f);
        var bushMat = Mat("Bush", new Color(0.20f, 0.32f, 0.12f));
        var cone = ConeMesh();

        var trees = new List<GameObject>();
        for (int v = 0; v < 2; v++)
        {
            var root = new GameObject($"Pine{v}");
            Part(PrimitiveType.Cylinder, root.transform, new Vector3(0, 1.5f, 0), new Vector3(0.35f, 1.5f, 0.35f), bark, "Trunk");
            var lm = v == 0 ? pineA : pineB;
            MeshPart(cone, root.transform, new Vector3(0, 2.0f, 0), new Vector3(2.6f, 3.2f, 2.6f), lm, "Leaves0");
            MeshPart(cone, root.transform, new Vector3(0, 3.8f, 0), new Vector3(2.1f, 2.8f, 2.1f), lm, "Leaves1");
            MeshPart(cone, root.transform, new Vector3(0, 5.6f, 0), new Vector3(1.5f, 2.6f, 1.5f), lm, "Leaves2");
            trees.Add(SavePrefab(root, $"Pine{v}"));
        }
        for (int v = 0; v < 2; v++)
        {
            var root = new GameObject($"Broadleaf{v}");
            Part(PrimitiveType.Cylinder, root.transform, new Vector3(0, 1.6f, 0), new Vector3(0.4f, 1.6f, 0.4f), bark, "Trunk");
            var lm = v == 0 ? leafA : leafB;
            Part(PrimitiveType.Sphere, root.transform, new Vector3(0, 4.2f, 0), new Vector3(4.2f, 3.4f, 4.2f), lm, "Crown0");
            Part(PrimitiveType.Sphere, root.transform, new Vector3(1.1f, 3.6f, 0.6f), new Vector3(2.8f, 2.4f, 2.8f), lm, "Crown1");
            Part(PrimitiveType.Sphere, root.transform, new Vector3(-0.9f, 3.8f, -0.8f), new Vector3(2.6f, 2.2f, 2.6f), lm, "Crown2");
            trees.Add(SavePrefab(root, $"Broadleaf{v}"));
        }

        rocks = new List<GameObject>();
        for (int v = 0; v < 3; v++)
        {
            var root = new GameObject($"Rock{v}");
            MeshPart(RockMesh(v), root.transform, new Vector3(0, 0.2f, 0), Vector3.one, rockMat, "Mesh");
            rocks.Add(SavePrefab(root, $"Rock{v}"));
        }

        bushes = new List<GameObject>();
        {
            var root = new GameObject("Bush");
            Part(PrimitiveType.Sphere, root.transform, new Vector3(0, 0.35f, 0), new Vector3(1.6f, 0.9f, 1.4f), bushMat, "Ball0");
            Part(PrimitiveType.Sphere, root.transform, new Vector3(0.5f, 0.3f, 0.3f), new Vector3(1.1f, 0.7f, 1.0f), bushMat, "Ball1");
            bushes.Add(SavePrefab(root, "Bush"));
        }
        return trees;
    }

    static float Rand(float a, float b) => a + (float)_rng.NextDouble() * (b - a);

    static List<Vector3> BuildVegetation(Terrain t)
    {
        var trees = MakeVegetationPrefabs(out var rocks, out var bushes);
        var root = new GameObject("Vegetation").transform;
        var trunks = new List<Vector3>();
        float half = TerrainSize / 2 - 5f;

        void Place(GameObject prefab, Vector3 pos, float scale, string parentName)
        {
            var go = (GameObject)PrefabUtility.InstantiatePrefab(prefab, root);
            go.transform.position = pos;
            go.transform.rotation = Quaternion.Euler(0, Rand(0, 360), 0);
            go.transform.localScale = Vector3.one * scale;
            GameObjectUtility.SetStaticEditorFlags(go, StaticEditorFlags.BatchingStatic);
            foreach (Transform c in go.transform)
                GameObjectUtility.SetStaticEditorFlags(c.gameObject, StaticEditorFlags.BatchingStatic);
        }

        // 나무: 숲 밀도 노이즈가 높은 곳에 군락
        for (int i = 0; i < 9000; i++)
        {
            float x = Rand(-half, half), z = Rand(-half, half);
            float density = Fbm(x + 500, z + 500, 1f / 70f, 3, 0, 0);
            if (density < 0.5f || Rand(0, 1) > (density - 0.5f) * 3.5f) continue;
            if (Slope(t, x, z) > 32f) continue;
            var p = OnGround(t, x, z) - Vector3.up * 0.1f;
            bool pine = Fbm(x, z, 1f / 120f, 2, 77, 77) > 0.48f;
            var prefab = trees[(pine ? 0 : 2) + _rng.Next(2)];
            Place(prefab, p, Rand(0.8f, 1.5f), "Tree");
            trunks.Add(p);
        }

        // 바위
        for (int i = 0; i < 250; i++)
        {
            float x = Rand(-half, half), z = Rand(-half, half);
            var p = OnGround(t, x, z) - Vector3.up * 0.2f;
            float s = Slope(t, x, z) > 20f ? Rand(1.5f, 4f) : Rand(0.5f, 2f);
            Place(rocks[_rng.Next(rocks.Count)], p, s, "Rock");
        }

        // 덤불
        for (int i = 0; i < 700; i++)
        {
            float x = Rand(-half, half), z = Rand(-half, half);
            if (Slope(t, x, z) > 30f) continue;
            Place(bushes[0], OnGround(t, x, z) - Vector3.up * 0.1f, Rand(0.6f, 1.6f), "Bush");
        }

        Debug.Log($"[SAR] 나무 {trunks.Count}그루");
        return trunks;
    }

    // ───────────────────────── 사람 ─────────────────────────
    enum PoseKind { Standing, Waving, Sitting, LyingBack, LyingFront, Curled }

    static readonly Color[] SkinTones =
    {
        new Color(0.96f, 0.80f, 0.69f), new Color(0.87f, 0.67f, 0.52f), new Color(0.76f, 0.57f, 0.42f),
        new Color(0.55f, 0.38f, 0.26f), new Color(0.36f, 0.24f, 0.16f),
    };
    static readonly Color[] JacketColors =
    {
        new Color(0.75f, 0.10f, 0.10f), new Color(0.95f, 0.45f, 0.05f), new Color(0.90f, 0.80f, 0.10f),
        new Color(0.10f, 0.25f, 0.60f), new Color(0.08f, 0.10f, 0.22f), new Color(0.22f, 0.32f, 0.16f),
        new Color(0.45f, 0.45f, 0.47f), new Color(0.08f, 0.08f, 0.08f), new Color(0.85f, 0.85f, 0.85f),
        new Color(0.45f, 0.15f, 0.50f), new Color(0.35f, 0.25f, 0.15f),
    };
    static readonly Color[] PantsColors =
    {
        new Color(0.15f, 0.22f, 0.40f), new Color(0.07f, 0.07f, 0.08f), new Color(0.55f, 0.48f, 0.33f),
        new Color(0.30f, 0.30f, 0.32f), new Color(0.18f, 0.22f, 0.14f),
    };
    static readonly Color[] HairColors =
    {
        new Color(0.05f, 0.04f, 0.03f), new Color(0.18f, 0.11f, 0.06f), new Color(0.35f, 0.22f, 0.10f),
        new Color(0.75f, 0.62f, 0.38f), new Color(0.6f, 0.6f, 0.6f),
    };

    static T Pick<T>(T[] arr) => arr[_rng.Next(arr.Length)];

    static Transform Joint(string name, Transform parent, Vector3 pos)
    {
        var j = new GameObject(name).transform;
        j.SetParent(parent, false);
        j.localPosition = pos;
        return j;
    }

    // 관절에서 아래(-y)로 뻗는 팔다리
    static void Limb(Transform joint, float len, float radius, Material m, string name)
    {
        Part(PrimitiveType.Capsule, joint, new Vector3(0, -len / 2, 0), new Vector3(radius * 2, len / 2, radius * 2), m, name);
    }

    static GameObject BuildPerson(int index, PoseKind pose)
    {
        int si = _rng.Next(SkinTones.Length), ji = _rng.Next(JacketColors.Length);
        int pi = _rng.Next(PantsColors.Length), hi = _rng.Next(HairColors.Length);
        var skin = Mat($"Skin{si}", SkinTones[si], 0.3f);
        var jacket = Mat($"Jacket{ji}", JacketColors[ji], 0.2f);
        var pants = Mat($"Pants{pi}", PantsColors[pi], 0.1f);
        var hair = Mat($"Hair{hi}", HairColors[hi], 0.25f);
        var shoe = Mat("Shoes", new Color(0.12f, 0.10f, 0.09f), 0.2f);
        bool shortSleeve = _rng.NextDouble() < 0.25;

        var root = new GameObject($"Person_{index:00}_{pose}");
        var body = Joint("Body", root.transform, Vector3.zero);

        // 골반·몸통
        var hips = Joint("Hips", body, new Vector3(0, 0.92f, 0));
        Part(PrimitiveType.Sphere, hips, Vector3.zero, new Vector3(0.34f, 0.22f, 0.22f), pants, "Pelvis");
        var spine = Joint("Spine", hips, new Vector3(0, 0.05f, 0));
        Part(PrimitiveType.Capsule, spine, new Vector3(0, 0.26f, 0), new Vector3(0.38f, 0.27f, 0.23f), jacket, "Torso");
        Part(PrimitiveType.Capsule, spine, new Vector3(0, 0.56f, 0), new Vector3(0.09f, 0.06f, 0.09f), skin, "Neck");
        var head = Joint("Head", spine, new Vector3(0, 0.6f, 0));
        Part(PrimitiveType.Sphere, head, new Vector3(0, 0.11f, 0), new Vector3(0.2f, 0.24f, 0.22f), skin, "Face");
        Part(PrimitiveType.Sphere, head, new Vector3(0, 0.15f, -0.015f), new Vector3(0.215f, 0.2f, 0.225f), hair, "Hair");

        // 팔 (오른쪽 = +x)
        var arms = new Transform[2];
        var elbows = new Transform[2];
        for (int s = 0; s < 2; s++)
        {
            float side = s == 0 ? 1f : -1f;
            var sh = Joint(s == 0 ? "ShoulderR" : "ShoulderL", spine, new Vector3(0.2f * side, 0.48f, 0));
            Limb(sh, 0.3f, 0.06f, jacket, "UpperArm");
            var el = Joint("Elbow", sh, new Vector3(0, -0.3f, 0));
            Limb(el, 0.27f, 0.048f, shortSleeve ? skin : jacket, "ForeArm");
            Part(PrimitiveType.Sphere, el, new Vector3(0, -0.31f, 0), new Vector3(0.08f, 0.1f, 0.06f), skin, "Hand");
            sh.localRotation = Quaternion.Euler(Rand(-6, 6), 0, (8f + Rand(-3, 4)) * side);
            arms[s] = sh;
            elbows[s] = el;
        }

        // 다리
        var thighs = new Transform[2];
        var knees = new Transform[2];
        for (int s = 0; s < 2; s++)
        {
            float side = s == 0 ? 1f : -1f;
            var hip = Joint(s == 0 ? "HipR" : "HipL", hips, new Vector3(0.1f * side, -0.02f, 0));
            Limb(hip, 0.45f, 0.085f, pants, "Thigh");
            var knee = Joint("Knee", hip, new Vector3(0, -0.45f, 0));
            Limb(knee, 0.43f, 0.062f, pants, "Shin");
            Part(PrimitiveType.Cube, knee, new Vector3(0, -0.43f, 0.05f), new Vector3(0.1f, 0.07f, 0.25f), shoe, "Foot");
            thighs[s] = hip;
            knees[s] = knee;
        }

        // 자세
        switch (pose)
        {
            case PoseKind.Standing:
                thighs[0].localRotation = Quaternion.Euler(Rand(-8, 8), 0, 2);
                thighs[1].localRotation = Quaternion.Euler(Rand(-8, 8), 0, -2);
                break;
            case PoseKind.Waving:
                arms[0].localRotation = Quaternion.Euler(0, 0, Rand(140, 170));
                elbows[0].localRotation = Quaternion.Euler(0, 0, Rand(10, 30));
                if (_rng.NextDouble() < 0.5)
                {
                    arms[1].localRotation = Quaternion.Euler(0, 0, -Rand(140, 170));
                    elbows[1].localRotation = Quaternion.Euler(0, 0, -Rand(10, 30));
                }
                break;
            case PoseKind.Sitting:
                hips.localPosition = new Vector3(0, 0.13f, 0);
                spine.localRotation = Quaternion.Euler(-Rand(5, 20), 0, 0);
                for (int s = 0; s < 2; s++)
                {
                    thighs[s].localRotation = Quaternion.Euler(-Rand(60, 90), (s == 0 ? 1 : -1) * Rand(5, 15), 0);
                    knees[s].localRotation = Quaternion.Euler(Rand(0, 60), 0, 0);
                    arms[s].localRotation = Quaternion.Euler(Rand(20, 40), 0, (s == 0 ? 1 : -1) * 15f);
                }
                break;
            case PoseKind.LyingBack:
            case PoseKind.LyingFront:
                for (int s = 0; s < 2; s++)
                {
                    float side = s == 0 ? 1f : -1f;
                    arms[s].localRotation = Quaternion.Euler(0, 0, side * Rand(10, 80));
                    thighs[s].localRotation = Quaternion.Euler(0, 0, side * Rand(3, 15));
                }
                body.localRotation = Quaternion.Euler(pose == PoseKind.LyingBack ? -90f : 90f, 0, 0);
                body.localPosition = new Vector3(0, 0.13f, 0);
                break;
            case PoseKind.Curled:
                for (int s = 0; s < 2; s++)
                {
                    thighs[s].localRotation = Quaternion.Euler(-Rand(50, 80), 0, 0);
                    knees[s].localRotation = Quaternion.Euler(Rand(70, 100), 0, 0);
                    arms[s].localRotation = Quaternion.Euler(-Rand(40, 70), 0, 0);
                    elbows[s].localRotation = Quaternion.Euler(-Rand(40, 80), 0, 0);
                }
                spine.localRotation = Quaternion.Euler(Rand(15, 30), 0, 0);
                body.localRotation = Quaternion.Euler(0, 0, 90f);
                body.localPosition = new Vector3(0.2f, 0.18f, 0);
                break;
        }

        // 키 다양화
        float height = Rand(0.92f, 1.08f);
        body.localScale = Vector3.one * height;
        return root;
    }

    static void BuildPeople(Terrain t, List<Vector3> trunks)
    {
        var root = new GameObject("People").transform;
        var poses = new[]
        {
            PoseKind.Standing, PoseKind.Standing, PoseKind.Waving, PoseKind.Sitting,
            PoseKind.LyingBack, PoseKind.LyingFront, PoseKind.Curled,
        };
        float half = TerrainSize / 2 - 30f;
        int placed = 0, attempts = 0;
        while (placed < PeopleCount && attempts++ < 5000)
        {
            float x = Rand(-half, half), z = Rand(-half, half);
            if (Slope(t, x, z) > 18f) continue;
            var p = OnGround(t, x, z);

            bool tooClose = false;
            foreach (var tr in trunks)
                if ((new Vector2(tr.x - p.x, tr.z - p.z)).sqrMagnitude < 1.5f * 1.5f) { tooClose = true; break; }
            if (tooClose) continue;

            var pose = poses[placed % poses.Length];
            var person = BuildPerson(placed, pose);
            person.transform.SetParent(root);
            person.transform.position = p - Vector3.up * 0.02f;
            person.transform.rotation = Quaternion.Euler(0, Rand(0, 360), 0);
            placed++;
        }
        Debug.Log($"[SAR] 사람 {placed}명 배치");
    }

    // ───────────────────────── 드론 ─────────────────────────
    static void BuildDrone(Terrain t)
    {
        var shell = Mat("DroneShell", new Color(0.85f, 0.86f, 0.88f), 0.6f);
        var dark = Mat("DroneDark", new Color(0.12f, 0.12f, 0.13f), 0.4f);
        var accent = Mat("DroneAccent", new Color(0.95f, 0.35f, 0.05f), 0.5f);
        var prop = Mat("DronePropeller", new Color(0.2f, 0.2f, 0.2f), 0.3f);

        var start = new Vector3(-150f, 0, -160f);
        start.y = t.SampleHeight(start) + 15f;

        var drone = new GameObject("Drone");
        drone.transform.position = start;
        var body = Joint("Body", drone.transform, Vector3.zero);

        Part(PrimitiveType.Cube, body, Vector3.zero, new Vector3(0.28f, 0.09f, 0.38f), shell, "Fuselage");
        Part(PrimitiveType.Cube, body, new Vector3(0, 0.055f, 0), new Vector3(0.2f, 0.03f, 0.26f), accent, "Top");
        for (int i = 0; i < 4; i++)
        {
            float ax = i % 2 == 0 ? 1f : -1f, az = i < 2 ? 1f : -1f;
            var dir = new Vector3(ax, 0, az).normalized;
            var arm = Part(PrimitiveType.Cube, body, dir * 0.25f, new Vector3(0.04f, 0.03f, 0.36f), dark, $"Arm{i}");
            arm.transform.localRotation = Quaternion.LookRotation(dir);
            var motorPos = dir * 0.42f;
            Part(PrimitiveType.Cylinder, body, motorPos + Vector3.up * 0.02f, new Vector3(0.06f, 0.03f, 0.06f), dark, $"Motor{i}");
            var rotor = Joint($"Rotor{i}", body, motorPos + Vector3.up * 0.06f);
            Part(PrimitiveType.Cube, rotor, Vector3.zero, new Vector3(0.36f, 0.005f, 0.035f), prop, "BladeA");
            Part(PrimitiveType.Cube, rotor, Vector3.zero, new Vector3(0.035f, 0.005f, 0.36f), prop, "BladeB");
            Part(PrimitiveType.Cube, body, dir * 0.42f + new Vector3(0, -0.08f, 0), new Vector3(0.02f, 0.12f, 0.02f), dark, $"Leg{i}");
        }

        // 카메라 짐벌 (몸체 기울기와 무관하게 안정)
        var gimbal = Joint("Gimbal", drone.transform, new Vector3(0, -0.08f, 0.15f));
        Part(PrimitiveType.Sphere, gimbal, Vector3.zero, new Vector3(0.08f, 0.08f, 0.08f), dark, "GimbalBall");
        var camGo = new GameObject("DroneCamera");
        camGo.transform.SetParent(gimbal, false);
        camGo.transform.localPosition = new Vector3(0, 0, 0.05f);
        var droneCam = camGo.AddComponent<Camera>();
        droneCam.fieldOfView = 60f;
        droneCam.nearClipPlane = 0.1f;
        droneCam.farClipPlane = 600f;
        droneCam.enabled = false;            // 화면 출력 X, FrameStreamer가 별도로 렌더링
        camGo.AddComponent<FrameStreamer>();

        var ctrl = drone.AddComponent<DroneController>();
        ctrl.gimbal = gimbal;
        ctrl.body = body;
        float h = TerrainSize / 2 - 30f;
        ctrl.areaMin = new Vector2(-h, -h);
        ctrl.areaMax = new Vector2(h, h);

        // 화면용 메인 카메라 (드론 추적)
        var mainGo = new GameObject("Main Camera") { tag = "MainCamera" };
        var mainCam = mainGo.AddComponent<Camera>();
        mainCam.farClipPlane = 1000f;
        mainGo.AddComponent<AudioListener>();
        var follow = mainGo.AddComponent<FollowCamera>();
        follow.target = drone.transform;
        follow.droneCamera = droneCam;
        mainGo.transform.position = start + new Vector3(0, 4, -9);
        mainGo.transform.LookAt(start);
    }

    static void EnsureFolder(string path)
    {
        if (AssetDatabase.IsValidFolder(path)) return;
        string parent = Path.GetDirectoryName(path).Replace('\\', '/');
        EnsureFolder(parent);
        AssetDatabase.CreateFolder(parent, Path.GetFileName(path));
    }
}
