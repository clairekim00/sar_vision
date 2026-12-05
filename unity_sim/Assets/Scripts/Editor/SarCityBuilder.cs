// 메뉴 SAR > Build Disaster City : 붕괴된 도시 재난 현장을 생성해 Assets/Scenes/SARCity.unity 로 저장한다.
//
//   도시   : 3 x 3 블록, 블록마다 건물 4채 (부서진 골조 / 완전히 무너진 잔해 더미)
//   현장   : 거리 잔해, 불탄 차량, 화재(불꽃·연기·조명), 큰 연기 기둥, 먼지 낀 흐린 하늘
//   조난자 : 잔해에 깔림 / 벽에 기대 앉음 / 쓰러짐 / 손 흔듦 등
//   로봇   : 궤도형 수색 로봇 (팬·틸트 카메라 헤드 + 탐조등), 거리를 따라 자동 순찰

using System.Collections.Generic;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using static SarBuildUtil;

public static class SarCityBuilder
{
    const string ScenePath = "Assets/Scenes/SARCity.unity";
    public const int DefaultSeed = 2024;   // 메뉴로 만드는 기본 도시. 학습 데이터는 다른 시드로 만든다 (SarDatasetGenerator)
    static float _victimDensity = 1f;      // 조난자 배치 확률 배수 (학습 데이터용 도시는 더 많이)

    const float Block = 44f;      // 블록 한 변
    const float Street = 14f;     // 도로 폭
    const float Pitch = Block + Street;
    const int Blocks = 1;         // 도시 크기: Blocks x Blocks 블록 (2026-11-25: 3 → 2, 2026-11-29: 2 → 1, 한 변 약 72 m)
    const float Half = Blocks * 0.5f;            // 중심에서 바깥 도로까지 = Half * Pitch
    static float Line(int i) => (i - Half) * Pitch;   // i번째 도로 중심선 (0..Blocks)
    static float RoadHalfLen => Pitch * Half + Street / 2;   // 도시 중심에서 도로 끝까지
    // 도로 잔해 개수: 2x2 도시(도로 3줄 x 2방향, 반 길이 65 m)에 맞춘 개수를 도로 총길이에 비례해 조정 → 같은 밀도
    static float DebrisScale => (Blocks + 1) * RoadHalfLen / (3f * 65f);
    static float[] Lines()
    {
        var a = new float[Blocks + 1];
        for (int i = 0; i <= Blocks; i++) a[i] = Line(i);
        return a;
    }
    static float RoadSpan => Pitch * Half - 17f;  // 길 위 조난자를 놓는 범위 (바깥 도로 끝 제외)
    const float FloorH = 3.2f;

    // 재질
    static Material _concrete, _concreteDark, _concreteLight, _burnt, _brick, _dust, _asphalt, _rebar, _rust, _carBurnt, _slab, _debris;

    struct Lot
    {
        public Vector3 center;
        public Vector3 streetDir;   // 길 쪽을 향하는 방향
        public bool collapsed;
        public float size;          // 건물 폭 (x) / 잔해 더미 지름 기준
        public float depth;         // 건물 깊이 (z)
        public Vector3 doorDir;     // 출입구 방향 (서 있는 건물만)
    }

    static List<Lot> _lots = new List<Lot>();

    [MenuItem("SAR/Build Disaster City")]
    public static void Build() => Build(DefaultSeed);

    /// <summary>시드로 도시를 만든다. victimDensity > 1 이면 조난자를 더 많이 배치 (학습 데이터용).</summary>
    public static bool Build(int seed, float victimDensity = 1f)
    {
        if (EditorApplication.isPlaying)
        {
            Debug.LogError("[SAR] Play 중에는 월드를 만들 수 없습니다. Play를 멈추고 다시 실행하세요.");
            return false;
        }
        _victimDensity = victimDensity;
        Begin(seed);
        EnsureFolder("Assets/Scenes");
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

        try
        {
            Progress("하늘·조명", 0.05f);
            CreateMaterials();
            SetupEnvironment();

            Progress("지면·도로", 0.1f);
            BuildGround();

            Progress("건물", 0.2f);
            var lots = _lots = BuildBlocks();

            Progress("주변 폐허 (배경)", 0.55f);
            BuildOuterRuins();

            Progress("거리 잔해·차량", 0.6f);
            BuildStreetDebris();
            BuildCars();

            Progress("화재·연기", 0.7f);
            BuildFires(lots);

            Progress("조난자", 0.8f);
            Physics.SyncTransforms();
            BuildVictims(lots);

            Progress("로봇", 0.9f);
            var robot = SarRobotBuilder.Build(new Vector3(-Pitch * Half, 0, -Pitch * Half), StreetLoop());

            Progress("구조 기지", 0.95f);
            BuildRescueSystem(robot);
        }
        finally
        {
            EditorUtility.ClearProgressBar();
        }

        EditorSceneManager.SaveScene(scene, ScenePath);
        EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
        AssetDatabase.SaveAssets();
        Debug.Log($"[SAR] 재난 도시 생성 완료 (시드 {seed}): {ScenePath}");
        return true;
    }

    static void Progress(string msg, float p) => EditorUtility.DisplayProgressBar("SAR 재난 도시", msg, p);

    static void CreateMaterials()
    {
        // 실사 텍스처(Assets/SARAssets)가 있으면 PBR, 없으면 단색 (tools/fetch_unity_assets.py 로 받음)
        bool pbr = HasPbr("Concrete");
        _concrete = Pbr("Concrete", "Concrete", pbr ? new Color(0.92f, 0.9f, 0.86f) : new Color(0.58f, 0.56f, 0.53f), 3f);
        _concreteDark = Pbr("ConcreteDark", "ConcreteDark", pbr ? new Color(0.68f, 0.66f, 0.63f) : new Color(0.40f, 0.39f, 0.37f), 3f);
        _concreteLight = Pbr("ConcreteLight", "ConcreteLight", pbr ? Color.white : new Color(0.70f, 0.68f, 0.64f), 3f);
        _burnt = Pbr("Burnt", "ConcreteDark", pbr ? new Color(0.2f, 0.18f, 0.17f) : new Color(0.12f, 0.11f, 0.10f), 3f);
        _brick = Pbr("Brick", "Brick", pbr ? new Color(0.9f, 0.85f, 0.82f) : new Color(0.50f, 0.30f, 0.22f), 2f);
        _dust = Pbr("Dust", "Ground", pbr ? new Color(0.9f, 0.85f, 0.78f) : new Color(0.52f, 0.49f, 0.44f), 4f);
        _asphalt = Pbr("Asphalt", "Asphalt", pbr ? new Color(0.95f, 0.92f, 0.88f) : new Color(0.30f, 0.29f, 0.27f), 4f);
        _slab = Pbr("Slab", "Slab", pbr ? new Color(0.85f, 0.83f, 0.8f) : new Color(0.40f, 0.39f, 0.37f), 3f);
        _debris = Pbr("DebrisMound", "Debris", pbr ? Color.white : new Color(0.52f, 0.49f, 0.44f), 2.5f);
        _rebar = Mat("Rebar", new Color(0.28f, 0.18f, 0.12f), 0.3f, 0.6f);
        _rust = Pbr("Rust", "Rust", pbr ? new Color(0.8f, 0.7f, 0.65f) : new Color(0.36f, 0.20f, 0.11f), 2f, 0.6f);
        _carBurnt = Pbr("CarBurnt", "Rust", pbr ? new Color(0.28f, 0.25f, 0.23f) : new Color(0.10f, 0.09f, 0.09f), 2f, 0.5f);
    }

    static Material RandomWallMat()
    {
        float r = Rand(0, 1);
        if (r < 0.12f) return _burnt;
        if (r < 0.25f) return _brick;
        if (r < 0.5f) return _concreteDark;
        if (r < 0.6f) return _concreteLight;
        return _concrete;
    }

    // ───────────────────────── 환경 ─────────────────────────
    static void SetupEnvironment()
    {
        Material sky;
        var hdr = AssetDatabase.LoadAssetAtPath<Texture>(AssetDir + "/Sky/sky.hdr");
        if (hdr != null)
        {
            // 실사 HDRI 하늘 (흐린 해질녘)
            sky = new Material(Shader.Find("Skybox/Panoramic"));
            sky.SetTexture("_MainTex", hdr);
            sky.SetFloat("_Mapping", 1f);       // 위도·경도 (equirectangular)
            sky.SetFloat("_ImageType", 0f);     // 360°
            sky.SetFloat("_Exposure", 0.8f);
            sky.SetColor("_Tint", new Color(0.62f, 0.58f, 0.55f));
            sky.SetFloat("_Rotation", 200f);
        }
        else
        {
            sky = new Material(Shader.Find("Skybox/Procedural"));
            sky.SetFloat("_SunSize", 0.03f);
            sky.SetFloat("_AtmosphereThickness", 2.4f);
            sky.SetColor("_SkyTint", new Color(0.42f, 0.40f, 0.38f));
            sky.SetColor("_GroundColor", new Color(0.30f, 0.28f, 0.26f));
            sky.SetFloat("_Exposure", 0.85f);
        }
        AssetDatabase.CreateAsset(sky, GenDir + "/Materials/CitySky.mat");
        RenderSettings.skybox = sky;

        var sunGo = new GameObject("Sun");
        var sun = sunGo.AddComponent<Light>();
        sun.type = LightType.Directional;
        sun.intensity = 1.25f;
        sun.color = new Color(1f, 0.82f, 0.66f);
        sun.shadows = LightShadows.Soft;
        sunGo.transform.rotation = Quaternion.Euler(35f, 60f, 0f);
        RenderSettings.sun = sun;

        RenderSettings.ambientMode = AmbientMode.Trilight;
        RenderSettings.ambientSkyColor = new Color(0.55f, 0.55f, 0.58f);
        RenderSettings.ambientEquatorColor = new Color(0.46f, 0.44f, 0.41f);
        RenderSettings.ambientGroundColor = new Color(0.18f, 0.17f, 0.16f);

        // 후처리: 영화식 톤매핑, 색 보정(채도↓·대비↑·따뜻하게), 빛 번짐, 비네팅, 필름 그레인
        string fxPath = GenDir + "/CityPostFX.asset";
        AssetDatabase.DeleteAsset(fxPath);
        var profile = ScriptableObject.CreateInstance<VolumeProfile>();
        AssetDatabase.CreateAsset(profile, fxPath);
        T Fx<T>() where T : VolumeComponent { var c = profile.Add<T>(true); AssetDatabase.AddObjectToAsset(c, profile); return c; }
        Fx<Tonemapping>().mode.Override(TonemappingMode.ACES);
        var ca = Fx<ColorAdjustments>();
        ca.postExposure.Override(0.35f);
        ca.contrast.Override(14f);
        ca.saturation.Override(-22f);
        ca.colorFilter.Override(new Color(1f, 0.95f, 0.88f));
        var bloom = Fx<Bloom>();
        bloom.threshold.Override(1.1f);
        bloom.intensity.Override(0.35f);
        bloom.scatter.Override(0.65f);
        var vig = Fx<Vignette>();
        vig.intensity.Override(0.3f);
        vig.smoothness.Override(0.45f);
        var grain = Fx<FilmGrain>();
        grain.type.Override(FilmGrainLookup.Medium1);
        grain.intensity.Override(0.25f);
        Fx<WhiteBalance>().temperature.Override(8f);
        EditorUtility.SetDirty(profile);
        var volGo = new GameObject("PostFX");
        var vol = volGo.AddComponent<Volume>();
        vol.isGlobal = true;
        vol.sharedProfile = profile;

        // 그림자 거리 50 → 120 m (먼 건물에도 그림자)
        if (GraphicsSettings.currentRenderPipeline is UniversalRenderPipelineAsset urp)
        {
            urp.shadowDistance = 120f;
            EditorUtility.SetDirty(urp);
        }

        RenderSettings.fog = true;
        RenderSettings.fogMode = FogMode.Exponential;
        RenderSettings.fogDensity = 0.009f;
        RenderSettings.fogColor = new Color(0.50f, 0.47f, 0.44f);
    }

    // ───────────────────────── 지면 ─────────────────────────
    static void BuildGround()
    {
        var root = new GameObject("Ground").transform;
        float size = Pitch * Blocks + Street + 120f;
        Box(root, new Vector3(0, -0.5f, 0), new Vector3(size, 1f, size), _dust, "Base", collider: true);

        // 도로 (가로·세로 Blocks+1줄씩)
        for (int i = 0; i <= Blocks; i++)
        {
            float c = Line(i);
            float len = Pitch * Blocks + Street;
            Box(root, new Vector3(c, 0.005f, 0), new Vector3(Street, 0.01f, len), _asphalt, $"RoadNS{i}");
            Box(root, new Vector3(0, 0.006f, c), new Vector3(len, 0.01f, Street), _asphalt, $"RoadEW{i}");
        }

        // 먼지·그을음 얼룩
        for (int i = 0; i < 120; i++)
        {
            var p = new Vector3(Rand(-110, 110), 0.012f, Rand(-110, 110));
            var m = Chance(0.5f) ? _dust : _burnt;
            Box(root, p, new Vector3(Rand(2, 8), 0.005f, Rand(2, 8)), m, "Stain", rot: Quaternion.Euler(0, Rand(0, 90), 0));
        }
        MakeStatic(root.gameObject);
    }

    // ───────────────────────── 건물 ─────────────────────────
    static List<Lot> BuildBlocks()
    {
        var lots = new List<Lot>();
        var root = new GameObject("City").transform;

        for (int bx = 0; bx < Blocks; bx++)
        for (int bz = 0; bz < Blocks; bz++)
        {
            var bc = new Vector3((bx - (Blocks - 1) * 0.5f) * Pitch, 0, (bz - (Blocks - 1) * 0.5f) * Pitch);
            for (int lx = 0; lx < 2; lx++)
            for (int lz = 0; lz < 2; lz++)
            {
                float sx = lx == 0 ? -1 : 1, sz = lz == 0 ? -1 : 1;
                var center = bc + new Vector3(sx * Block / 4, 0, sz * Block / 4);
                var streetDir = Chance(0.5f) ? new Vector3(sx, 0, 0) : new Vector3(0, 0, sz);

                bool collapsed = Chance(0.35f);
                float size = Rand(13f, 18f);
                var lot = new Lot { center = center, streetDir = streetDir, collapsed = collapsed, size = size, depth = size };

                if (collapsed)
                {
                    BuildRubblePile(root, center, size * 0.55f, Rand(2.5f, 5.5f), Rng.Next(90, 150));
                    // 무너진 자리에 남은 일부 벽체
                    if (Chance(0.6f))
                        BuildShell(root, center + new Vector3(Rand(-3, 3), 0, Rand(-3, 3)),
                                   size * 0.6f, size * 0.4f, Rng.Next(1, 3), 0.8f, Vector3.zero);
                }
                else
                {
                    int floors = Rng.Next(3, 7);
                    lot.depth = size * Rand(0.75f, 1f);
                    // 출입구: 잔해가 쏟아진 쪽이 아닌, 다른 도로를 향한 면
                    lot.doorDir = streetDir.x != 0 ? new Vector3(0, 0, sz) : new Vector3(sx, 0, 0);
                    BuildShell(root, center, size, lot.depth, floors, Rand(0.3f, 0.75f), lot.doorDir);
                    // 건물 옆에 쏟아진 잔해
                    var side = center + streetDir * (size / 2 + Rand(0.5f, 2.5f)) +
                               Vector3.Cross(streetDir, Vector3.up) * Rand(-size / 3, size / 3);
                    BuildRubblePile(root, side, Rand(2.5f, 4.5f), Rand(1f, 2.2f), Rng.Next(25, 45));
                }
                lots.Add(lot);
            }
        }
        MakeStatic(root.gameObject);
        return lots;
    }

    // 도시 바깥을 둘러싼 폐허 (배경: 빈 들판이 보이지 않게). 탐색 범위 밖이라 조난자 없음
    static void BuildOuterRuins()
    {
        var root = new GameObject("OuterRuins").transform;
        float inner = Pitch * Half + Street / 2f + 14f;
        for (float a = 0; a < 360f; a += Rand(9f, 14f))
        {
            float r = inner + Rand(4f, 30f);
            var c = new Vector3(Mathf.Cos(a * Mathf.Deg2Rad) * r, 0, Mathf.Sin(a * Mathf.Deg2Rad) * r);
            // 도로 끝(진입로) 앞은 비워 둔다
            bool road = false;
            foreach (float l in Lines())
                if (Mathf.Abs(c.x - l) < 12f || Mathf.Abs(c.z - l) < 12f) road = true;
            if (road) continue;
            if (Chance(0.3f)) BuildRubblePile(root, c, Rand(5f, 9f), Rand(2f, 5f), Rng.Next(30, 60));
            else BuildShell(root, c, Rand(10f, 18f), Rand(8f, 16f), Rng.Next(2, 8), Rand(0.4f, 0.85f), Vector3.zero);
        }
        MakeStatic(root.gameObject);
    }

    // 부서진 건물 골조: 층마다 기둥·창문 아래/위 벽을 쌓고, 손상도에 따라 빼먹는다
    static void BuildShell(Transform parent, Vector3 center, float w, float d, int floors, float damage, Vector3 doorDir)
    {
        var b = new GameObject("Building").transform;
        b.SetParent(parent);
        b.position = center;
        b.rotation = Quaternion.Euler(0, Rand(-4, 4), 0);
        var mat = RandomWallMat();
        const float t = 0.35f;

        // 면 정의: (면 위의 위치, 면을 따라가는 방향, 길이)
        var sides = new (Vector3 origin, Vector3 along, float len)[]
        {
            (new Vector3(0, 0, d / 2), Vector3.right, w),
            (new Vector3(0, 0, -d / 2), Vector3.right, w),
            (new Vector3(w / 2, 0, 0), Vector3.forward, d),
            (new Vector3(-w / 2, 0, 0), Vector3.forward, d),
        };

        // 위쪽이 들쭉날쭉하게 무너진 실루엣: 면·칸마다 남은 층 수
        int doorSide = doorDir.z > 0.5f ? 0 : doorDir.z < -0.5f ? 1 : doorDir.x > 0.5f ? 2 : doorDir.x < -0.5f ? 3 : -1;
        int sideIdx = -1;
        foreach (var (origin, along, len) in sides)
        {
            sideIdx++;
            int bays = Mathf.Max(2, Mathf.RoundToInt(len / 4f));
            int doorBay = sideIdx == doorSide ? bays / 2 : -1;
            float bayW = len / bays;
            bool wallSide = along == Vector3.right;
            int prevTop = floors;

            for (int k = 0; k < bays; k++)
            {
                int top = Chance(damage) ? Mathf.Clamp(prevTop + Rng.Next(-2, 2), 1, floors) : prevTop;
                prevTop = top;
                float s = -len / 2 + bayW * (k + 0.5f);

                for (int f = 0; f < top; f++)
                {
                    float y0 = f * FloorH;
                    bool col = f == 0;
                    var m = Chance(0.1f) ? _burnt : mat;
                    // 기둥
                    Vector3 pierPos = origin + along * (s - bayW / 2 + 0.25f) + Vector3.up * (y0 + FloorH / 2);
                    Box(b, pierPos, Size(wallSide, 0.5f, FloorH, t), m, "Pier", col);

                    bool door = f == 0 && k == doorBay;             // 출입구: 아래 벽 없음 (로봇이 들어갈 수 있음)
                    if (!door && f > 0 && Chance(damage * 0.3f)) continue;  // 벽이 통째로 날아간 칸 (1층은 출입구로만 들어감)
                    float bw = bayW - 0.5f;
                    Vector3 c = origin + along * (s + 0.25f);
                    if (!door) Box(b, c + Vector3.up * (y0 + 0.5f), Size(wallSide, bw, 1.0f, t), m, "Spandrel", col);
                    if (f < top - 1 || Chance(0.5f))
                        Box(b, c + Vector3.up * (y0 + FloorH - 0.3f), Size(wallSide, bw, 0.6f, t), m, "Lintel");
                }

                // 부러진 꼭대기에 삐져나온 철근
                if (top < floors || Chance(0.3f))
                    for (int r = 0; r < Rng.Next(1, 4); r++)
                    {
                        var rp = origin + along * (s + Rand(-bayW / 2, bayW / 2)) + Vector3.up * (top * FloorH + 0.3f);
                        var rb = Part(PrimitiveType.Cylinder, b, rp, new Vector3(0.04f, Rand(0.4f, 0.9f), 0.04f), _rebar, "Rebar");
                        rb.transform.localRotation = Quaternion.Euler(Rand(-35, 35), 0, Rand(-35, 35));
                    }
            }
        }

        // 바닥 슬래브 (일부는 무너져 기울어짐)
        for (int f = 1; f <= floors; f++)
        {
            float y = f * FloorH - 0.15f;
            if (f == floors && damage > 0.35f) break;            // 지붕 없음
            if (Chance(damage * 0.4f))
            {
                // 한쪽이 내려앉은 슬래브
                float drop = Rand(1.2f, FloorH);
                var slab = Box(b, new Vector3(Rand(-w / 4, w / 4), y - drop / 2, Rand(-d / 4, d / 4)),
                               new Vector3(w * 0.6f, 0.3f, d * 0.6f), _slab, "BrokenSlab");
                slab.transform.localRotation = Quaternion.Euler(Rand(-25, 25), Rand(0, 90), Rand(-25, 25));
            }
            else
            {
                Box(b, new Vector3(0, y, 0), new Vector3(w - 0.2f, 0.3f, d - 0.2f), _slab, "Slab");
            }
        }

        // 내부 기둥
        for (int i = -1; i <= 1; i += 2)
        for (int j = -1; j <= 1; j += 2)
        {
            int h = Rng.Next(1, floors + 1);
            Box(b, new Vector3(i * w / 4, h * FloorH / 2, j * d / 4), new Vector3(0.5f, h * FloorH, 0.5f), _concrete, "Column", true);
        }
    }

    static Vector3 Size(bool alongX, float a, float h, float t) => alongX ? new Vector3(a, h, t) : new Vector3(t, h, a);

    // 잔해 더미: 먼지 언덕 + 콘크리트 덩어리 + 기울어진 큰 판 + 철근
    static void BuildRubblePile(Transform parent, Vector3 center, float radius, float height, int chunks)
    {
        var p = new GameObject("Rubble").transform;
        p.SetParent(parent);
        p.position = center;

        var mound = Part(PrimitiveType.Sphere, p, Vector3.zero, new Vector3(radius * 2, height * 2, radius * 2), _debris, "Mound");
        mound.GetComponent<MeshFilter>().sharedMesh = UVSphere(radius, height);
        mound.AddComponent<MeshCollider>().sharedMesh = mound.GetComponent<MeshFilter>().sharedMesh;

        float Surface(float dist) => height * Mathf.Sqrt(Mathf.Max(0, 1 - (dist / radius) * (dist / radius)));

        for (int i = 0; i < chunks; i++)
        {
            float a = Rand(0, Mathf.PI * 2), dist = Mathf.Sqrt(Rand(0, 1)) * radius * 0.95f;
            var pos = new Vector3(Mathf.Cos(a) * dist, Surface(dist) + Rand(-0.25f, 0.25f), Mathf.Sin(a) * dist);
            bool slab = Chance(0.5f);
            var size = slab ? new Vector3(Rand(0.6f, 2.6f), Rand(0.15f, 0.3f), Rand(0.5f, 1.8f))
                            : Vector3.one * Rand(0.25f, 0.9f);
            var m = Chance(0.15f) ? _brick : Chance(0.2f) ? _burnt : Chance(0.5f) ? _concrete : _concreteDark;
            Box(p, pos, size, m, "Chunk", true, RandRot(slab ? 35 : 180));
        }

        for (int i = 0; i < Rng.Next(2, 5); i++)
        {
            float a = Rand(0, Mathf.PI * 2), dist = Rand(0.2f, 0.8f) * radius;
            var pos = new Vector3(Mathf.Cos(a) * dist, Surface(dist) * 0.6f + 0.5f, Mathf.Sin(a) * dist);
            Box(p, pos, new Vector3(Rand(3, 5.5f), 0.3f, Rand(2, 3.5f)), _slab, "LeaningSlab", true,
                Quaternion.Euler(Rand(20, 55), Rand(0, 360), Rand(-15, 15)));
        }

        for (int i = 0; i < Rng.Next(5, 12); i++)
        {
            float a = Rand(0, Mathf.PI * 2), dist = Rand(0, 0.9f) * radius;
            var pos = new Vector3(Mathf.Cos(a) * dist, Surface(dist) + 0.3f, Mathf.Sin(a) * dist);
            var rb = Part(PrimitiveType.Cylinder, p, pos, new Vector3(0.04f, Rand(0.5f, 1.2f), 0.04f), _rebar, "Rebar");
            rb.transform.localRotation = RandRot(60);
        }
    }

    // ───────────────────────── 거리 ─────────────────────────
    static void BuildStreetDebris()
    {
        var root = new GameObject("StreetDebris").transform;
        float len = RoadHalfLen;
        for (int i = 0; i < Mathf.RoundToInt(450 * DebrisScale); i++)
        {
            int line = Rng.Next(Blocks + 1);
            float c = Line(line);
            float along = Rand(-len, len);
            float off = (Chance(0.5f) ? 1 : -1) * Rand(3.2f, Street / 2);   // 가운데 주행로는 비워 둠
            bool ns = Chance(0.5f);
            var pos = ns ? new Vector3(c + off, 0, along) : new Vector3(along, 0, c + off);
            float s = Rand(0.15f, 0.8f);
            pos.y = s * 0.3f;
            var m = Chance(0.3f) ? _concreteDark : Chance(0.2f) ? _brick : _concrete;
            Box(root, pos, new Vector3(s * Rand(1, 2.5f), s * 0.6f, s), m, "Debris", true, RandRot(40));
        }

        // 주행로 위 낮은 잔해 (로봇이 밟고 넘어가며 차체가 기울어짐)
        for (int i = 0; i < Mathf.RoundToInt(160 * DebrisScale); i++)
        {
            int line = Rng.Next(Blocks + 1);
            float c = Line(line);
            float along = Rand(-len, len);
            float off = Rand(-1.2f, 1.2f);
            bool ns = Chance(0.5f);
            var pos = ns ? new Vector3(c + off, 0, along) : new Vector3(along, 0, c + off);
            var size = new Vector3(Rand(0.4f, 1.3f), Rand(0.07f, 0.22f), Rand(0.3f, 0.9f));
            pos.y = size.y * 0.4f;
            var m = Chance(0.3f) ? _concreteDark : Chance(0.2f) ? _brick : _concrete;
            Box(root, pos, size, m, "LaneDebris", true, Quaternion.Euler(Rand(-8, 8), Rand(0, 180), Rand(-8, 8)));
        }

        // 쓰러진 전봇대
        for (int i = 0; i < Mathf.Max(2, Mathf.RoundToInt(6 * DebrisScale)); i++)
        {
            int line = Rng.Next(Blocks + 1);
            float c = Line(line) + (Chance(0.5f) ? 1 : -1) * Rand(4.5f, 6f);
            var pos = new Vector3(c, 0.2f, Rand(-len + 6f, len - 6f));
            var pole = Part(PrimitiveType.Cylinder, root, pos, new Vector3(0.3f, 4f, 0.3f), _concreteDark, "FallenPole");
            pole.transform.rotation = Quaternion.Euler(90, Rand(-20, 20), 0);
        }
        MakeStatic(root.gameObject);
    }

    static void BuildCars()
    {
        var root = new GameObject("Cars").transform;
        for (int i = 0; i < Mathf.Max(3, Mathf.RoundToInt(10 * DebrisScale)); i++)
        {
            int line = Rng.Next(Blocks + 1);
            float c = Line(line) + (Chance(0.5f) ? 1 : -1) * Rand(4.9f, 5.8f);
            bool ns = Chance(0.5f);
            float along = Rand(-RoadHalfLen + 6f, RoadHalfLen - 6f);
            var pos = ns ? new Vector3(c, 0, along) : new Vector3(along, 0, c);
            float yaw = (ns ? 0 : 90) + Rand(-25, 25);

            var car = new GameObject("BurntCar").transform;
            car.SetParent(root);
            car.position = pos;
            car.rotation = Quaternion.Euler(0, yaw, 0);
            var m = Chance(0.6f) ? _carBurnt : _rust;
            Box(car, new Vector3(0, 0.55f, 0), new Vector3(1.8f, 0.7f, 4.2f), m, "Body", true);
            Box(car, new Vector3(0, 1.15f, -0.2f), new Vector3(1.6f, 0.55f, 2.2f), m, "Cabin");
            for (int w = 0; w < 4; w++)
            {
                var wp = new Vector3(w % 2 == 0 ? 0.85f : -0.85f, 0.33f, w < 2 ? 1.35f : -1.35f);
                var wheel = Part(PrimitiveType.Cylinder, car, wp, new Vector3(0.66f, 0.12f, 0.66f), _burnt, "Wheel");
                wheel.transform.localRotation = Quaternion.Euler(0, 0, 90);
            }
            if (Chance(0.25f)) // 뒤집힌 차
            {
                car.rotation = Quaternion.Euler(0, yaw, 180);
                car.position = pos + Vector3.up * 1.45f;
            }
        }
        MakeStatic(root.gameObject);
    }

    // ───────────────────────── 화재·연기 ─────────────────────────
    static void BuildFires(List<Lot> lots)
    {
        var root = new GameObject("Fires").transform;
        var fireMat = ParticleMat("FireParticle", true);
        var smokeMat = ParticleMat("SmokeParticle", false);

        // 작은 화재 (잔해·건물 앞)
        for (int i = 0; i < 9; i++)
        {
            var lot = lots[Rng.Next(lots.Count)];
            var pos = lot.center + lot.streetDir * (lot.size / 2 + Rand(-1f, 2f)) +
                      Vector3.Cross(lot.streetDir, Vector3.up) * Rand(-5, 5);
            var fire = new GameObject("Fire").transform;
            fire.SetParent(root);
            fire.position = pos + Vector3.up * 0.2f;

            Flames(fire, fireMat, Rand(0.8f, 1.6f));
            Smoke(fire, smokeMat, small: true);

            var lightGo = new GameObject("FireLight");
            lightGo.transform.SetParent(fire, false);
            lightGo.transform.localPosition = Vector3.up * 1.2f;
            var l = lightGo.AddComponent<Light>();
            l.type = LightType.Point;
            l.color = new Color(1f, 0.5f, 0.15f);
            l.range = 12f;
            l.intensity = 4f;
            lightGo.AddComponent<FireFlicker>();
        }

        // 멀리 보이는 큰 연기 기둥
        for (int i = 0; i < 4; i++)
        {
            var lot = lots[Rng.Next(lots.Count)];
            var col = new GameObject("SmokeColumn").transform;
            col.SetParent(root);
            col.position = lot.center + Vector3.up * 4f;
            Smoke(col, smokeMat, small: false);
        }
    }

    static void Flames(Transform parent, Material mat, float scale)
    {
        var go = new GameObject("Flames");
        go.transform.SetParent(parent, false);
        var ps = go.AddComponent<ParticleSystem>();
        ps.Stop(true, ParticleSystemStopBehavior.StopEmittingAndClear);

        var main = ps.main;
        main.loop = true;
        main.startLifetime = new ParticleSystem.MinMaxCurve(0.5f, 1.1f);
        main.startSpeed = new ParticleSystem.MinMaxCurve(1f * scale, 2.2f * scale);
        main.startSize = new ParticleSystem.MinMaxCurve(0.5f * scale, 1.3f * scale);
        main.startColor = new ParticleSystem.MinMaxGradient(new Color(1f, 0.65f, 0.25f, 0.9f), new Color(1f, 0.32f, 0.06f, 0.8f));
        main.maxParticles = 150;
        main.simulationSpace = ParticleSystemSimulationSpace.World;

        var em = ps.emission;
        em.rateOverTime = 45f;

        var sh = ps.shape;
        sh.shapeType = ParticleSystemShapeType.Cone;
        sh.angle = 12f;
        sh.radius = 0.5f * scale;
        sh.rotation = new Vector3(-90, 0, 0);

        var col = ps.colorOverLifetime;
        col.enabled = true;
        var g = new Gradient();
        g.SetKeys(
            new[] { new GradientColorKey(new Color(1f, 0.85f, 0.5f), 0f), new GradientColorKey(new Color(1f, 0.35f, 0.05f), 0.6f), new GradientColorKey(new Color(0.3f, 0.1f, 0.05f), 1f) },
            new[] { new GradientAlphaKey(0f, 0f), new GradientAlphaKey(0.9f, 0.15f), new GradientAlphaKey(0f, 1f) });
        col.color = new ParticleSystem.MinMaxGradient(g);

        var sz = ps.sizeOverLifetime;
        sz.enabled = true;
        sz.size = new ParticleSystem.MinMaxCurve(1f, AnimationCurve.Linear(0, 1, 1, 0.3f));

        go.GetComponent<ParticleSystemRenderer>().sharedMaterial = mat;
    }

    static void Smoke(Transform parent, Material mat, bool small)
    {
        var go = new GameObject(small ? "Smoke" : "BigSmoke");
        go.transform.SetParent(parent, false);
        go.transform.localPosition = Vector3.up * (small ? 1.2f : 0f);
        var ps = go.AddComponent<ParticleSystem>();
        ps.Stop(true, ParticleSystemStopBehavior.StopEmittingAndClear);

        var main = ps.main;
        main.loop = true;
        main.prewarm = true;
        main.startLifetime = small ? new ParticleSystem.MinMaxCurve(5f, 8f) : new ParticleSystem.MinMaxCurve(14f, 20f);
        main.startSpeed = small ? new ParticleSystem.MinMaxCurve(1.2f, 2.2f) : new ParticleSystem.MinMaxCurve(2.5f, 4f);
        main.startSize = small ? new ParticleSystem.MinMaxCurve(1.5f, 3f) : new ParticleSystem.MinMaxCurve(5f, 9f);
        main.startRotation = new ParticleSystem.MinMaxCurve(0f, Mathf.PI * 2);
        main.startColor = new ParticleSystem.MinMaxGradient(new Color(0.12f, 0.11f, 0.10f, 0.55f), new Color(0.28f, 0.26f, 0.24f, 0.45f));
        main.maxParticles = small ? 120 : 250;
        main.simulationSpace = ParticleSystemSimulationSpace.World;

        var em = ps.emission;
        em.rateOverTime = small ? 14f : 10f;

        var sh = ps.shape;
        sh.shapeType = ParticleSystemShapeType.Cone;
        sh.angle = 8f;
        sh.radius = small ? 0.6f : 3f;
        sh.rotation = new Vector3(-90, 0, 0);

        var vel = ps.velocityOverLifetime;
        vel.enabled = true;
        vel.space = ParticleSystemSimulationSpace.World;
        vel.x = new ParticleSystem.MinMaxCurve(0.6f, 1.4f);   // 바람
        vel.y = new ParticleSystem.MinMaxCurve(0f, 0f);
        vel.z = new ParticleSystem.MinMaxCurve(0.2f, 0.5f);

        var col = ps.colorOverLifetime;
        col.enabled = true;
        var g = new Gradient();
        g.SetKeys(
            new[] { new GradientColorKey(Color.white, 0f), new GradientColorKey(Color.white, 1f) },
            new[] { new GradientAlphaKey(0f, 0f), new GradientAlphaKey(1f, 0.1f), new GradientAlphaKey(0f, 1f) });
        col.color = new ParticleSystem.MinMaxGradient(g);

        var sz = ps.sizeOverLifetime;
        sz.enabled = true;
        sz.size = new ParticleSystem.MinMaxCurve(1f, AnimationCurve.Linear(0, 0.6f, 1, 3f));

        var rot = ps.rotationOverLifetime;
        rot.enabled = true;
        rot.z = new ParticleSystem.MinMaxCurve(-0.3f, 0.3f);

        var r = go.GetComponent<ParticleSystemRenderer>();
        r.sharedMaterial = mat;
        r.sortMode = ParticleSystemSortMode.Distance;
    }

    // ───────────────────────── 조난자 ─────────────────────────
    static float GroundAt(Vector3 p) => GroundAt(p, out _);

    static float GroundAt(Vector3 p, out Vector3 normal)
    {
        normal = Vector3.up;
        if (Physics.Raycast(p + Vector3.up * 30f, Vector3.down, out var hit, 60f, ~(1 << SurvivorTracker.VictimLayer)))
        {
            normal = hit.normal;
            return hit.point.y;
        }
        return 0f;
    }

    static readonly HashSet<string> ClutterNames = new HashSet<string> { "Chunk", "Rebar", "LeaningSlab", "Debris", "FallenPole", "BrokenSlab" };
    static List<GameObject> _clutter;

    // 조난자 자리(xz 반경 r)와 겹치는 잔해를 치워서 몸이 보이게 한다
    static void ClearClutter(Vector3 p, float r)
    {
        if (_clutter == null)
        {
            _clutter = new List<GameObject>();
            foreach (var rend in Object.FindObjectsByType<Renderer>(FindObjectsSortMode.None))
                if (ClutterNames.Contains(rend.gameObject.name)) _clutter.Add(rend.gameObject);
        }
        for (int i = _clutter.Count - 1; i >= 0; i--)
        {
            var g = _clutter[i];
            if (g == null) { _clutter.RemoveAt(i); continue; }
            var b = g.GetComponent<Renderer>().bounds;
            if (b.min.x < p.x + r && b.max.x > p.x - r && b.min.z < p.z + r && b.max.z > p.z - r)
            {
                Object.DestroyImmediate(g);
                _clutter.RemoveAt(i);
            }
        }
        Physics.SyncTransforms();
    }

    static void BuildVictims(List<Lot> lots)
    {
        _clutter = null;
        var root = new GameObject("People").transform;
        var debris = new GameObject("VictimDebris").transform;
        int index = 0;

        foreach (var lot in lots)
        {
            if (!Chance(Mathf.Min(1f, 0.6f * _victimDensity))) continue;

            var side = Vector3.Cross(lot.streetDir, Vector3.up);
            Vector3 pos;
            SarPose pose;
            bool buried = false;

            if (lot.collapsed)
            {
                // 잔해 더미 가장자리: 깔림 / 웅크림 / 기대 앉음
                pos = lot.center + lot.streetDir * (lot.size * 0.55f * Rand(0.85f, 1.05f)) + side * Rand(-3, 3);
                float r = Rand(0, 1);
                pose = r < 0.45f ? (Chance(0.5f) ? SarPose.LyingBack : SarPose.LyingFront)
                     : r < 0.7f ? SarPose.Curled : SarPose.Sitting;
                buried = (pose == SarPose.LyingBack || pose == SarPose.LyingFront) && Chance(0.7f);
            }
            else
            {
                // 건물 앞: 벽에 기대 앉음 / 쓰러짐 / 서 있음 / 손 흔듦
                pos = lot.center + lot.streetDir * (lot.size / 2 + Rand(0.6f, 2.5f)) + side * Rand(-lot.size / 3, lot.size / 3);
                pose = Pick(new[] { SarPose.Sitting, SarPose.Sitting, SarPose.LyingBack, SarPose.LyingFront, SarPose.Standing, SarPose.Waving, SarPose.Curled });
            }
            float yaw = Mathf.Atan2(lot.streetDir.x, lot.streetDir.z) * Mathf.Rad2Deg + Rand(-35, 35);
            var fwd = Quaternion.Euler(0, yaw, 0) * Vector3.forward;
            ClearClutter(pos - fwd * 0.8f, 1.6f);
            pos.y = GroundAt(pos, out var normal);

            var person = SarHumanBuilder.Build(index++, pose);
            if (buried) person.name += "_Buried";
            person.transform.SetParent(root);
            var rot = Quaternion.Euler(0, yaw, 0);
            if (pose != SarPose.Standing && pose != SarPose.Waving)
                rot = Quaternion.FromToRotation(Vector3.up, normal) * rot;   // 경사면에 맞춰 눕힘
            person.transform.SetPositionAndRotation(pos - Vector3.up * 0.03f, rot);

            if (buried)
            {
                // 하반신 위에 콘크리트 판을 얹어 일부만 보이게
                for (int k = 0; k < Rng.Next(2, 4); k++)
                {
                    var lp = new Vector3(Rand(-0.4f, 0.4f), Rand(0.3f, 0.55f), Rand(-1.0f, -0.1f));
                    Box(debris, person.transform.TransformPoint(lp), new Vector3(Rand(1.0f, 1.8f), Rand(0.15f, 0.3f), Rand(0.6f, 1.1f)),
                        Chance(0.5f) ? _concrete : _concreteDark, "Slab",
                        rot: person.transform.rotation * Quaternion.Euler(Rand(-20, 20), Rand(-40, 40), Rand(-20, 20)));
                }
            }
        }

        // 건물 안 조난자 (출입구·창문 너머로 보임)
        foreach (var lot in lots)
        {
            if (lot.collapsed || !Chance(Mathf.Min(1f, 0.5f * _victimDensity))) continue;
            Vector3 pos = lot.center;
            for (int tries = 0; tries < 20; tries++)
            {
                var off = new Vector3(Rand(-lot.size / 2 + 1.4f, lot.size / 2 - 1.4f), 0, Rand(-lot.depth / 2 + 1.4f, lot.depth / 2 - 1.4f));
                bool nearCol = false;
                for (int i = -1; i <= 1; i += 2)
                for (int j = -1; j <= 1; j += 2)
                    if (new Vector2(off.x - i * lot.size / 4, off.z - j * lot.depth / 4).magnitude < 1.3f) nearCol = true;
                if (!nearCol) { pos = lot.center + off; break; }
            }
            ClearClutter(pos, 1.4f);
            pos.y = Physics.Raycast(pos + Vector3.up * 1.5f, Vector3.down, out var hit, 3f, ~(1 << SurvivorTracker.VictimLayer)) ? hit.point.y : 0f;
            var pose = Pick(new[] { SarPose.Sitting, SarPose.LyingBack, SarPose.LyingFront, SarPose.Curled, SarPose.Waving });
            var person = SarHumanBuilder.Build(index++, pose);
            person.name += "_Indoor";
            person.transform.SetParent(root);
            person.transform.SetPositionAndRotation(pos, Quaternion.Euler(0, Rand(0, 360), 0));
        }

        // 길 위에 쓰러진 사람
        for (int i = 0; i < Mathf.RoundToInt(4 * _victimDensity); i++)
        {
            int line = Rng.Next(Blocks + 1);
            float c = Line(line) + (Chance(0.5f) ? 1 : -1) * Rand(3.5f, 5.5f);
            var pos = Chance(0.5f) ? new Vector3(c, 0, Rand(-RoadSpan, RoadSpan)) : new Vector3(Rand(-RoadSpan, RoadSpan), 0, c);
            ClearClutter(pos, 1.6f);
            pos.y = GroundAt(pos);
            var person = SarHumanBuilder.Build(index++, Pick(new[] { SarPose.LyingBack, SarPose.LyingFront, SarPose.Waving, SarPose.Curled }));
            person.transform.SetParent(root);
            person.transform.SetPositionAndRotation(pos, Quaternion.Euler(0, Rand(0, 360), 0));
        }
        Debug.Log($"[SAR] 조난자 {index}명 배치");
    }

    // ───────────────────────── 구조 기지 + 생존자 추적 ─────────────────────────
    static void BuildRescueSystem(GameObject robot)
    {
        float c0 = -Pitch * Half;
        var basePos = new Vector3(c0, 0, c0 - 48f);

        // 구조 기지: 바닥 패드, 텐트(적십자), 대기 중인 구급차, 깃대
        var baseRoot = new GameObject("RescueBase").transform;
        baseRoot.position = basePos;
        var pad = Mat("BasePad", new Color(0.45f, 0.45f, 0.43f));
        var tent = Mat("Tent", new Color(0.9f, 0.9f, 0.88f), 0.2f);
        var red = Mat("BaseRed", new Color(0.8f, 0.05f, 0.05f));
        Box(baseRoot, new Vector3(0, 0.02f, 0), new Vector3(24f, 0.04f, 20f), pad, "Pad");
        Box(baseRoot, new Vector3(-8f, 1.25f, -3f), new Vector3(6f, 2.5f, 5f), tent, "Tent");
        Box(baseRoot, new Vector3(-8f, 2.55f, -3f), new Vector3(2.4f, 0.04f, 0.7f), red, "TentCrossH");
        Box(baseRoot, new Vector3(-8f, 2.55f, -3f), new Vector3(0.7f, 0.04f, 2.4f), red, "TentCrossV");
        Box(baseRoot, new Vector3(-8f, 1.4f, -0.49f), new Vector3(1.6f, 0.45f, 0.02f), red, "TentFrontH");
        Box(baseRoot, new Vector3(-8f, 1.4f, -0.49f), new Vector3(0.45f, 1.6f, 0.02f), red, "TentFrontV");
        Part(PrimitiveType.Cylinder, baseRoot, new Vector3(6f, 3f, -6f), new Vector3(0.1f, 3f, 0.1f), Mat("Pole", new Color(0.7f, 0.7f, 0.7f), 0.6f, 0.8f), "FlagPole");
        Box(baseRoot, new Vector3(6.6f, 5.4f, -6f), new Vector3(1.2f, 0.8f, 0.02f), red, "Flag");
        var parked = AmbulanceFactory.Ambulance(baseRoot, out var lights, out _);
        foreach (var l in lights) l.enabled = false;
        parked.transform.localPosition = new Vector3(7f, 0, 3f);
        parked.transform.localRotation = Quaternion.Euler(0, 90, 0);

        var spot = new GameObject("DispatchSpot").transform;
        spot.SetParent(baseRoot, false);
        spot.localPosition = new Vector3(0, 0, 6f);

        // 시스템
        var sys = new GameObject("RescueSystem");
        var dispatcher = sys.AddComponent<RescueDispatcher>();
        dispatcher.baseSpot = spot;
        dispatcher.streetLines = Lines();

        var tracker = sys.AddComponent<SurvivorTracker>();
        tracker.streamer = robot.GetComponentInChildren<FrameStreamer>();
        tracker.robot = robot.GetComponent<RobotController>();
        tracker.eyes = robot.GetComponent<RobotEyes>();
        tracker.dispatcher = dispatcher;
        tracker.streetLines = dispatcher.streetLines;
        tracker.streetWidth = Street;
        tracker.mapHalfSize = Pitch * Half + Street + 10f;
        var people = GameObject.Find("People");
        if (people != null) tracker.groundTruthPeople = people.transform;

        // 로봇 탐색 범위·피할 조난자
        var ctrl = robot.GetComponent<RobotController>();
        float area = Pitch * Half + Street / 2f + 6f;
        ctrl.areaMin = new Vector2(-area, -area);
        ctrl.areaMax = new Vector2(area, area);
        if (people != null) ctrl.obstaclePeople = people.transform;

        // 건물 중심 탐색: 건물·잔해 더미 둘레(벽에서 2.5 m) 8곳 + 건물 안 5곳. 빈 땅에는 탐색 지점을 두지 않는다
        var perimeter = new List<Vector3>();
        var interior = new List<Vector3>();
        var centers = new List<Vector3>();
        foreach (var lot in _lots)
        {
            float hx = lot.collapsed ? lot.size * 0.55f : lot.size / 2f;
            float hz = lot.collapsed ? lot.size * 0.55f : lot.depth / 2f;
            centers.Add(lot.center);
            foreach (var n in new[] { Vector3.right, Vector3.left, Vector3.forward, Vector3.back })
            {
                bool alongX = Mathf.Abs(n.x) > 0.5f;
                float outD = (alongX ? hx : hz) + 2.5f, tan = (alongX ? hz : hx) / 2f;
                var tdir = Vector3.Cross(Vector3.up, n);
                perimeter.Add(lot.center + n * outD + tdir * tan);
                perimeter.Add(lot.center + n * outD - tdir * tan);
            }
            if (!lot.collapsed)
            {
                interior.Add(lot.center);
                interior.Add(lot.center + new Vector3(lot.size / 4f, 0, 0));
                interior.Add(lot.center - new Vector3(lot.size / 4f, 0, 0));
                interior.Add(lot.center + new Vector3(0, 0, lot.depth / 4f));
                interior.Add(lot.center - new Vector3(0, 0, lot.depth / 4f));
            }
        }
        // 도로 위 탐색 지점 (14 m 간격) — 길가·도로 위 조난자
        float[] lines = Lines();
        float half = Pitch * Half + Street / 2f;
        foreach (var c in lines)
            for (float a = -half; a <= half; a += 14f)
            {
                perimeter.Add(new Vector3(c, 0, a));
                perimeter.Add(new Vector3(a, 0, c));
            }
        ctrl.perimeterViewpoints = perimeter.ToArray();
        ctrl.interiorViewpoints = interior.ToArray();
        ctrl.structureCenters = centers.ToArray();
    }

    // 로봇 순찰 경로: 도로 교차점을 지그재그로 돈다
    static Vector3[] StreetLoop()
    {
        var pts = new List<Vector3>();
        float[] c = Lines();
        int n = c.Length, e = n - 1;
        for (int i = 0; i < n; i++)
        {
            bool fwd = i % 2 == 0;
            pts.Add(new Vector3(fwd ? c[0] : c[e], 0, c[i]));
            pts.Add(new Vector3(fwd ? c[e] : c[0], 0, c[i]));
        }
        // 가로 순회가 (c0, c3)에서 끝남 → 세로 도로를 지그재그로
        for (int i = 0; i < n; i++)
        {
            bool down = i % 2 == 0;
            pts.Add(new Vector3(c[i], 0, down ? c[e] : c[0]));
            pts.Add(new Vector3(c[i], 0, down ? c[0] : c[e]));
        }
        // (c3, c3)에서 도로를 따라 출발점 (c0, c0)으로 복귀
        pts.Add(new Vector3(c[e], 0, c[0]));
        return pts.ToArray();
    }
}
