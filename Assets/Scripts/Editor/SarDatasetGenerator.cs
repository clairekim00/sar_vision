// 메뉴 SAR > Generate Training Data : 시드가 다른 재난 도시 여러 개에서 로봇 카메라 시점 이미지와
// YOLO 라벨(사람 = 클래스 0)을 자동으로 만든다. 누워 있거나 깔린 사람 탐지를 파인튜닝하기 위한 합성 데이터.
//
//   도시   : 학습 시드 6개 + 검증 시드 1개 (검증 도시는 학습에 쓰지 않음), 조난자 밀도 1.6배
//   카메라 : 로봇 눈높이 1.2~1.6 m (실외에서 가끔 2~4 m), FOV 62~78, 1280x720
//            70%는 조난자 한 명을 향해 2.5~30 m에서 (화면 안 위치는 무작위), 30%는 탐색 지점에서 아무 방향
//   조명   : 해 높이·방향·밝기, 주변광, 안개, 해질녘(18%), 탐조등 켜짐/꺼짐, 후처리 켜짐(20%)
//   라벨   : 사람마다 다른 색으로 그린 마스크를 렌더링해 '보이는 픽셀'만으로 박스를 만든다
//            (충돌체가 없는 벽·판·잔해에 가려져도 정확). 보이는 비율 10%↑ 또는 400 px↑, 높이 10 px↑
//            일부만 보이는데 라벨 기준에 못 미치는 사람(150 px↑)이 있는 장면은 버린다 (애매한 라벨 방지)
//   빈 장면: 약 15% (사람이 없는 장면도 학습해야 오탐이 줄어듦)
//   SAR > Generate Hard Negatives (Debris): 사람이 없는 장면만, 75%는 잔해(판·덩어리·철근·쓰러진 기둥)를 2.5~25 m에서 겨냥
//            → SARBridge/dataset_negatives (2026-11-30: 납작한 콘크리트 판을 누운 사람으로 오탐 → 재학습용)
//
// 출력: SARBridge/dataset/{images,labels}/{train,val}/s<시드>_<번호>.{jpg,txt}
//       SARBridge/dataset/meta.jsonl  (장면·사람별 정보: 자세, 실내, 깔림, 거리, 보이는 비율 → 자세별 평가용)
//       SARBridge/dataset/summary.json
// Python: python main.py train  (data/sim/ 으로 가져와 파인튜닝)
//
// 끝나면(또는 취소하면) 기본 도시(시드 2024)를 다시 만든다.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using Object = UnityEngine.Object;

public static class SarDatasetGenerator
{
    class Config
    {
        public string outName;
        public int[] trainSeeds;
        public int[] valSeeds;
        public int framesPerSeed;
        public float victimDensity = 1.6f;
        public float emptyFraction = 0.15f;
        public float mixamoShare = 0.5f;   // 누운 조난자 중 Mixamo 모델 비율 (Assets/People/Mixamo에 FBX가 있을 때)
        public bool debrisNegatives;       // 빈 장면의 카메라를 잔해 쪽으로 겨냥 (emptyFraction = 1과 함께 사용)
    }

    const int W = 1280, H = 720;
    const int Batch = 6;                 // 한 번의 에디터 업데이트에서 만드는 장면 수 (재질 교체 횟수를 줄임)
    const int MinBoxH = 10, MinBoxW = 4; // 라벨 최소 크기 (px)
    const float MinVisibleRatio = 0.10f;
    const int MinVisiblePixels = 400;    // 비율이 낮아도 이만큼 보이면 라벨 (손·발만 보이는 경우)
    const int AmbiguousPixels = 150;     // 라벨 기준 미달인데 이만큼 보이면 장면을 버림

    [MenuItem("SAR/Generate Training Data")]
    static void GenerateFull() => Begin(new Config
    {
        outName = "dataset",
        trainSeeds = new[] { 101, 102, 103, 104, 105, 106 },
        valSeeds = new[] { 201 },
        framesPerSeed = 330,
    });

    [MenuItem("SAR/Generate Training Data (Quick Test)")]
    static void GenerateQuick() => Begin(new Config
    {
        outName = "dataset_test",
        trainSeeds = new[] { 101 },
        valSeeds = new[] { 201 },
        framesPerSeed = 16,
    });

    // 잔해를 겨냥한 사람 없는 장면만 (학습 도시와 다른 시드: 학습 111~116, 검증 211). 1,050장
    [MenuItem("SAR/Generate Hard Negatives (Debris)")]
    static void GenerateNegatives() => Begin(new Config
    {
        outName = "dataset_negatives",
        trainSeeds = new[] { 111, 112, 113, 114, 115, 116 },
        valSeeds = new[] { 211 },
        framesPerSeed = 150,
        emptyFraction = 1f,
        debrisNegatives = true,
    });

    [MenuItem("SAR/Cancel Training Data")]
    static void CancelMenu()
    {
        if (_job != null) _job.cancel = true;
    }

    // ───────────────────────── 작업 진행 (에디터 업데이트마다 조금씩) ─────────────────────────
    class Job
    {
        public Config cfg;
        public string outDir;
        public List<(int seed, string split)> queue = new List<(int, string)>();
        public int qi;
        public SeedRun run;
        public bool cancel;
        public DateTime start = DateTime.Now;
        public StreamWriter meta;
        public readonly Dictionary<string, int[]> totals = new Dictionary<string, int[]>(); // split → [이미지, 빈 장면, 박스]
        public readonly Dictionary<string, int> boxesByPose = new Dictionary<string, int>();
        public GPUResidentDrawerMode? savedDrawer;
    }

    static Job _job;

    static void Begin(Config cfg)
    {
        if (_job != null) { Debug.LogWarning("[SAR] 학습 데이터 생성이 이미 진행 중입니다."); return; }
        if (EditorApplication.isPlaying) { Debug.LogError("[SAR] Play를 멈춘 뒤 실행하세요."); return; }

        string outDir = Path.Combine(Directory.GetParent(Application.dataPath).FullName, "SARBridge", cfg.outName);
        if (Directory.Exists(outDir)) Directory.Delete(outDir, true);
        foreach (var kind in new[] { "images", "labels" })
        foreach (var split in new[] { "train", "val" })
            Directory.CreateDirectory(Path.Combine(outDir, kind, split));

        var job = new Job { cfg = cfg, outDir = outDir };
        foreach (int s in cfg.trainSeeds) job.queue.Add((s, "train"));
        foreach (int s in cfg.valSeeds) job.queue.Add((s, "val"));
        job.meta = new StreamWriter(Path.Combine(outDir, "meta.jsonl"), false, new UTF8Encoding(false));

        // GPU Resident Drawer는 같은 프레임 안에서 바꾼 재질·켜짐을 렌더링에 반영하지 않아 마스크가 틀어진다
        // (2026-11-26 확인: 가려짐이 무시되고 잔해가 사람 색으로 읽힘) → 생성하는 동안만 끔
        if (GraphicsSettings.currentRenderPipeline is UniversalRenderPipelineAsset urp &&
            urp.gpuResidentDrawerMode != GPUResidentDrawerMode.Disabled)
        {
            job.savedDrawer = urp.gpuResidentDrawerMode;
            urp.gpuResidentDrawerMode = GPUResidentDrawerMode.Disabled;
        }
        SarHumanBuilder.MixamoShareOverride = cfg.mixamoShare;
        _job = job;
        EditorApplication.update += Tick;
        Debug.Log($"[SAR] 학습 데이터 생성 시작: 도시 {job.queue.Count}개 x {cfg.framesPerSeed}장 → {outDir}");
    }

    static void Tick()
    {
        var job = _job;
        if (job == null) { EditorApplication.update -= Tick; return; }
        try
        {
            if (EditorApplication.isPlaying || EditorApplication.isCompiling) job.cancel = true;

            if (!job.cancel && job.run == null)
            {
                if (job.qi >= job.queue.Count) { Finish(false); return; }
                var (seed, split) = job.queue[job.qi];
                if (!SarCityBuilder.Build(seed, job.cfg.victimDensity)) { job.cancel = true; }
                else job.run = new SeedRun(job, seed, split);
                return;   // 도시 생성은 오래 걸리므로 이번 업데이트는 여기까지
            }

            if (!job.cancel)
            {
                job.run.Step(Batch);
                float done = (job.qi + (float)job.run.accepted / job.cfg.framesPerSeed) / job.queue.Count;
                var el = DateTime.Now - job.start;
                string eta = done > 0.02f ? $", 남은 시간 약 {TimeSpan.FromSeconds(el.TotalSeconds * (1 - done) / done):mm\\:ss}" : "";
                if (EditorUtility.DisplayCancelableProgressBar("SAR 학습 데이터",
                        $"도시 {job.qi + 1}/{job.queue.Count} (시드 {job.run.seed}, {job.run.split}) " +
                        $"{job.run.accepted}/{job.cfg.framesPerSeed}장{eta}", done))
                    job.cancel = true;

                if (job.run.Stalled)
                    Debug.LogWarning($"[SAR] 시드 {job.run.seed}: 쓸 만한 장면이 계속 안 나와 {job.run.accepted}장에서 다음 도시로 넘어갑니다");
                if (job.run.accepted >= job.cfg.framesPerSeed || job.run.Stalled)
                {
                    job.run.Log();
                    job.run.Dispose();
                    job.run = null;
                    job.qi++;
                }
            }

            if (job.cancel) Finish(true);
        }
        catch (Exception e)
        {
            Debug.LogException(e);
            Finish(true);
        }
    }

    static void Finish(bool cancelled)
    {
        var job = _job;
        _job = null;
        EditorApplication.update -= Tick;
        EditorUtility.ClearProgressBar();
        if (job == null) return;

        job.run?.Dispose();
        job.meta?.Dispose();
        if (job.savedDrawer.HasValue && GraphicsSettings.currentRenderPipeline is UniversalRenderPipelineAsset urp)
            urp.gpuResidentDrawerMode = job.savedDrawer.Value;
        SarHumanBuilder.MixamoShareOverride = null;
        WriteSummary(job, cancelled);

        var t = DateTime.Now - job.start;
        string counts = "";
        foreach (var kv in job.totals) counts += $" {kv.Key} {kv.Value[0]}장(빈 장면 {kv.Value[1]}, 박스 {kv.Value[2]})";
        if (cancelled) Debug.LogWarning($"[SAR] 학습 데이터 생성 취소됨 ({t:mm\\:ss}):{counts}");
        else Debug.Log($"[SAR] 학습 데이터 생성 완료 ({t:mm\\:ss}):{counts} → {job.outDir}");

        if (!EditorApplication.isPlaying && !EditorApplication.isCompiling) SarCityBuilder.Build();   // 기본 도시로 되돌림
    }

    static void WriteSummary(Job job, bool cancelled)
    {
        var sb = new StringBuilder();
        sb.Append("{\n");
        sb.Append($"  \"complete\": {(cancelled ? "false" : "true")},\n");
        sb.Append($"  \"created\": \"{DateTime.Now:yyyy-MM-ddTHH:mm:ss}\",\n");
        sb.Append($"  \"train_seeds\": [{string.Join(", ", job.cfg.trainSeeds)}],\n");
        sb.Append($"  \"val_seeds\": [{string.Join(", ", job.cfg.valSeeds)}],\n");
        sb.Append($"  \"frames_per_seed\": {job.cfg.framesPerSeed},\n");
        sb.Append($"  \"mixamo_share\": {job.cfg.mixamoShare.ToString(System.Globalization.CultureInfo.InvariantCulture)},\n");
        sb.Append($"  \"image_size\": [{W}, {H}],\n");
        sb.Append("  \"splits\": {");
        bool first = true;
        foreach (var kv in job.totals)
        {
            sb.Append(first ? "\n" : ",\n");
            first = false;
            sb.Append($"    \"{kv.Key}\": {{\"images\": {kv.Value[0]}, \"empty\": {kv.Value[1]}, \"boxes\": {kv.Value[2]}}}");
        }
        sb.Append("\n  },\n  \"boxes_by_pose\": {");
        first = true;
        foreach (var kv in job.boxesByPose)
        {
            sb.Append(first ? "" : ", ");
            first = false;
            sb.Append($"\"{kv.Key}\": {kv.Value}");
        }
        sb.Append("}\n}\n");
        File.WriteAllText(Path.Combine(job.outDir, "summary.json"), sb.ToString());
    }

    // ───────────────────────── 도시 하나에서 장면 만들기 ─────────────────────────
    class Person
    {
        public string name, pose;
        public bool indoor, buried;
        public Bounds bounds;
        public Vector3 forward;
        public int views;
        public Material idMat;
    }

    struct Shot
    {
        public Vector3 pos;
        public Quaternion rot;
        public float fov;
        public bool dusk, spot, post;
        public string mode;
        public int target;
        public byte[] jpg;
        // 마스크 통계 (사람별)
        public int[] vis, full;
        public RectInt[] box;
    }

    static readonly HashSet<string> DebrisNames = new HashSet<string> { "Chunk", "Rebar", "LeaningSlab", "Debris", "FallenPole", "BrokenSlab" };

    class SeedRun
    {
        public readonly int seed;
        public readonly string split;
        public int accepted, empties, discarded, boxes;
        int _sinceAccept;   // 마지막으로 저장한 뒤 시도한 장면 수
        public bool Stalled => _sinceAccept > 1500;

        readonly Job _job;
        readonly System.Random _rng;
        readonly int _emptyQuota;
        readonly List<Person> _people = new List<Person>();
        readonly List<Bounds> _buildings = new List<Bounds>();
        readonly List<Bounds> _debris = new List<Bounds>();    // 잔해 (debrisNegatives일 때 카메라가 겨냥)
        readonly Vector3[] _viewpoints;
        readonly float _area;
        readonly int _solidMask, _victimMask;

        // 렌더링
        readonly GameObject _camGo;
        readonly Camera _cam;
        readonly UniversalAdditionalCameraData _camData;
        readonly Light _spot;
        readonly RenderTexture _rgbRT, _maskRT;
        readonly Texture2D _rgbTex, _maskTex;
        readonly Material _black;
        readonly Dictionary<int, Material[]> _blackArrays = new Dictionary<int, Material[]>();

        // 마스크 모드용: 원래 재질 저장
        readonly Renderer[] _others;
        readonly Material[][] _othersMats;
        readonly bool[] _othersEnabled;
        readonly Renderer[] _victimRends;
        readonly Material[][] _victimMats;
        readonly Material[][] _victimIdMats;

        // 조명 기준값
        readonly Light _sun;
        readonly Color _ambSky, _ambEq, _ambGround;
        readonly float _skyExposure;
        readonly Material _sky;

        public SeedRun(Job job, int seed, string split)
        {
            _job = job;
            this.seed = seed;
            this.split = split;
            _rng = new System.Random(seed * 7919 + 13);
            _emptyQuota = Mathf.RoundToInt(job.cfg.framesPerSeed * job.cfg.emptyFraction);
            _victimMask = 1 << SurvivorTracker.VictimLayer;
            _solidMask = ~_victimMask & ~(1 << 2);   // 2 = Ignore Raycast

            Physics.SyncTransforms();

            // 조난자
            var people = GameObject.Find("People");
            if (people == null) throw new Exception("People 오브젝트가 없습니다");
            bool linear = QualitySettings.activeColorSpace == ColorSpace.Linear;
            var unlit = Shader.Find("Universal Render Pipeline/Unlit");
            var victimRends = new List<Renderer>();
            var victimIdMats = new List<Material[]>();
            foreach (Transform p in people.transform)
            {
                int id = _people.Count;
                if (id >= 62) { Debug.LogWarning("[SAR] 조난자가 62명을 넘어 나머지는 라벨에서 제외합니다"); break; }
                var parts = p.name.Split('_');
                var person = new Person
                {
                    name = p.name,
                    pose = parts.Length > 2 ? parts[2] : "Unknown",
                    indoor = p.name.Contains("_Indoor"),
                    buried = p.name.Contains("_Buried"),
                    forward = p.forward,
                    bounds = new Bounds(p.position, Vector3.zero),
                };
                // 사람 id → 색: R = (id+1)*4, G = 255 (사람 표시), B = 0. 선형 공간 값이 그대로 RT에 기록되게 보정. 읽을 때는 R/G 비율
                var c = new Color((id + 1) * 4 / 255f, 1f, 0f, 1f);
                person.idMat = new Material(unlit) { hideFlags = HideFlags.HideAndDontSave };
                person.idMat.SetColor("_BaseColor", linear ? c.gamma : c);
                foreach (var r in p.GetComponentsInChildren<Renderer>())
                {
                    person.bounds.Encapsulate(r.bounds);
                    victimRends.Add(r);
                    var arr = new Material[r.sharedMaterials.Length];
                    for (int k = 0; k < arr.Length; k++) arr[k] = person.idMat;
                    victimIdMats.Add(arr);
                }
                _people.Add(person);
            }
            _victimRends = victimRends.ToArray();
            _victimIdMats = victimIdMats.ToArray();
            _victimMats = new Material[_victimRends.Length][];
            for (int i = 0; i < _victimRends.Length; i++) _victimMats[i] = _victimRends[i].sharedMaterials;

            var victimSet = new HashSet<Renderer>(_victimRends);
            var others = new List<Renderer>();
            foreach (var r in Object.FindObjectsByType<Renderer>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
                if (!victimSet.Contains(r)) others.Add(r);
            _others = others.ToArray();
            _othersMats = new Material[_others.Length][];
            _othersEnabled = new bool[_others.Length];
            for (int i = 0; i < _others.Length; i++)
            {
                _othersMats[i] = _others[i].sharedMaterials;
                _othersEnabled[i] = _others[i].enabled;
            }

            // 건물 (실내 판정용: 실내에서는 위층 바닥에 카메라가 박히지 않게 낮게)
            var city = GameObject.Find("City");
            if (city != null)
                foreach (Transform t in city.transform)
                    if (t.name == "Building")
                    {
                        var b = new Bounds(t.position, Vector3.zero);
                        foreach (var r in t.GetComponentsInChildren<Renderer>()) b.Encapsulate(r.bounds);
                        _buildings.Add(b);
                    }

            // 잔해 (SarCityBuilder.ClutterNames와 같은 이름)
            if (job.cfg.debrisNegatives)
                foreach (var t in Object.FindObjectsByType<Transform>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
                    if (DebrisNames.Contains(t.name) && t.TryGetComponent<Renderer>(out var dr)) _debris.Add(dr.bounds);

            // 로봇 탐색 지점 = 실제 로봇이 서 있을 만한 곳
            var robot = Object.FindFirstObjectByType<RobotController>();
            var vps = new List<Vector3>();
            if (robot != null)
            {
                if (robot.perimeterViewpoints != null) vps.AddRange(robot.perimeterViewpoints);
                if (robot.interiorViewpoints != null) vps.AddRange(robot.interiorViewpoints);
                _area = robot.areaMax.x;
            }
            else _area = 70f;
            if (vps.Count == 0) vps.Add(Vector3.zero);
            _viewpoints = vps.ToArray();

            // 조명
            _sun = RenderSettings.sun;
            _ambSky = RenderSettings.ambientSkyColor;
            _ambEq = RenderSettings.ambientEquatorColor;
            _ambGround = RenderSettings.ambientGroundColor;
            _sky = RenderSettings.skybox;
            _skyExposure = _sky != null && _sky.HasProperty("_Exposure") ? _sky.GetFloat("_Exposure") : 1f;

            // 카메라 + 탐조등 (로봇과 같은 설정)
            _camGo = new GameObject("_DatasetCam") { hideFlags = HideFlags.HideAndDontSave };
            _cam = _camGo.AddComponent<Camera>();
            _cam.nearClipPlane = 0.05f;
            _cam.farClipPlane = 400f;
            _cam.enabled = false;
            _camData = _cam.GetUniversalAdditionalCameraData();
            var spotGo = new GameObject("_DatasetSpot") { hideFlags = HideFlags.HideAndDontSave };
            spotGo.transform.SetParent(_camGo.transform, false);
            spotGo.transform.localPosition = new Vector3(0, -0.11f, 0);
            _spot = spotGo.AddComponent<Light>();
            _spot.type = LightType.Spot;
            _spot.range = 45f;
            _spot.spotAngle = 50f;
            _spot.innerSpotAngle = 24f;
            _spot.intensity = 60f;
            _spot.color = new Color(1f, 0.98f, 0.94f);
            _spot.shadows = LightShadows.Soft;

            _rgbRT = new RenderTexture(W, H, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            _maskRT = new RenderTexture(W, H, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.Linear) { antiAliasing = 1 };
            _rgbTex = new Texture2D(W, H, TextureFormat.RGB24, false);
            _maskTex = new Texture2D(W, H, TextureFormat.RGBA32, false, true);
            _black = new Material(unlit) { hideFlags = HideFlags.HideAndDontSave };
            _black.SetColor("_BaseColor", Color.black);

            Debug.Log($"[SAR] 시드 {seed} ({split}): 조난자 {_people.Count}명, 건물 {_buildings.Count}채, 탐색 지점 {_viewpoints.Length}곳" +
                      (job.cfg.debrisNegatives ? $", 잔해 {_debris.Count}개" : ""));
        }

        float R(float a, float b) => a + (float)_rng.NextDouble() * (b - a);
        bool P(float p) => _rng.NextDouble() < p;

        // ── 한 묶음: RGB 먼저 전부 → 마스크 모드로 바꿔 가려짐 포함/제외 마스크 → 라벨 판정·저장 ──
        public void Step(int n)
        {
            int need = _job.cfg.framesPerSeed - accepted;
            n = Mathf.Min(n, need);
            if (n <= 0) return;

            var shots = new Shot[n];
            int made = 0;
            _sinceAccept += n;
            for (int i = 0; i < n; i++)
            {
                bool wantEmpty = PositivesFull();
                if (!SamplePose(wantEmpty, ref shots[made])) continue;
                Randomize(ref shots[made]);
                RenderRgb(ref shots[made]);
                made++;
            }
            if (made == 0) return;

            EnterMaskMode();
            try
            {
                for (int i = 0; i < made; i++) RenderMask(ref shots[i], true);
                for (int i = 0; i < _others.Length; i++) if (_others[i] != null) _others[i].enabled = false;
                for (int i = 0; i < made; i++) RenderMask(ref shots[i], false);
            }
            finally { ExitMaskMode(); }

            for (int i = 0; i < made; i++) Save(ref shots[i]);
        }

        bool PositivesFull() => accepted - empties >= _job.cfg.framesPerSeed - _emptyQuota;

        // ── 카메라 위치 ──
        bool SamplePose(bool wantEmpty, ref Shot s)
        {
            s.fov = R(62f, 78f);
            float vfov = s.fov, hfov = 2f * Mathf.Atan(Mathf.Tan(vfov * 0.5f * Mathf.Deg2Rad) * W / H) * Mathf.Rad2Deg;

            if (!wantEmpty && _people.Count > 0 && P(0.7f))
            {
                // 덜 찍힌 조난자를 우선
                int best = _rng.Next(_people.Count);
                for (int k = 0; k < 2; k++)
                {
                    int c = _rng.Next(_people.Count);
                    if (_people[c].views < _people[best].views) best = c;
                }
                var person = _people[best];
                var center = person.bounds.center;
                for (int tries = 0; tries < 40; tries++)
                {
                    float d = Mathf.Exp(R(Mathf.Log(2.5f), Mathf.Log(30f)));
                    float yaw = Mathf.Atan2(person.forward.x, person.forward.z) * Mathf.Rad2Deg +
                                (P(0.6f) ? R(-80f, 80f) : R(-180f, 180f));
                    var dir = Quaternion.Euler(0, yaw, 0) * Vector3.forward;
                    if (!EyeAt(center + dir * d, out var eye)) continue;
                    var look = Quaternion.LookRotation(center - eye);
                    s.rot = look * Quaternion.Euler(R(-0.3f, 0.3f) * vfov, R(-0.38f, 0.38f) * hfov, 0) * Quaternion.Euler(0, 0, R(-3f, 3f));
                    s.pos = eye;
                    s.mode = "target";
                    s.target = best;
                    person.views++;
                    return true;
                }
            }

            // 잔해 겨냥 (사람 없는 장면 전용): 누운 사람처럼 보이는 납작한 판·덩어리를 여러 거리·각도에서
            if (wantEmpty && _job.cfg.debrisNegatives && _debris.Count > 0 && P(0.75f))
            {
                for (int tries = 0; tries < 40; tries++)
                {
                    var center = _debris[_rng.Next(_debris.Count)].center;
                    float d = Mathf.Exp(R(Mathf.Log(2.5f), Mathf.Log(25f)));
                    var dir = Quaternion.Euler(0, R(0f, 360f), 0) * Vector3.forward;
                    if (!EyeAt(center + dir * d, out var eye)) continue;
                    var look = Quaternion.LookRotation(center - eye);
                    s.rot = look * Quaternion.Euler(R(-0.3f, 0.3f) * vfov, R(-0.38f, 0.38f) * hfov, 0) * Quaternion.Euler(0, 0, R(-3f, 3f));
                    s.pos = eye;
                    s.mode = "debris";
                    s.target = -1;
                    return true;
                }
            }

            for (int tries = 0; tries < 40; tries++)
            {
                var vp = _viewpoints[_rng.Next(_viewpoints.Length)] + new Vector3(R(-4f, 4f), 0, R(-4f, 4f));
                if (!EyeAt(vp, out var eye)) continue;
                s.pos = eye;
                s.rot = Quaternion.Euler(R(-6f, 18f), R(0f, 360f), R(-3f, 3f));
                s.mode = "wander";
                s.target = -1;
                return true;
            }
            return false;
        }

        // 바닥 위 로봇 눈높이 위치. 벽·잔해·사람 안이면 false
        bool EyeAt(Vector3 p, out Vector3 eye)
        {
            eye = default;
            if (Mathf.Abs(p.x) > _area || Mathf.Abs(p.z) > _area) return false;
            if (!Physics.Raycast(new Vector3(p.x, 40f, p.z), Vector3.down, out var hit, 80f, _solidMask)) return false;
            if (hit.point.y > 1.8f) return false;                // 기둥 위·큰 잔해 더미 꼭대기
            bool indoor = Near(hit.point, -0.3f);
            bool high = !indoor && !Near(hit.point, 1.5f) && P(0.2f);
            eye = hit.point + Vector3.up * (high ? R(2f, 4f) : R(1.2f, 1.6f));
            if (Physics.CheckSphere(eye, 0.35f, _solidMask)) return false;
            if (Physics.CheckCapsule(hit.point + Vector3.up * 0.45f, eye, 0.3f, _solidMask)) return false;
            if (Physics.CheckSphere(eye, 0.8f, _victimMask)) return false;
            return true;
        }

        bool Near(Vector3 p, float margin)
        {
            foreach (var b in _buildings)
                if (p.x > b.min.x - margin && p.x < b.max.x + margin && p.z > b.min.z - margin && p.z < b.max.z + margin)
                    return true;
            return false;
        }

        // ── 조명 무작위 ──
        void Randomize(ref Shot s)
        {
            s.dusk = P(0.18f);
            s.spot = s.dusk ? P(0.9f) : P(0.4f);
            s.post = P(0.2f);
            if (_sun != null)
            {
                _sun.transform.rotation = Quaternion.Euler(s.dusk ? R(2f, 12f) : R(12f, 70f), R(0f, 360f), 0);
                _sun.intensity = s.dusk ? R(0.05f, 0.3f) : R(0.5f, 1.6f);
                _sun.color = Color.Lerp(new Color(1f, 0.72f, 0.5f), new Color(1f, 0.97f, 0.93f), R(0f, 1f));
            }
            float amb = s.dusk ? R(0.2f, 0.45f) : R(0.6f, 1.3f);
            RenderSettings.ambientSkyColor = _ambSky * amb;
            RenderSettings.ambientEquatorColor = _ambEq * amb;
            RenderSettings.ambientGroundColor = _ambGround * amb;
            RenderSettings.fogDensity = s.dusk ? R(0.006f, 0.025f) : R(0.002f, 0.02f);
            if (_sky != null && _sky.HasProperty("_Exposure"))
                _sky.SetFloat("_Exposure", _skyExposure * (s.dusk ? R(0.15f, 0.35f) : R(0.7f, 1.2f)));
        }

        void Place(in Shot s)
        {
            _camGo.transform.SetPositionAndRotation(s.pos, s.rot);
            _cam.fieldOfView = s.fov;
        }

        void RenderRgb(ref Shot s)
        {
            Place(s);
            _spot.enabled = s.spot;
            _cam.targetTexture = _rgbRT;
            _cam.clearFlags = CameraClearFlags.Skybox;
            _cam.allowHDR = true;
            _camData.renderPostProcessing = s.post;
            _camData.renderShadows = true;
            _cam.Render();
            RenderTexture.active = _rgbRT;
            _rgbTex.ReadPixels(new Rect(0, 0, W, H), 0, 0);
            _rgbTex.Apply(false);
            RenderTexture.active = null;
            s.jpg = _rgbTex.EncodeToJPG(92);
        }

        // ── 마스크 ──
        bool _fog;

        void EnterMaskMode()
        {
            _fog = RenderSettings.fog;
            RenderSettings.fog = false;          // URP Unlit도 안개를 섞으므로 끔
            _spot.enabled = false;
            _cam.targetTexture = _maskRT;
            _cam.clearFlags = CameraClearFlags.SolidColor;
            _cam.backgroundColor = Color.black;
            _cam.allowHDR = false;
            _cam.allowMSAA = false;
            _camData.renderPostProcessing = false;
            _camData.renderShadows = false;
            _camData.antialiasing = AntialiasingMode.None;
            for (int i = 0; i < _others.Length; i++)
            {
                var r = _others[i];
                if (r == null) continue;
                if (r is ParticleSystemRenderer || r is TrailRenderer || r is LineRenderer) { r.enabled = false; continue; }   // 연기·불꽃은 가림으로 치지 않음
                r.sharedMaterials = BlackArray(_othersMats[i].Length);
            }
            for (int i = 0; i < _victimRends.Length; i++) _victimRends[i].sharedMaterials = _victimIdMats[i];
        }

        void ExitMaskMode()
        {
            for (int i = 0; i < _others.Length; i++)
            {
                var r = _others[i];
                if (r == null) continue;
                r.sharedMaterials = _othersMats[i];
                r.enabled = _othersEnabled[i];
            }
            for (int i = 0; i < _victimRends.Length; i++) _victimRends[i].sharedMaterials = _victimMats[i];
            RenderSettings.fog = _fog;
            _cam.allowMSAA = true;
        }

        Material[] BlackArray(int n)
        {
            if (!_blackArrays.TryGetValue(n, out var a))
            {
                a = new Material[n];
                for (int k = 0; k < n; k++) a[k] = _black;
                _blackArrays[n] = a;
            }
            return a;
        }

        // occluded = true: 다른 물체에 가려진 상태 그대로 (보이는 픽셀), false: 사람만 (전체 픽셀)
        void RenderMask(ref Shot s, bool occluded)
        {
            Place(s);
            _cam.Render();
            RenderTexture.active = _maskRT;
            _maskTex.ReadPixels(new Rect(0, 0, W, H), 0, 0);
            _maskTex.Apply(false);
            RenderTexture.active = null;
            var px = _maskTex.GetPixels32();

            int n = _people.Count;
            var count = new int[n];
            var minX = new int[n]; var minY = new int[n]; var maxX = new int[n]; var maxY = new int[n];
            for (int i = 0; i < n; i++) { minX[i] = minY[i] = int.MaxValue; maxX[i] = maxY[i] = -1; }
            int bad = 0;   // 검정도 사람 색도 아닌 픽셀 (경계의 섞인 색 몇 개는 정상)
            for (int row = 0; row < H; row++)
            {
                int y = H - 1 - row;              // ReadPixels는 아래쪽 행부터
                int o = row * W;
                for (int x = 0; x < W; x++)
                {
                    var c = px[o + x];
                    if (c.g < 128)
                    {
                        if (c.r > 6 || c.g > 6 || c.b > 6) bad++;
                        continue;
                    }
                    // SSAO(렌더러 기능)가 Unlit 색도 어둡게 하므로 R 값 대신 R/G 비율로 번호를 읽는다 (어두워져도 비율은 같음)
                    float code = c.r * 255f / c.g;
                    int id = Mathf.RoundToInt(code / 4f) - 1;
                    if (id < 0 || id >= n || c.b > 6 || Mathf.Abs(code - (id + 1) * 4) > 1.5f) { bad++; continue; }
                    count[id]++;
                    if (x < minX[id]) minX[id] = x;
                    if (x > maxX[id]) maxX[id] = x;
                    if (y < minY[id]) minY[id] = y;
                    if (y > maxY[id]) maxY[id] = y;
                }
            }
            if (bad > W * H / 500)   // 0.2% 넘게 이상하면 라벨을 믿을 수 없으므로 중단
            {
                File.WriteAllBytes(Path.Combine(_job.outDir, "mask_error.png"), _maskTex.EncodeToPNG());
                File.WriteAllBytes(Path.Combine(_job.outDir, "mask_error_rgb.jpg"), s.jpg);
                throw new Exception($"마스크 이상: 사람·검정이 아닌 픽셀 {bad}개 ({(occluded ? "가려짐 포함" : "사람만")} 패스). " +
                                    "다른 물체의 재질 교체가 렌더링에 반영되지 않았습니다. (mask_error.png 참고)");
            }
            if (occluded)
            {
                s.vis = count;
                s.box = new RectInt[n];
                for (int i = 0; i < n; i++)
                    if (count[i] > 0) s.box[i] = new RectInt(minX[i], minY[i], maxX[i] - minX[i] + 1, maxY[i] - minY[i] + 1);
            }
            else s.full = count;
        }

        // ── 라벨 판정·저장 ──
        void Save(ref Shot s)
        {
            int n = _people.Count;
            var labeled = new bool[n];
            int nLabels = 0;
            bool ambiguous = false;
            for (int i = 0; i < n; i++)
            {
                if (s.vis[i] == 0) continue;
                float ratio = s.vis[i] / (float)Mathf.Max(s.full[i], 1);
                var b = s.box[i];
                if (b.height >= MinBoxH && b.width >= MinBoxW && (ratio >= MinVisibleRatio || s.vis[i] >= MinVisiblePixels))
                {
                    labeled[i] = true;
                    nLabels++;
                }
                else if (s.vis[i] >= AmbiguousPixels) ambiguous = true;
            }

            bool empty = nLabels == 0;
            if (ambiguous || (empty && empties >= _emptyQuota) || (!empty && PositivesFull()))
            {
                discarded++;
                return;
            }

            string name = $"s{seed}_{accepted:0000}";
            string imgPath = Path.Combine(_job.outDir, "images", split, name + ".jpg");
            string lblPath = Path.Combine(_job.outDir, "labels", split, name + ".txt");
            File.WriteAllBytes(imgPath, s.jpg);

            var lbl = new StringBuilder();
            var meta = new StringBuilder();
            var ci = CultureInfo.InvariantCulture;
            meta.Append($"{{\"image\": \"{split}/{name}.jpg\", \"seed\": {seed}, \"split\": \"{split}\", \"mode\": \"{s.mode}\", ");
            meta.Append(string.Format(ci, "\"fov\": {0:0.0}, \"cam_h\": {1:0.00}, \"dusk\": {2}, \"spot\": {3}, \"post\": {4}, \"persons\": [",
                s.fov, s.pos.y, s.dusk ? "true" : "false", s.spot ? "true" : "false", s.post ? "true" : "false"));
            bool firstP = true;
            for (int i = 0; i < n; i++)
            {
                if (s.vis[i] == 0) continue;
                var p = _people[i];
                var b = s.box[i];
                if (labeled[i])
                {
                    lbl.AppendLine(string.Format(ci, "0 {0:0.000000} {1:0.000000} {2:0.000000} {3:0.000000}",
                        (b.x + b.width * 0.5f) / W, (b.y + b.height * 0.5f) / H, (float)b.width / W, (float)b.height / H));
                    boxes++;
                    _job.boxesByPose.TryGetValue(p.pose, out int c);
                    _job.boxesByPose[p.pose] = c + 1;
                }
                meta.Append(firstP ? "" : ", ");
                firstP = false;
                meta.Append(string.Format(ci,
                    "{{\"name\": \"{0}\", \"pose\": \"{1}\", \"indoor\": {2}, \"buried\": {3}, \"dist\": {4:0.0}, \"vis\": {5:0.000}, \"px\": {6}, \"box\": [{7}, {8}, {9}, {10}], \"labeled\": {11}}}",
                    p.name, p.pose, p.indoor ? "true" : "false", p.buried ? "true" : "false",
                    Vector3.Distance(s.pos, p.bounds.center), Mathf.Min(1f, s.vis[i] / (float)Mathf.Max(s.full[i], 1)), s.vis[i],
                    b.x, b.y, b.x + b.width, b.y + b.height, labeled[i] ? "true" : "false"));
            }
            meta.Append("]}");
            File.WriteAllText(lblPath, lbl.ToString());
            _job.meta.WriteLine(meta.ToString());

            accepted++;
            _sinceAccept = 0;
            if (empty) empties++;
            if (!_job.totals.TryGetValue(split, out var t)) _job.totals[split] = t = new int[3];
            t[0]++;
            if (empty) t[1]++;
            t[2] += nLabels;
        }

        public void Log() =>
            Debug.Log($"[SAR] 시드 {seed} ({split}) 완료: {accepted}장 (빈 장면 {empties}, 박스 {boxes}, 버림 {discarded})");

        public void Dispose()
        {
            // 하늘 재질은 에셋이라 바꾼 값을 되돌림 (해·주변광은 도시를 다시 만들 때 새로 설정됨)
            if (_sky != null && _sky.HasProperty("_Exposure")) _sky.SetFloat("_Exposure", _skyExposure);
            RenderSettings.ambientSkyColor = _ambSky;
            RenderSettings.ambientEquatorColor = _ambEq;
            RenderSettings.ambientGroundColor = _ambGround;
            if (_camGo != null) Object.DestroyImmediate(_camGo);
            if (_rgbRT != null) _rgbRT.Release();
            if (_maskRT != null) _maskRT.Release();
            Object.DestroyImmediate(_rgbTex);
            Object.DestroyImmediate(_maskTex);
            Object.DestroyImmediate(_black);
            foreach (var p in _people) Object.DestroyImmediate(p.idMat);
        }
    }
}
