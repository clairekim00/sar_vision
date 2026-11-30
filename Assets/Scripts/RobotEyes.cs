// 로봇 센서 헤드 앞면 (Play 시작 때 조립, 씬은 그대로):
//   가운데 메인 카메라(크롬 테 + 코팅 유리 렌즈) + 렌즈를 둘러싼 LED 조명 링,
//   한쪽에 열화상 카메라(게르마늄 렌즈), 다른 쪽에 스테레오 깊이 센서(렌즈 2개 + 적외선 발광부), 상태 LED.
//   상태 표시: 탐색 중 = 흰 링 + 초록 상태 LED 깜빡 / 발견·주시 = 링·상태 LED 빨강 (깜빡이지 않음). 몸의 LED 띠는 은은한 흰빛
// 2026-11-30: 만화 눈 → LED 눈 바이저 → 실제 장비 같은 센서 헤드 (사용자 요청 "로봇을 실사처럼").
// 예전 눈(eyes/pupils/irises)은 숨기고, 홍채 재질을 발광 재질 원본으로 쓴다.
// 로봇 카메라(RobotCamera, 얼굴 앞 z 0.23)보다 뒤(z ≤ 0.22)에만 부품을 두고 충돌체를 지워 영상·깊이 측정에 영향 없음.

using System.Collections.Generic;
using UnityEngine;

public class RobotEyes : MonoBehaviour
{
    public Transform[] eyes;        // 예전 눈 (숨김)
    public Transform[] pupils;
    public Renderer[] irises;       // 발광 재질 원본
    public RobotController robot;

    public Color searchColor = new Color(0.2f, 0.85f, 1f);     // 몸의 LED 띠 (탐색)
    public Color detectColor = new Color(1f, 0.12f, 0.08f);    // 발견
    public Color ringColor = new Color(0.85f, 0.93f, 1f);      // 렌즈 조명 링 (탐색): 차가운 흰빛
    public float glow = 1.6f;
    public float pupilRange = 0.025f;

    public bool Detected { get; private set; }

    static readonly string[] BodyLeds = { "HeadLED", "FrontLED", "SkirtLED", "LidarRing" };
    const float CamY = 0.03f;       // RobotCamera 높이 (머리 기준)

    MaterialPropertyBlock _mpb;
    readonly List<Renderer> _ring = new List<Renderer>();
    readonly List<Renderer> _bodyLeds = new List<Renderer>();
    Renderer _status, _beacon;
    Light _ringLight;
    float _detectTimer, _hot;
    bool _built;

    void Start()
    {
        _mpb = new MaterialPropertyBlock();
        BuildHead();
    }

    /// <summary>사람을 발견했을 때 호출. hold초 동안 빨간 표시 유지.</summary>
    public void SetDetected(bool detected, float hold = 1.5f)
    {
        if (detected) _detectTimer = Mathf.Max(_detectTimer, hold);
        Detected = detected;
    }

    // ───────────────────────── 조립 ─────────────────────────

    void BuildHead()
    {
        Transform head = eyes != null && eyes.Length > 0 && eyes[0] != null ? eyes[0].parent : null;
        Material emissive = irises != null && irises.Length > 0 && irises[0] != null ? irises[0].sharedMaterial : null;
        if (head == null || emissive == null) { Debug.LogWarning("[SAR] RobotEyes: 머리나 발광 재질이 없어 센서 헤드를 만들지 못함"); return; }
        foreach (var e in eyes) if (e != null) e.gameObject.SetActive(false);

        var housing = Lit(emissive, "SensorHousing", new Color(0.06f, 0.065f, 0.07f), 0.45f, 0.6f);     // 무광 검정 알루미늄
        var chrome = Lit(emissive, "SensorChrome", new Color(0.75f, 0.76f, 0.78f), 0.9f, 1f);
        var glass = Lit(emissive, "SensorGlass", new Color(0.02f, 0.03f, 0.05f), 0.98f, 0.2f);          // 반사 방지 코팅 유리
        var germanium = Lit(emissive, "ThermalLens", new Color(0.09f, 0.08f, 0.11f), 0.95f, 0.7f);      // 게르마늄: 짙은 회색에 보랏빛 반사
        var ledMat = new Material(emissive) { name = "SensorLED" };

        Vector3 Z(float x, float y, float z) => new Vector3(x, y, z);
        var rot = Quaternion.Euler(90, 0, 0);   // 원기둥 축을 앞(z)으로

        // 메인 카메라: 하우징 → 크롬 테 → 렌즈 유리 → 안쪽 조리개 반사
        Part(PrimitiveType.Cylinder, head, Z(0, CamY, 0.196f), Z(0.13f, 0.014f, 0.13f), housing, "MainCamHousing", rot);
        Part(PrimitiveType.Cylinder, head, Z(0, CamY, 0.211f), Z(0.088f, 0.004f, 0.088f), chrome, "MainCamBezel", rot);
        Part(PrimitiveType.Cylinder, head, Z(0, CamY, 0.2145f), Z(0.074f, 0.003f, 0.074f), glass, "MainCamLens", rot);
        Part(PrimitiveType.Sphere, head, Z(0.012f, CamY + 0.012f, 0.2175f), Z(0.014f, 0.014f, 0.003f), chrome, "LensGlint");

        // LED 조명 링: 렌즈 둘레 16개
        for (int i = 0; i < 16; i++)
        {
            float a = i / 16f * Mathf.PI * 2f;
            _ring.Add(Part(PrimitiveType.Sphere, head, Z(Mathf.Cos(a) * 0.054f, CamY + Mathf.Sin(a) * 0.054f, 0.211f),
                           Z(0.011f, 0.011f, 0.006f), ledMat, "RingLED"));
        }

        // 열화상 카메라 (로봇 왼쪽 = 머리 +x 쪽)
        Part(PrimitiveType.Cube, head, Z(0.155f, CamY - 0.005f, 0.2f), Z(0.085f, 0.075f, 0.03f), housing, "ThermalHousing");
        Part(PrimitiveType.Cylinder, head, Z(0.155f, CamY - 0.005f, 0.2155f), Z(0.048f, 0.003f, 0.048f), chrome, "ThermalBezel", rot);
        Part(PrimitiveType.Cylinder, head, Z(0.155f, CamY - 0.005f, 0.218f), Z(0.04f, 0.002f, 0.04f), germanium, "ThermalLens", rot);

        // 스테레오 깊이 센서 (로봇 오른쪽): 가로 막대 + 렌즈 2개 + 가운데 적외선 발광부
        Part(PrimitiveType.Cube, head, Z(-0.155f, CamY - 0.005f, 0.2f), Z(0.1f, 0.032f, 0.026f), housing, "DepthBar");
        foreach (float dx in new[] { -0.035f, 0.035f })
            Part(PrimitiveType.Cylinder, head, Z(-0.155f + dx, CamY - 0.005f, 0.2135f), Z(0.018f, 0.002f, 0.018f), glass, "DepthLens", rot);
        var ir = Part(PrimitiveType.Cylinder, head, Z(-0.155f, CamY - 0.005f, 0.2135f), Z(0.012f, 0.002f, 0.012f), ledMat, "DepthIR", rot);
        SetGlow(ir, new Color(0.5f, 0.05f, 0.05f), 0.6f);   // 적외선 발광부: 희미한 어두운 빨강

        // 상태 LED (오른쪽 위 작은 점)
        _status = Part(PrimitiveType.Sphere, head, Z(-0.2f, CamY + 0.06f, 0.198f), Z(0.012f, 0.012f, 0.006f), ledMat, "StatusLED");

        // 링 조명: 얼굴 앞을 은은하게 (사거리 0.8 m — 탐지 영상에는 영향 없음)
        var lg = new GameObject("RingGlow");
        lg.transform.SetParent(head, false);
        lg.transform.localPosition = Z(0, CamY, 0.26f);
        _ringLight = lg.AddComponent<Light>();
        _ringLight.type = LightType.Point;
        _ringLight.range = 0.8f;
        _ringLight.intensity = 0.4f;
        _ringLight.shadows = LightShadows.None;

        foreach (var r in transform.GetComponentsInChildren<Renderer>(true))
        {
            if (System.Array.IndexOf(BodyLeds, r.name) >= 0) _bodyLeds.Add(r);
            else if (r.name == "Beacon") _beacon = r;
        }
        _built = true;
    }

    static Material Lit(Material template, string name, Color c, float smooth, float metal)
    {
        var m = new Material(template) { name = name };
        m.DisableKeyword("_EMISSION");
        m.SetColor("_BaseColor", c);
        m.SetColor("_EmissionColor", Color.black);
        if (m.HasProperty("_Smoothness")) m.SetFloat("_Smoothness", smooth);
        if (m.HasProperty("_Metallic")) m.SetFloat("_Metallic", metal);
        return m;
    }

    static Renderer Part(PrimitiveType type, Transform parent, Vector3 pos, Vector3 scale, Material mat, string name, Quaternion? rot = null)
    {
        var go = GameObject.CreatePrimitive(type);
        go.name = name;
        var col = go.GetComponent<Collider>();
        if (col != null) Destroy(col);
        go.transform.SetParent(parent, false);
        go.transform.localPosition = pos;
        go.transform.localRotation = rot ?? Quaternion.identity;
        go.transform.localScale = scale;
        var r = go.GetComponent<Renderer>();
        r.sharedMaterial = mat;
        r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        return r;
    }

    void SetGlow(Renderer r, Color c, float intensity)
    {
        if (r == null) return;
        if (_mpb == null) _mpb = new MaterialPropertyBlock();
        r.GetPropertyBlock(_mpb);
        _mpb.SetColor("_BaseColor", c);
        _mpb.SetColor("_EmissionColor", c * intensity);
        r.SetPropertyBlock(_mpb);
    }

    // ───────────────────────── 상태 표시 ─────────────────────────

    void Update()
    {
        if (!_built) return;
        float dt = Time.deltaTime, now = Time.time;
        if (_detectTimer > 0f) { _detectTimer -= dt; if (_detectTimer <= 0f) Detected = false; }
        bool hot = Detected || (robot != null && robot.Focusing);
        _hot = Mathf.MoveTowards(_hot, hot ? 1f : 0f, dt * 8f);

        // 2026-11-30: "너무 게임처럼 보임" → 실제 장비처럼 일정한 조명. 숨쉬기·도는 점·빠른 점멸·시안 띠 없앰.
        // 링: 흰 조명등으로 일정하게 켜짐, 발견하면 빨강으로 (깜빡이지 않음)
        Color ring = Color.Lerp(ringColor, detectColor, _hot);
        foreach (var r in _ring) SetGlow(r, ring, glow * 0.9f);

        // 상태 LED: 탐색 = 초록 1초마다 짧게 깜빡, 발견 = 빨강 켜짐
        bool blink = Mathf.Repeat(now, 1f) < 0.12f;
        SetGlow(_status, hot ? detectColor : new Color(0.2f, 1f, 0.3f), hot || blink ? glow * 1.2f : 0.05f);

        // 몸의 LED 띠: 은은한 흰 표시등 (상태와 무관), 라이다 링은 끔 (실제 라이다는 빛나지 않음)
        foreach (var r in _bodyLeds)
            SetGlow(r, r.name == "LidarRing" ? new Color(0.03f, 0.03f, 0.035f) : new Color(0.9f, 0.93f, 1f), r.name == "LidarRing" ? 0f : 0.35f);

        // 후방 경광등: 1초에 한 번 짧게 번쩍 (계속 켜진 주황 → 실제 경광등처럼)
        if (_beacon != null) SetGlow(_beacon, new Color(1f, 0.55f, 0.1f), Mathf.Repeat(now, 1f) < 0.08f ? 3f : 0.05f);

        _ringLight.color = ring;
        _ringLight.intensity = 0.3f;
    }
}
