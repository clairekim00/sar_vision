// 구조대: 생존자 위치를 받으면 구조 기지에서 구급차를 출동시켜 도로를 따라 이동한다.
//
//   RescueDispatcher : 출동 명령 → 도로망 경로 계산 → 구급차 생성
//   RescueVehicle    : 경로 주행, 경광등 점멸, 도착 시 구조대원 하차
//   AmbulanceFactory : 구급차·구조대원 모델 생성 (에디터/런타임 공용)

using System;
using System.Collections.Generic;
using UnityEngine;

public static class AmbulanceFactory
{
    static readonly Dictionary<string, Material> Cache = new Dictionary<string, Material>();

    public static Material Mat(Color c, float smooth = 0.4f, Color? emission = null)
    {
        string key = $"{c}{smooth}{emission}";
        if (Cache.TryGetValue(key, out var m) && m != null) return m;
        m = new Material(Shader.Find("Universal Render Pipeline/Lit"));
        m.SetColor("_BaseColor", c);
        m.SetFloat("_Smoothness", smooth);
        if (emission.HasValue)
        {
            m.EnableKeyword("_EMISSION");
            m.SetColor("_EmissionColor", emission.Value);
        }
        Cache[key] = m;
        return m;
    }

    static GameObject Box(Transform p, Vector3 pos, Vector3 size, Material m, string name)
    {
        var g = GameObject.CreatePrimitive(PrimitiveType.Cube);
        g.name = name;
        UnityEngine.Object.DestroyImmediate(g.GetComponent<Collider>());
        g.transform.SetParent(p, false);
        g.transform.localPosition = pos;
        g.transform.localScale = size;
        g.GetComponent<Renderer>().sharedMaterial = m;
        return g;
    }

    /// <summary>구급차. 원점 = 바닥 중앙, 정면 = +z. lights[0]=빨강, lights[1]=파랑 경광등.</summary>
    public static GameObject Ambulance(Transform parent, out Light[] lights, out Renderer[] beacons)
    {
        var white = Mat(new Color(0.92f, 0.92f, 0.9f), 0.6f);
        var red = Mat(new Color(0.8f, 0.05f, 0.05f), 0.5f);
        var dark = Mat(new Color(0.08f, 0.08f, 0.09f), 0.3f);
        var glass = Mat(new Color(0.15f, 0.2f, 0.25f), 0.9f);
        var redLamp = Mat(new Color(1f, 0.1f, 0.1f), 0.8f, new Color(2.5f, 0.1f, 0.1f));
        var blueLamp = Mat(new Color(0.1f, 0.3f, 1f), 0.8f, new Color(0.1f, 0.4f, 2.5f));

        var root = new GameObject("Ambulance");
        if (parent != null) root.transform.SetParent(parent, false);
        var t = root.transform;

        Box(t, new Vector3(0, 1.45f, -0.6f), new Vector3(2.1f, 2.1f, 3.6f), white, "Box");
        Box(t, new Vector3(0, 1.05f, 1.75f), new Vector3(2.0f, 1.3f, 1.3f), white, "Cab");
        Box(t, new Vector3(0, 1.4f, 2.41f), new Vector3(1.8f, 0.55f, 0.02f), glass, "Windshield");
        Box(t, new Vector3(0, 0.55f, 2.45f), new Vector3(2.0f, 0.35f, 0.1f), dark, "Bumper");
        // 빨간 줄무늬 + 적십자
        Box(t, new Vector3(0, 1.0f, 0.4f), new Vector3(2.12f, 0.18f, 5.6f), red, "Stripe");
        for (int s = -1; s <= 1; s += 2)
        {
            Box(t, new Vector3(s * 1.06f, 1.75f, -0.6f), new Vector3(0.02f, 0.8f, 0.25f), red, "CrossV");
            Box(t, new Vector3(s * 1.06f, 1.75f, -0.6f), new Vector3(0.02f, 0.25f, 0.8f), red, "CrossH");
        }
        Box(t, new Vector3(0, 1.75f, -2.41f), new Vector3(0.7f, 0.22f, 0.02f), red, "BackCrossH");
        Box(t, new Vector3(0, 1.75f, -2.41f), new Vector3(0.22f, 0.7f, 0.02f), red, "BackCrossV");
        // 바퀴
        for (int i = 0; i < 4; i++)
        {
            var w = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            UnityEngine.Object.DestroyImmediate(w.GetComponent<Collider>());
            w.name = "Wheel";
            w.transform.SetParent(t, false);
            w.transform.localPosition = new Vector3(i % 2 == 0 ? 0.95f : -0.95f, 0.42f, i < 2 ? 1.7f : -1.5f);
            w.transform.localRotation = Quaternion.Euler(0, 0, 90);
            w.transform.localScale = new Vector3(0.84f, 0.15f, 0.84f);
            w.GetComponent<Renderer>().sharedMaterial = dark;
        }
        // 경광등
        var r = Box(t, new Vector3(0.45f, 1.82f, 1.75f), new Vector3(0.6f, 0.16f, 0.3f), redLamp, "BeaconRed");
        var b = Box(t, new Vector3(-0.45f, 1.82f, 1.75f), new Vector3(0.6f, 0.16f, 0.3f), blueLamp, "BeaconBlue");
        beacons = new[] { r.GetComponent<Renderer>(), b.GetComponent<Renderer>() };
        lights = new Light[2];
        for (int i = 0; i < 2; i++)
        {
            var lg = new GameObject(i == 0 ? "RedLight" : "BlueLight");
            lg.transform.SetParent(t, false);
            lg.transform.localPosition = new Vector3(i == 0 ? 0.45f : -0.45f, 2.2f, 1.75f);
            var l = lg.AddComponent<Light>();
            l.type = LightType.Point;
            l.range = 14f;
            l.intensity = 5f;
            l.color = i == 0 ? new Color(1f, 0.1f, 0.1f) : new Color(0.15f, 0.35f, 1f);
            lights[i] = l;
        }
        return root;
    }

    /// <summary>주황 구조복 구조대원 (서 있는 자세, 원점 = 발).</summary>
    public static GameObject Rescuer(Transform parent)
    {
        var suit = Mat(new Color(0.95f, 0.45f, 0.05f), 0.3f);
        var reflect = Mat(new Color(0.9f, 0.9f, 0.6f), 0.8f, new Color(0.4f, 0.4f, 0.25f));
        var helmet = Mat(new Color(0.95f, 0.95f, 0.95f), 0.7f);
        var skin = Mat(new Color(0.85f, 0.65f, 0.5f), 0.3f);
        var dark = Mat(new Color(0.1f, 0.1f, 0.1f), 0.3f);

        var root = new GameObject("Rescuer");
        if (parent != null) root.transform.SetParent(parent, false);
        var t = root.transform;
        GameObject P(PrimitiveType type, Vector3 pos, Vector3 scale, Material m)
        {
            var g = GameObject.CreatePrimitive(type);
            UnityEngine.Object.DestroyImmediate(g.GetComponent<Collider>());
            g.transform.SetParent(t, false);
            g.transform.localPosition = pos;
            g.transform.localScale = scale;
            g.GetComponent<Renderer>().sharedMaterial = m;
            return g;
        }
        P(PrimitiveType.Capsule, new Vector3(0.1f, 0.45f, 0), new Vector3(0.16f, 0.45f, 0.16f), suit);
        P(PrimitiveType.Capsule, new Vector3(-0.1f, 0.45f, 0), new Vector3(0.16f, 0.45f, 0.16f), suit);
        P(PrimitiveType.Capsule, new Vector3(0, 1.22f, 0), new Vector3(0.4f, 0.35f, 0.25f), suit);
        P(PrimitiveType.Cube, new Vector3(0, 1.2f, 0.0f), new Vector3(0.41f, 0.06f, 0.26f), reflect);
        P(PrimitiveType.Capsule, new Vector3(0.26f, 1.15f, 0), new Vector3(0.11f, 0.32f, 0.11f), suit);
        P(PrimitiveType.Capsule, new Vector3(-0.26f, 1.15f, 0), new Vector3(0.11f, 0.32f, 0.11f), suit);
        P(PrimitiveType.Sphere, new Vector3(0, 1.68f, 0), new Vector3(0.2f, 0.23f, 0.21f), skin);
        P(PrimitiveType.Sphere, new Vector3(0, 1.75f, 0), new Vector3(0.25f, 0.18f, 0.27f), helmet);
        P(PrimitiveType.Cube, new Vector3(0, 0.04f, 0.04f), new Vector3(0.3f, 0.08f, 0.26f), dark);
        return root;
    }
}

public class RescueVehicle : MonoBehaviour
{
    public static readonly List<RescueVehicle> All = new List<RescueVehicle>();
    /// <summary>현장에 내린 구조대원 (위치를 알고 있으므로 생존자 탐지에서 제외).</summary>
    public static readonly List<Transform> Rescuers = new List<Transform>();

    public float speed = 9f;
    public float lane = 2.4f;               // 도로 중심선에서 오른쪽으로 비켜 주행 (로봇은 중심선)
    public float safeDistance = 8f;         // 앞에 로봇이 있으면 멈추는 거리
    public bool Waiting { get; private set; }
    public List<Vector3> path = new List<Vector3>();
    public Vector3 victim;
    public Action onArrived;

    public bool Arrived { get; private set; }
    public float RemainingDistance
    {
        get
        {
            if (Arrived || path.Count == 0) return 0f;
            float d = Vector3.Distance(transform.position, path[_i]);
            for (int k = _i; k < path.Count - 1; k++) d += Vector3.Distance(path[k], path[k + 1]);
            return d;
        }
    }

    public Light[] lights;
    public Renderer[] beacons;

    int _i;
    float _speedNow;
    Vector3 _start;
    MaterialPropertyBlock _mpb;
    RobotController _robot;

    void OnEnable() => All.Add(this);
    void OnDisable() => All.Remove(this);

    void Start()
    {
        _mpb = new MaterialPropertyBlock();
        _start = transform.position;
        _robot = FindFirstObjectByType<RobotController>();
    }

    Vector3 LaneTarget(int i)
    {
        if (i == path.Count - 1) return path[i];                 // 정차 지점은 그대로
        Vector3 from = i > 0 ? path[i - 1] : _start;
        Vector3 dir = Vector3.ProjectOnPlane(path[i] - from, Vector3.up);
        if (dir.sqrMagnitude < 0.01f) return path[i];
        return path[i] + Vector3.Cross(Vector3.up, dir.normalized) * lane;
    }

    bool RobotAhead()
    {
        if (_robot == null) return false;
        Vector3 to = _robot.transform.position - transform.position;
        to.y = 0;
        if (to.magnitude > safeDistance) return false;
        float ahead = Vector3.Dot(transform.forward, to);
        float side = Mathf.Abs(Vector3.Dot(transform.right, to));
        return ahead > 0f && side < 2.2f;                        // 진행 방향 앞, 차폭+여유 안쪽
    }

    void Update()
    {
        // 경광등 점멸 (빨강/파랑 교대)
        bool phase = Mathf.Repeat(Time.time * 3f, 1f) < 0.5f;
        for (int k = 0; k < 2 && lights != null; k++)
        {
            bool on = (k == 0) == phase;
            if (lights[k] != null) lights[k].enabled = on;
            if (beacons != null && beacons[k] != null)
            {
                beacons[k].GetPropertyBlock(_mpb);
                var c = k == 0 ? new Color(2.5f, 0.1f, 0.1f) : new Color(0.1f, 0.4f, 2.5f);
                _mpb.SetColor("_EmissionColor", on ? c * 2f : c * 0.05f);
                beacons[k].SetPropertyBlock(_mpb);
            }
        }

        if (Arrived || path.Count == 0) return;

        Vector3 target = LaneTarget(_i);
        Vector3 to = target - transform.position;
        to.y = 0;
        bool last = _i == path.Count - 1;
        float brake = last ? Mathf.Clamp01(to.magnitude / 8f) : 1f;
        bool wasWaiting = Waiting;
        Waiting = RobotAhead();
        if (Waiting && !wasWaiting) Debug.Log($"[SAR] {name}: 앞에 로봇이 있어 정지");
        float wantSpeed = Waiting ? 0f : speed * Mathf.Max(brake, 0.15f);
        _speedNow = Mathf.MoveTowards(_speedNow, wantSpeed, (Waiting ? 14f : 6f) * Time.deltaTime);
        if (Waiting && _speedNow < 0.05f) return;

        if (to.magnitude < (last ? 0.6f : 1.5f))
        {
            if (last) { Arrive(); return; }
            _i++;
            return;
        }
        var want = Quaternion.LookRotation(to.normalized, Vector3.up);
        transform.rotation = Quaternion.RotateTowards(transform.rotation, want, 140f * Time.deltaTime);
        float align = Mathf.Clamp01(1f - Quaternion.Angle(transform.rotation, want) / 60f);
        transform.position += transform.forward * _speedNow * Mathf.Max(align, 0.2f) * Time.deltaTime;
    }

    void Arrive()
    {
        Arrived = true;
        // 구조대원 2명 하차 → 생존자 옆으로
        for (int k = 0; k < 2; k++)
        {
            var r = AmbulanceFactory.Rescuer(null);
            Vector3 side = Vector3.Cross(Vector3.up, (victim - transform.position).normalized);
            Vector3 p = Vector3.Lerp(transform.position, victim, 0.8f) + side * (k == 0 ? 0.8f : -0.8f);
            p.y = GroundY(p);
            r.transform.position = p;
            r.transform.rotation = Quaternion.LookRotation(Vector3.ProjectOnPlane(victim - p, Vector3.up).normalized + Vector3.forward * 1e-4f);
            r.name = $"Rescuer_{name}_{k}";
            Rescuers.Add(r.transform);
        }
        onArrived?.Invoke();
    }

    static float GroundY(Vector3 p) =>
        Physics.Raycast(p + Vector3.up * 20f, Vector3.down, out var hit, 40f, ~(1 << SurvivorTracker.VictimLayer)) ? hit.point.y : 0f;
}

public class RescueDispatcher : MonoBehaviour
{
    [Tooltip("도로 중심선 좌표 (가로·세로 공통)")]
    public float[] streetLines = { -87f, -29f, 29f, 87f };
    public Transform baseSpot;               // 구조 기지 출발점
    public float speed = 9f;

    public readonly List<RescueVehicle> Vehicles = new List<RescueVehicle>();

    public RescueVehicle Dispatch(Vector3 victim, int survivorId, Action onArrived)
    {
        var path = Route(victim);
        var amb = AmbulanceFactory.Ambulance(null, out var lights, out var beacons);
        amb.name = $"Ambulance_{survivorId}";
        Vector3 start = baseSpot != null ? baseSpot.position : new Vector3(streetLines[0], 0, streetLines[0] - 45f);
        amb.transform.position = start;
        if (path.Count > 0)
            amb.transform.rotation = Quaternion.LookRotation(Vector3.ProjectOnPlane(path[0] - start, Vector3.up).normalized + Vector3.forward * 1e-4f);

        var v = amb.AddComponent<RescueVehicle>();
        v.speed = speed;
        v.path = path;
        v.victim = victim;
        v.lights = lights;
        v.beacons = beacons;
        v.onArrived = onArrived;
        Vehicles.Add(v);
        return v;
    }

    float Nearest(float v)
    {
        float best = streetLines[0];
        foreach (var c in streetLines) if (Mathf.Abs(c - v) < Mathf.Abs(best - v)) best = c;
        return best;
    }

    /// <summary>기지 → 도시 진입 교차로 → (도로망 따라) → 생존자와 가장 가까운 도로 지점.</summary>
    public List<Vector3> Route(Vector3 victim)
    {
        var pts = new List<Vector3>();
        float c0 = streetLines[0];
        Vector3 entry = new Vector3(c0, 0, c0);
        pts.Add(entry);

        // 생존자에 가장 가까운 도로 중심선 위의 정차 지점 (중심선에서 생존자 쪽으로 3 m)
        float nx = Nearest(victim.x), nz = Nearest(victim.z);
        bool onVertical = Mathf.Abs(victim.x - nx) <= Mathf.Abs(victim.z - nz);
        Vector3 stop, junction;
        if (onVertical)
        {
            float lane = Mathf.Clamp(victim.x - nx, -3f, 3f);
            stop = new Vector3(nx + lane, 0, victim.z);
            junction = new Vector3(nx, 0, Nearest(victim.z));
        }
        else
        {
            float lane = Mathf.Clamp(victim.z - nz, -3f, 3f);
            stop = new Vector3(victim.x, 0, nz + lane);
            junction = new Vector3(Nearest(victim.x), 0, nz);
        }

        // 진입 교차로 → junction : 가로(z = entry.z) 먼저, 그다음 세로(x = junction.x)
        if (!Mathf.Approximately(entry.x, junction.x)) pts.Add(new Vector3(junction.x, 0, entry.z));
        if (!Mathf.Approximately(entry.z, junction.z)) pts.Add(new Vector3(junction.x, 0, junction.z));
        // junction → 정차 지점 (같은 도로 위)
        pts.Add(onVertical ? new Vector3(junction.x, 0, stop.z) : new Vector3(stop.x, 0, junction.z));
        pts.Add(stop);
        return pts;
    }
}
