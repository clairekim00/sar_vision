// 구급차: 경로 주행, 경광등 점멸, 도착 시 구조대원 하차

using System;
using System.Collections.Generic;
using UnityEngine;

public class RescueVehicle : MonoBehaviour
{
    public static readonly List<RescueVehicle> All = new List<RescueVehicle>();
    /// <summary>현장에 내린 구조대원 (위치를 알고 있으므로 생존자 탐지에서 제외).</summary>
    public static readonly List<Transform> Rescuers = new List<Transform>();

    public float speed = 9f;
    public float lane = 2.4f;               // 도로 중심선에서 오른쪽으로 비켜 주행 (로봇은 중심선)
    public float clearance = 0.3f;          // 로봇과 비켜 지나갈 때 최소 간격 (m)
    public float earlyArriveDistance = 12f; // 목적지 이만큼 앞에서 로봇에 막히면 그 자리에 정차 (구조대원이 걸어감)
    /// <summary>앞으로 갈 경로에 로봇이 있어 멈춰 있음.</summary>
    public bool Waiting { get; private set; }
    /// <summary>로봇 때문에 계속 멈춰 있은 시간 (초).</summary>
    public float WaitTime { get; private set; }

    // 차체 크기 (AmbulanceFactory: 폭 2.1 m, 길이 4.9 m, 원점 = 바닥 중앙)
    public const float HalfWidth = 1.1f, HalfLength = 2.45f;
    const float RobotHalfWidth = 0.6f, RobotHalfLength = 0.75f;
    const float Decel = 14f;                // 정지할 때 감속 (m/s²)
    const float ResumeMargin = 0.6f;        // 다시 출발하려면 로봇이 이만큼 더 비켜야 함 (m)
    const float ResumeDelay = 0.5f;         // 길이 비고 이만큼 지나야 출발 (초)
    float _clearTime;
    public List<Vector3> path = new List<Vector3>();
    public Vector3 victim;
    public Action onArrived;                // 현장 도착 (구조대원 하차)
    public Action<bool> onLoaded;           // 구조대원 탑승 완료 (true = 조난자 태움)
    public Action onReturned;               // 기지 복귀

    public bool Arrived { get; private set; }
    public bool Returning { get; private set; }
    public RescueCrew Crew { get; private set; }
    /// <summary>카메라가 따라갈 대상: 구조대원이 걸어 다니는 동안은 대열, 아니면 구급차.</summary>
    public Transform ViewTarget => Crew != null && Crew.OnFoot ? Crew.Focus : transform;
    public string StatusText => Returning ? "기지로 복귀 중" : Crew != null ? Crew.Status : Arrived ? "현장 도착" : "출동 중";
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
    Vector3 _start, _base;
    MaterialPropertyBlock _mpb;
    RobotController _robot;
    float _minGap = float.MaxValue;         // 이번 주행에서 로봇 차체와의 최소 간격 (확인용 로그)

    void OnEnable() => All.Add(this);
    void OnDisable() => All.Remove(this);

    void Start()
    {
        _mpb = new MaterialPropertyBlock();
        _start = _base = transform.position;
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

    static Vector3 Flat(Vector3 v) => new Vector3(v.x, 0, v.z);

    /// <summary>p가 차체(+margin) 안에 있는지 (로봇이 구급차 안으로 들어가지 않게 할 때도 사용).</summary>
    public bool Overlaps(Vector3 p, float marginX, float marginZ)
    {
        Vector3 d = Flat(p) - Flat(transform.position);
        Vector3 f = Flat(transform.forward).normalized;
        Vector3 r = Vector3.Cross(Vector3.up, f);
        return Mathf.Abs(Vector3.Dot(d, r)) < HalfWidth + marginX && Mathf.Abs(Vector3.Dot(d, f)) < HalfLength + marginZ;
    }

    /// <summary>
    /// 앞으로 달릴 경로(정지 거리 + 여유) 위나 차체 앞쪽에 로봇이 있으면 true.
    /// 진행 방향 정면만 보면 교차로에서 돌 때나 로봇이 옆에서 들어올 때 놓쳐서 (2026-11-27 로봇과 겹침) 경로를 따라 검사한다.
    /// </summary>
    bool RobotInPath(float extra)
    {
        if (_robot == null) return false;
        Vector3 rp = Flat(_robot.transform.position);
        float reach = HalfWidth + RobotHalfWidth + clearance + extra;  // 경로 중심선에서 이 안이면 부딪힘

        // 차체 바로 옆·앞 (옆에서 다가온 로봇)
        Vector3 d = rp - Flat(transform.position);
        Vector3 f = Flat(transform.forward).normalized;
        float ahead = Vector3.Dot(d, f);
        if (Mathf.Abs(Vector3.Dot(d, Vector3.Cross(Vector3.up, f))) < reach &&
            ahead > -HalfLength && ahead < HalfLength + RobotHalfLength + 1.5f + extra) return true;

        // 앞으로 갈 경로
        float look = HalfLength + RobotHalfLength + _speedNow * _speedNow / (2f * Decel) + 4f;
        Vector3 a = Flat(transform.position);
        float walked = 0f;
        for (int k = _i; k < path.Count && walked < look; k++)
        {
            Vector3 b = Flat(LaneTarget(k));
            float len = (b - a).magnitude;
            if (len > 1e-3f)
            {
                Vector3 end = a + (b - a) * Mathf.Min(1f, (look - walked) / len);
                if (DistToSegment(rp, a, end) < reach) return true;
            }
            walked += len;
            a = b;
        }
        return false;
    }

    /// <summary>로봇 중심에서 차체 상자까지의 거리 - 로봇 반폭 (0 이하면 겹침).</summary>
    float GapTo(Vector3 p)
    {
        Vector3 d = Flat(p) - Flat(transform.position);
        Vector3 f = Flat(transform.forward).normalized;
        float dx = Mathf.Max(Mathf.Abs(Vector3.Dot(d, Vector3.Cross(Vector3.up, f))) - HalfWidth, 0f);
        float dz = Mathf.Max(Mathf.Abs(Vector3.Dot(d, f)) - HalfLength, 0f);
        return Mathf.Sqrt(dx * dx + dz * dz) - RobotHalfWidth;
    }

    static float DistToSegment(Vector3 p, Vector3 a, Vector3 b)
    {
        Vector3 ab = b - a;
        float t = ab.sqrMagnitude < 1e-6f ? 0f : Mathf.Clamp01(Vector3.Dot(p - a, ab) / ab.sqrMagnitude);
        return (p - (a + ab * t)).magnitude;
    }

    void Update()
    {
        if (_mpb == null) _mpb = new MaterialPropertyBlock();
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
        if (_robot != null) _minGap = Mathf.Min(_minGap, GapTo(_robot.transform.position));

        Vector3 target = LaneTarget(_i);
        Vector3 to = target - transform.position;
        to.y = 0;
        bool last = _i == path.Count - 1;
        float brake = last ? Mathf.Clamp01(to.magnitude / 8f) : 1f;
        bool wasWaiting = Waiting;
        // 멈췄다가 다시 출발할 때는 로봇이 조금 더 멀어지고 0.5초 지나야 출발
        // (경계에 걸친 로봇 때문에 매 프레임 섰다 갔다 하던 문제, 2026-11-27: 1초에 정지 250번)
        bool blocked = RobotInPath(wasWaiting ? ResumeMargin : 0f);
        _clearTime = blocked ? 0f : _clearTime + Time.deltaTime;
        Waiting = blocked || (wasWaiting && _clearTime < ResumeDelay);
        WaitTime = Waiting ? WaitTime + Time.deltaTime : 0f;
        if (Waiting && !wasWaiting) Debug.Log($"[SAR] {name}: 경로에 로봇이 있어 정지");
        float wantSpeed = Waiting ? 0f : speed * Mathf.Max(brake, 0.15f);
        _speedNow = Mathf.MoveTowards(_speedNow, wantSpeed, (Waiting ? Decel : 6f) * Time.deltaTime);
        if (Waiting && _speedNow < 0.05f)
        {
            // 조난자 가까이에서 로봇(조난자를 확인하느라 서 있음)에 막히면 여기 세우고 구조대원이 걸어간다
            if (!Returning && WaitTime > 1.5f && RemainingDistance < earlyArriveDistance)
            {
                Debug.Log($"[SAR] {name}: 로봇이 길을 막고 있어 {RemainingDistance:0} m 앞에 정차");
                Arrive();
            }
            return;
        }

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
        Debug.Log($"[SAR] {name}: {(Returning ? "복귀" : "출동")} 중 로봇과 최소 간격 {_minGap:0.00} m{(_minGap <= 0f ? " (겹침!)" : "")}");
        _minGap = float.MaxValue;
        if (Returning)
        {
            Debug.Log($"[SAR] {name}: 기지 도착");
            onReturned?.Invoke();
            Destroy(gameObject, 2f);
            return;
        }
        // 구조대원 2명이 들것을 들고 하차 → 조난자 구조 → 탑승하면 기지로 복귀
        var go = new GameObject($"RescueCrew_{name}");
        Crew = go.AddComponent<RescueCrew>();
        Crew.Begin(this, victim, found =>
        {
            onLoaded?.Invoke(found);
            ReturnToBase();
        });
        onArrived?.Invoke();
    }

    /// <summary>왔던 길을 거꾸로 따라 기지로 돌아간다.</summary>
    public void ReturnToBase()
    {
        var back = new List<Vector3>();
        for (int k = path.Count - 2; k >= 0; k--) back.Add(path[k]);
        back.Add(_base);
        _start = transform.position;
        path = back;
        _i = 0;
        _speedNow = 0f;
        Returning = true;
        Arrived = false;
        Debug.Log($"[SAR] {name}: 기지로 복귀 출발");
    }
}
