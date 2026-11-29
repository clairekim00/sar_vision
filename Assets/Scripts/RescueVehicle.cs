// 구급차: 경로 주행, 경광등 점멸, 도착 시 구조대원 하차
//   - 로봇이 앞을 막으면 정지 (로봇이 비켜 줌)
//   - 다른 구급차: 같은 방향이면 뒤따라가고, 서 있는 차가 길을 막으면 반대 차선으로 비켜 지나감.
//     서로 막으면 먼저 출동한 차가 먼저 간다 (2026-11-29: 동시에 출동한 두 대가 겹쳐 달림)
//   - 바퀴 4곳의 지면 높이로 차체 높이·기울기, 잔해를 넘을 때 덜컹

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
    public float earlyArriveDistance = 12f; // 목적지 이만큼 앞에서 막히면 그 자리에 정차 (구조대원이 걸어감)
    /// <summary>앞으로 갈 경로에 로봇이 있어 멈춰 있음.</summary>
    public bool Waiting { get; private set; }
    /// <summary>로봇 때문에 계속 멈춰 있은 시간 (초).</summary>
    public float WaitTime { get; private set; }
    /// <summary>앞을 막고 있어 기다리는 구급차 (없으면 null).</summary>
    public RescueVehicle HeldBy { get; private set; }
    public float SpeedNow => _speedNow;
    /// <summary>진행 방향 (차체 기울기 제외).</summary>
    public Vector3 Fwd => _heading * Vector3.forward;
    /// <summary>현장에 세우는(세운) 자리 — 다른 구급차의 정차 위치를 정할 때 피한다.</summary>
    public Vector3 ParkSpot => Arrived || path.Count == 0 ? transform.position : path[path.Count - 1];

    // 차체 크기 (AmbulanceFactory: 폭 2.1 m, 길이 4.9 m, 원점 = 바닥 중앙)
    public const float HalfWidth = 1.1f, HalfLength = 2.45f;
    const float RobotHalfWidth = 0.6f, RobotHalfLength = 0.75f;
    const float Decel = 14f;                // 정지할 때 감속 (m/s²)
    const float ResumeMargin = 0.6f;        // 다시 출발하려면 막던 것이 이만큼 더 비켜야 함 (m)
    const float ResumeDelay = 0.5f;         // 길이 비고 이만큼 지나야 출발 (초)
    // 구급차끼리 옆으로 비켜 지나갈 때 최소 간격 (m). 2026-11-29: 0.5 → 0.2 — 넓으면 갓길에 선 차(차선과 3.1 m)를
    // 길을 막는 차로 봐서 뒤차가 53 m 앞에 섬. 실제 겹침은 이동 직전 안전장치(BodyGap)가 막는다.
    const float CarGap = 0.2f;
    const float CarResumeMargin = 0.2f;     // 구급차 때문에 섰다가 다시 출발할 때 여유 (로봇·사람은 ResumeMargin)
    float _clearTime, _vehClearTime, _heldTime, _shiftClear;
    float _shift;                           // 추월 중 차선 이동 (오른쪽 +, 0 = 원래 차선)
    bool _crewWait;                         // 앞에 구조대원이 있어 멈춤
    float _crewClear;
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

    static int _seqCounter;
    int _seq;                               // 출동 순서 (서로 막을 때 먼저 출동한 차가 우선)
    int _i;
    float _speedNow;
    Vector3 _start, _base;
    MaterialPropertyBlock _mpb;
    RobotController _robot;
    float _minGap = float.MaxValue;         // 이번 주행에서 로봇 차체와의 최소 간격 (확인용 로그)
    float _minCarGap = float.MaxValue;      // 이번 주행에서 다른 구급차와의 최소 간격 (확인용 로그)

    // 지면 따라가기
    Quaternion _heading = Quaternion.identity, _tilt = Quaternion.identity;
    float _bodyY, _jolt;
    readonly float[] _prevH = new float[4];
    bool _groundInit;
    const float WheelX = 0.92f, WheelZ = 1.55f;   // 바퀴 위치 (차체 중심 기준)
    const float MaxStep = 0.45f;                  // 이보다 높은 것(벽·큰 잔해 더미)은 바퀴가 올라타지 않음
    const int GroundMask = ~(1 << SurvivorTracker.VictimLayer);

    void OnEnable() => All.Add(this);
    void OnDisable() => All.Remove(this);

    void Start()
    {
        _mpb = new MaterialPropertyBlock();
        _start = _base = transform.position;
        _robot = FindFirstObjectByType<RobotController>();
        _seq = ++_seqCounter;
        _heading = Quaternion.Euler(0, transform.eulerAngles.y, 0);
        _bodyY = transform.position.y;
    }

    Vector3 LaneTarget(int i, float shift)
    {
        Vector3 from = i > 0 ? path[i - 1] : _start;
        Vector3 dir = Vector3.ProjectOnPlane(path[i] - from, Vector3.up);
        if (i == path.Count - 1)
        {
            // 출동: 현장 정차 지점(갓길)은 그대로.
            // 복귀: 기지 출발 자리(도로 중앙) 대신 자기 차선 쪽 3.5 m에 선다 — 나가는 차와 들어오는 차가
            //       둘 다 중앙선으로 모여 마주 보고 막히다 겹침 (2026-11-29 -1.05 m)
            if (!Returning || dir.sqrMagnitude < 0.01f) return path[i];
            return path[i] + Vector3.Cross(Vector3.up, dir.normalized) * (lane + HalfWidth);
        }
        if (dir.sqrMagnitude < 0.01f) return path[i];
        return path[i] + Vector3.Cross(Vector3.up, dir.normalized) * (lane + shift);
    }

    static Vector3 Flat(Vector3 v) => new Vector3(v.x, 0, v.z);

    /// <summary>p가 차체(+margin) 안에 있는지 (로봇이 구급차 안으로 들어가지 않게 할 때도 사용).</summary>
    public bool Overlaps(Vector3 p, float marginX, float marginZ)
    {
        Vector3 d = Flat(p) - Flat(transform.position);
        Vector3 f = Flat(Fwd).normalized;
        Vector3 r = Vector3.Cross(Vector3.up, f);
        return Mathf.Abs(Vector3.Dot(d, r)) < HalfWidth + marginX && Mathf.Abs(Vector3.Dot(d, f)) < HalfLength + marginZ;
    }

    float LookDistance => HalfLength + RobotHalfLength + _speedNow * _speedNow / (2f * Decel) + 4f;

    /// <summary>
    /// 앞으로 달릴 경로(정지 거리 + 여유) 위나 차체 앞쪽에 로봇이 있으면 true.
    /// 진행 방향 정면만 보면 교차로에서 돌 때나 로봇이 옆에서 들어올 때 놓쳐서 (2026-11-27 로봇과 겹침) 경로를 따라 검사한다.
    /// </summary>
    bool RobotInPath(float extra, float shift)
    {
        if (_robot == null) return false;
        Vector3 rp = Flat(_robot.transform.position);
        float reach = HalfWidth + RobotHalfWidth + clearance + extra;  // 경로 중심선에서 이 안이면 부딪힘

        // 차체 바로 옆·앞 (옆에서 다가온 로봇)
        Vector3 d = rp - Flat(transform.position);
        Vector3 f = Flat(Fwd).normalized;
        float ahead = Vector3.Dot(d, f);
        if (Mathf.Abs(Vector3.Dot(d, Vector3.Cross(Vector3.up, f))) < reach &&
            ahead > -HalfLength && ahead < HalfLength + RobotHalfLength + 1.5f + extra) return true;
        return NearPath(rp, reach, LookDistance, shift);
    }

    /// <summary>앞으로 달릴 경로나 차체 앞에 걸어 다니는 구조대원·들것·부축받는 조난자가 있으면 true.</summary>
    bool CrewInPath(float extra) => CrewInPath(extra, _shift);

    bool CrewInPath(float extra, float shift)
    {
        const float PersonRadius = 0.45f;
        float reach = HalfWidth + PersonRadius + clearance + extra;
        Vector3 me = Flat(transform.position), f = Flat(Fwd).normalized, r = Vector3.Cross(Vector3.up, f);
        foreach (var t in Rescuers)
        {
            if (t == null || !t.gameObject.activeInHierarchy) continue;
            Vector3 p = Flat(t.position), d = p - me;
            float ahead = Vector3.Dot(d, f);
            if (Mathf.Abs(Vector3.Dot(d, r) - shift) < reach && ahead > -HalfLength && ahead < HalfLength + PersonRadius + 1.5f + extra) return true;
            if (ahead > 0f && NearPath(p, reach, LookDistance, shift)) return true;
        }
        return false;
    }

    static string P(Vector3 v) => $"({v.x:0.0}, {v.z:0.0})";

    /// <summary>진단용: 지금 막고 있는 대상과 위치.</summary>
    string Blocker()
    {
        if (Waiting && _robot != null) return $"로봇 {P(_robot.transform.position)}";
        if (HeldBy != null) return $"{HeldBy.name} {P(HeldBy.transform.position)} 방향 {P(HeldBy.Fwd)} {(HeldBy.Arrived ? "정차" : "주행")}";
        if (_crewWait)
        {
            Transform best = null; float bd = float.MaxValue;
            foreach (var t in Rescuers)
                if (t != null && t.gameObject.activeInHierarchy)
                {
                    float d = Vector3.Distance(Flat(t.position), Flat(transform.position));
                    if (d < bd) { bd = d; best = t; }
                }
            return best != null ? $"{best.name} {P(best.position)}" : "구조대원 ?";
        }
        return "?";
    }

    /// <summary>차선을 shift로 옮겨도 되는지 (서 있는 차 포함 다른 구급차·로봇이 그 차선에 없을 때) → 옮기고 true.</summary>
    string _shiftFail = "";
    RescueVehicle _passing;                 // 지금 비켜 지나가는 중인 차                 // 진단용: 마지막으로 차선 옮기기에 실패한 이유

    bool TryShift(float shift)
    {
        var car = VehicleInPath(CarResumeMargin, shift, alongside: true, includeParked: true);
        if (car != null) { _shiftFail = $"반대 차선에 {car.name}"; return false; }
        // 로봇·사람은 여유 없이 검사: 도로 한가운데 선 로봇과 반대 차선 중심은 2.4 m(차체 사이 0.7 m)라 지나갈 수 있음.
        // 여유를 더하면 도로 위 조난자를 처치하는 구조대원 뒤에서 계속 서 있음 (2026-11-29). 실제 겹침은 이동 직전 안전장치가 막음.
        if (RobotInPath(0f, shift)) { _shiftFail = "반대 차선에 로봇"; return false; }
        if (CrewInPath(0f, shift)) { _shiftFail = "반대 차선에 구조대원"; return false; }
        _shiftFail = "";
        _shift = shift;
        _shiftClear = 0f;
        return true;
    }

    /// <summary>앞으로 갈 경로(look m) 중심선에서 p가 reach 안에 있는지.</summary>
    bool NearPath(Vector3 p, float reach, float look, float shift)
    {
        Vector3 a = Flat(transform.position);
        float walked = 0f;
        for (int k = _i; k < path.Count && walked < look; k++)
        {
            Vector3 b = Flat(LaneTarget(k, shift));
            float len = (b - a).magnitude;
            if (len > 1e-3f)
            {
                Vector3 end = a + (b - a) * Mathf.Min(1f, (look - walked) / len);
                if (DistToSegment(p, a, end) < reach) return true;
            }
            walked += len;
            a = b;
        }
        return false;
    }

    /// <summary>
    /// 앞으로 갈 경로를 막는 다른 구급차. 상대 차체는 길이 방향 원 3개(반지름 = 반폭)로 본다.
    /// alongside = true면 바로 옆·조금 뒤에 있는 차도 막는 것으로 본다 (추월 후 원래 차선으로 돌아올 때).
    /// </summary>
    RescueVehicle VehicleInPath(float extra, float shift, bool alongside = false, bool includeParked = false)
    {
        Vector3 me = Flat(transform.position), f = Flat(Fwd).normalized, r = Vector3.Cross(Vector3.up, f);
        float reach = HalfWidth * 2f + CarGap + extra;
        float look = LookDistance + HalfLength;
        foreach (var v in All)
        {
            if (v == null || v == this) continue;
            if (v.HeldBy == this && _seq < v._seq) continue;      // 서로 막음 → 먼저 출동한 내가 먼저 감
            // 현장에 선 차(갓길)는 미리 피하지 않음: 차선과 3 m 떨어져 그냥 지나갈 수 있는데 예측 검사가 막는다고 봐서
            // 뒤차가 줄줄이 섰음 (2026-11-29 기지 앞 200 m 줄). 실제로 닿을 것 같으면 이동 직전 안전장치가 막고 비켜 감.
            if (v.Arrived && !includeParked) continue;
            Vector3 vp = Flat(v.transform.position), vf = Flat(v.Fwd).normalized;
            for (int s = -1; s <= 1; s++)
            {
                Vector3 q = vp + vf * (s * 1.6f);
                Vector3 d = q - me;
                float ahead = Vector3.Dot(d, f), side = Mathf.Abs(Vector3.Dot(d, r) - shift);
                // 같은 자리에 겹쳐 있으면 나중에 출동한 차가 기다림
                if (Mathf.Abs(ahead) < HalfLength && side < reach && _seq > v._seq) return v;
                if (ahead < (alongside ? -HalfLength - 2f : HalfLength * 0.5f)) continue;   // 뒤차는 뒤차가 알아서 섬
                if (ahead < HalfLength + 1.1f + 1.5f + extra && side < reach) return v;
                if (NearPath(q, reach, look, shift)) return v;
            }
        }
        return null;
    }

    /// <summary>로봇 중심에서 차체 상자까지의 거리 - 로봇 반폭 (0 이하면 겹침).</summary>
    float GapTo(Vector3 p, float otherHalfWidth)
    {
        Vector3 d = Flat(p) - Flat(transform.position);
        Vector3 f = Flat(Fwd).normalized;
        float dx = Mathf.Max(Mathf.Abs(Vector3.Dot(d, Vector3.Cross(Vector3.up, f))) - HalfWidth, 0f);
        float dz = Mathf.Max(Mathf.Abs(Vector3.Dot(d, f)) - HalfLength, 0f);
        return Mathf.Sqrt(dx * dx + dz * dz) - otherHalfWidth;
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
        float dt = Time.deltaTime;
        if (_robot != null) _minGap = Mathf.Min(_minGap, GapTo(_robot.transform.position, RobotHalfWidth));
        foreach (var v in All)
            if (v != null && v != this)
                _minCarGap = Mathf.Min(_minCarGap, BodyGap(transform.position, Flat(Fwd).normalized, v));

        Vector3 target = LaneTarget(_i, _shift);
        Vector3 to = target - transform.position;
        to.y = 0;
        bool last = _i == path.Count - 1;
        float brake = last ? Mathf.Clamp01(to.magnitude / 8f) : 1f;

        // ── 로봇: 멈췄다가 다시 출발할 때는 로봇이 조금 더 멀어지고 0.5초 지나야 출발
        // (경계에 걸친 로봇 때문에 매 프레임 섰다 갔다 하던 문제, 2026-11-27: 1초에 정지 250번)
        bool wasWaiting = Waiting;
        bool robotBlocked = RobotInPath(wasWaiting ? ResumeMargin : 0f, _shift);
        _clearTime = robotBlocked ? 0f : _clearTime + dt;
        Waiting = robotBlocked || (wasWaiting && _clearTime < ResumeDelay);
        WaitTime = Waiting ? WaitTime + dt : 0f;
        if (Waiting && !wasWaiting) Debug.Log($"[SAR] {name}: 경로에 로봇이 있어 정지");

        // ── 걸어 다니는 구조대원 (로봇과 같은 방식으로 멈췄다가 비키면 출발)
        bool wasCrew = _crewWait;
        bool crewBlocked = CrewInPath(wasCrew ? ResumeMargin : 0f);
        _crewClear = crewBlocked ? 0f : _crewClear + dt;
        _crewWait = crewBlocked || (wasCrew && _crewClear < ResumeDelay);
        if (_crewWait && !wasCrew) Debug.Log($"[SAR] {name}: 앞에 구조대원이 있어 정지");

        // ── 다른 구급차
        var veh = VehicleInPath(HeldBy != null ? CarResumeMargin : 0f, _shift);
        float cap = float.MaxValue;
        if (veh != null && !veh.Arrived && veh.SpeedNow > 0.5f && Vector3.Dot(veh.Fwd, Fwd) > 0.7f)
        {
            // 같은 방향으로 달리는 앞차: 서지 않고 간격을 두고 따라감
            float gap = Vector3.Distance(Flat(veh.transform.position), Flat(transform.position)) - 2f * HalfLength;
            if (gap > 2.5f) { cap = veh.SpeedNow * Mathf.Clamp01((gap - 2.5f) / 5f + 0.3f); veh = null; }
        }
        if (veh != null && veh.SpeedNow < 0.3f && _heldTime > 1.5f && Mathf.Approximately(_shift, 0f) &&
            (Returning || RemainingDistance > earlyArriveDistance))
        {
            // 현장에 서 있는 구급차가 길을 막음 → 반대 차선으로 비켜 지나감 (반대 차선이 비어 있을 때만).
            // 원래 차선에 있을 때만 시도 (추월 중에 또 막히면 차선을 오가지 않고 그 자리에서 기다림)
            float alt = -2f * lane;
            // 추월을 시작하면 '다시 출발' 여유(ResumeMargin)로 검사하므로 여기서도 같은 여유로 (추월하자마자 다시 막히던 문제)
            if (TryShift(alt))
            {
                _passing = veh;
                Debug.Log($"[SAR] {name}: 서 있는 {veh.name}을(를) 반대 차선으로 비켜 지나감");
                _shift = alt;
                veh = null;
            }
        }
        // 추월을 마쳤으면 원래 차선으로 (옆에 차가 없을 때)
        if (!Mathf.Approximately(_shift, 0f) && veh == null)
        {
            _shiftClear += dt;
            // 원래 차선에 구조대원이 있으면 아직 돌아오지 않음 (구조대원을 빼먹어서 비켜 갔다가 바로 돌아와 다시 막힘, 2026-11-29)
            // 비켜 간 차를 완전히 지나(차 길이 + 3 m 뒤) 원래 차선으로 — 다 지나기 전에 돌아와 1초마다 다시 비키던 문제 (2026-11-29)
            bool passed = _passing == null ||
                          Vector3.Dot(Flat(_passing.transform.position) - Flat(transform.position), Flat(Fwd).normalized) < -(2f * HalfLength + 3f);
            if (passed && _shiftClear > 1f && VehicleInPath(CarResumeMargin, 0f, alongside: true, includeParked: true) == null &&
                !RobotInPath(0f, 0f) && !CrewInPath(ResumeMargin, 0f))
            {
                _passing = null;
                _shift = 0f;
                _shiftClear = 0f;
            }
        }
        else _shiftClear = 0f;

        // 순환 대기 풀기: 기다리는 차를 따라가면 나로 돌아오면(10→9→8→10) 그중 먼저 출동한 차가 먼저 감
        // (2026-11-29: 구급차 3대가 서로 기다리며 18분 넘게 멈춤. 두 대끼리는 위에서 풀지만 세 대 이상은 못 풀었음)
        if (HeldBy != null && _heldTime > 2f && CycleLeader() == this && Time.time > _cycleUntil)
        {
            _cycleUntil = Time.time + 12f;      // 한 번 정해지면 12초 동안 유지 (출발하자마자 판정이 풀려 다시 서지 않게)
            Debug.Log($"[SAR] {name}: 구급차끼리 서로 기다리는 순환 → 먼저 출동한 이 차가 먼저 감");
        }
        _cycleLeader = Time.time < _cycleUntil;
        if (_cycleLeader)
        {
            _cycleTime += dt;
            veh = null;
        }
        else _cycleTime = 0f;

        bool wasHeld = HeldBy != null;
        _vehClearTime = veh != null ? 0f : _vehClearTime + dt;
        HeldBy = veh != null ? veh : (wasHeld && _vehClearTime < ResumeDelay ? HeldBy : null);
        _heldTime = HeldBy != null ? _heldTime + dt : 0f;
        if (HeldBy != null && !wasHeld) Debug.Log($"[SAR] {name}: 앞에 {HeldBy.name}이(가) 있어 정지");

        bool stop = Waiting || HeldBy != null || _crewWait;
        float wantSpeed = stop ? 0f : Mathf.Min(speed * Mathf.Max(brake, 0.15f), cap);
        _speedNow = Mathf.MoveTowards(_speedNow, wantSpeed, (stop ? Decel : 6f) * dt);
        if (stop && _speedNow < 0.05f)
        {
            // 안전장치에 막혀 선 상태면(방금 막힘) 서 있는 시간도 교착 시간으로 셈 — 다시 출발했다 또 막히는 반복도 쌓이게
            if (Time.time - _lastHardBlock < 1f) _stuckTime += dt;

            // 무엇 때문이든 오래 서 있으면: 5초마다 이유를 남기고, 출동 중이면 10초 뒤 그 자리에 세움 (구조대원이 걸어감)
            _stoppedTime += dt;
            string why = Waiting ? "로봇" : _crewWait ? "구조대원" : HeldBy != null ? HeldBy.name : "?";
            if (_stoppedTime - _lastStopLog > 5f)
            {
                _lastStopLog = _stoppedTime;
                Debug.Log($"[SAR] {name}: {_stoppedTime:0}초째 정지 중 ({why} 때문, {(Returning ? "복귀" : "출동")}, 남은 거리 {RemainingDistance:0} m) " +
                          $"| 내 위치 {P(transform.position)} 방향 {P(Fwd)} 차선이동 {_shift:0.0} 다음 지점 {P(LaneTarget(_i, _shift))} | 막은 것 {Blocker()}" +
                          (_shiftFail.Length > 0 ? $" | 비켜 가기 실패: {_shiftFail}" : ""));
            }
            // 다른 구급차 때문이면 목적지 근처(30 m)에서만 세움 — 멀리서 차선에 세우면 그 차가 뒤차를 또 막아 줄이 생김
            // 구조대원이 앞을 막으면 반대 차선으로 비켜 지나가 본다
            if (_crewWait && !Waiting && HeldBy == null && _stoppedTime > 1.5f && Mathf.Approximately(_shift, 0f) && TryShift(-2f * lane))
            {
                Debug.Log($"[SAR] {name}: 길에 있는 구조대원을 반대 차선으로 비켜 지나감");
                _crewWait = false;
                _crewClear = ResumeDelay;
            }
            // 목적지 근처(30 m)에서만 그 자리에 세움 — 멀리서 차선에 세우면 그 차가 뒤차를 또 막아 줄이 생김 (2026-11-29)
            if (!Returning && _stoppedTime > 10f && RemainingDistance < 30f)
            {
                Debug.Log($"[SAR] {name}: {why} 때문에 10초 넘게 막혀 {RemainingDistance:0} m 앞에 정차 (구조대원이 걸어감)");
                Arrive();
                return;
            }
            // 조난자 가까이에서 로봇(조난자를 확인하느라 서 있음)이나 다른 구급차에 막히면 여기 세우고 구조대원이 걸어간다.
            // 기지에 거의 다 와서 막히면 그 자리에서 복귀 처리.
            bool nearEnd = Returning ? RemainingDistance < 18f : RemainingDistance < earlyArriveDistance;
            if (nearEnd && (WaitTime > 1.5f || _heldTime > 1.2f))
            {
                Debug.Log($"[SAR] {name}: {(Waiting ? "로봇" : HeldBy != null ? HeldBy.name : "?")}이(가) 길을 막고 있어 {RemainingDistance:0} m 앞에 정차");
                Arrive();
                return;
            }
            // 구조대원이 차 바로 앞에서 3초 넘게 못 지나가면 천천히 물러나 길을 내줌 (최대 5 m)
            // (2026-11-29: 들것 앞 0.25 m에 선 구급차와 그 차에 막힌 구조대원이 서로 기다리며 25초 멈춤)
            if (_crewWait && !Waiting && HeldBy == null && _stoppedTime > 3f && _backed < 5f && CrewNearFront())
                BackUp(dt);
            return;
        }
        _backed = Mathf.Max(0f, _backed - _speedNow * dt * 0.5f);

        if (to.magnitude < (last ? 0.6f : 1.5f))
        {
            if (last) { Arrive(); return; }
            _i++;
            return;
        }
        var want = Quaternion.LookRotation(to.normalized, Vector3.up);
        var newHeading = Quaternion.RotateTowards(_heading, want, 140f * dt);
        float align = Mathf.Clamp01(1f - Quaternion.Angle(newHeading, want) / 60f);
        Vector3 newPos = transform.position + (newHeading * Vector3.forward) * _speedNow * Mathf.Max(align, 0.2f) * dt;

        // 마지막 안전장치: 이번 움직임으로 다른 구급차와 0.3 m 안으로 더 가까워지면 움직이지 않는다
        // (예측 검사(VehicleInPath)로 못 잡은 겹침, 2026-11-29 최소 간격 -1.1 m)
        // 교착 풀기: 2초 넘게 막히면 닿지만 않으면 스쳐 지나가도 됨(0.3 → 0 m),
        //           6초 넘게 막히면 출동 중인 차는 그 자리에 세우고 구조대원이 걸어감 / 복귀 중인 차는 빠져나감
        //           (2026-11-29: 세워 둔 차 옆에서 추월하던 차가 1분 넘게 멈춤)
        Vector3 fNew = Flat(newHeading * Vector3.forward).normalized, fCur = Flat(Fwd).normalized;

        // 로봇도 같은 안전장치: 로봇 차체와 0.2 m 안으로 더 가까워지면 움직이지 않음
        // (갓길로 들어가는 마지막 구간에서 서 있는 로봇과 겹침, 2026-11-29 -0.34 m)
        if (_robot != null)
        {
            Vector3 rp = _robot.transform.position;
            float rNew = GapAt(newPos, fNew, rp, RobotHalfWidth), rCur = GapAt(transform.position, fCur, rp, RobotHalfWidth);
            if (rNew < 0.2f && rNew < rCur - 1e-4f)
            {
                if (!Waiting) Debug.Log($"[SAR] {name}: 로봇에 너무 가까워 정지 (간격 {rCur:0.00} m)");
                Waiting = true;
                _clearTime = 0f;
                _speedNow = 0f;
                return;
            }
        }
        bool escape = (_stuckTime > 6f && Returning) || (_cycleLeader && _cycleTime > 10f);
        if (escape && _cycleLeader && _cycleTime - dt <= 10f) Debug.Log($"[SAR] {name}: 순환이 10초 넘게 안 풀려 그대로 빠져나감");
        if (!escape)
            foreach (var v in All)
            {
                if (v == null || v == this) continue;
                float gNew = BodyGap(newPos, fNew, v), gCur = BodyGap(transform.position, fCur, v);
                bool yieldsToMe = v.HeldBy == this && _seq < v._seq;    // 상대가 나를 기다리는 중이면 겹치지만 않게
                float limit = yieldsToMe ? 0.05f : (_stuckTime > 2f || _cycleLeader) ? 0f : 0.3f;
                if (gNew < limit && gNew < gCur - 1e-4f)
                {
                    if (HeldBy != v) Debug.Log($"[SAR] {name}: {v.name}에 너무 가까워 정지 (간격 {gCur:0.00} m)");
                    // 서 있는 차에 막혔으면 반대 차선으로 비켜 지나가 본다
                    if (v.SpeedNow < 0.3f && Mathf.Approximately(_shift, 0f) && TryShift(-2f * lane))
                    {
                        _passing = v;
                        Debug.Log($"[SAR] {name}: 서 있는 {v.name}을(를) 반대 차선으로 비켜 지나감");
                    }
                    HeldBy = v;
                    _vehClearTime = 0f;
                    _speedNow = 0f;
                    _stuckTime += dt;
                    _lastHardBlock = Time.time;
                    if (_stuckTime > 6f && !Returning && RemainingDistance < 30f)
                    {
                        Debug.Log($"[SAR] {name}: {v.name} 옆에서 6초 넘게 막혀 {RemainingDistance:0} m 앞에 정차 (구조대원이 걸어감)");
                        Arrive();
                    }
                    else if (_stuckTime > 6f) Debug.Log($"[SAR] {name}: {v.name} 옆에서 6초 넘게 막혀 복귀 경로로 빠져나감");
                    return;
                }
            }
        _stuckTime = Mathf.Max(0f, _stuckTime - dt);
        if (_speedNow > 0.3f) _stoppedTime = _lastStopLog = 0f;
        _heading = newHeading;
        transform.position = newPos;
    }

    float _stuckTime;                       // 다른 구급차 때문에 움직이지 못한 시간 (교착 풀기용)
    float _backed;                          // 구조대원에게 길을 내주려고 물러난 거리

    bool CrewNearFront()
    {
        Vector3 me = Flat(transform.position), f = Flat(Fwd).normalized, r = Vector3.Cross(Vector3.up, f);
        foreach (var t in Rescuers)
        {
            if (t == null || !t.gameObject.activeInHierarchy) continue;
            Vector3 d = Flat(t.position) - me;
            float ahead = Vector3.Dot(d, f);
            if (ahead > 0f && ahead < HalfLength + 2.5f && Mathf.Abs(Vector3.Dot(d, r)) < HalfWidth + 1.5f) return true;
        }
        return false;
    }

    /// <summary>뒤가 비어 있으면(로봇·다른 구급차·사람·벽) 1.2 m/s로 후진.</summary>
    void BackUp(float dt)
    {
        Vector3 f = Flat(Fwd).normalized;
        Vector3 newPos = transform.position - f * 1.2f * dt;
        if (_robot != null && GapAt(newPos, f, _robot.transform.position, RobotHalfWidth) < 0.5f) return;
        foreach (var v in All)
            if (v != null && v != this && BodyGap(newPos, f, v) < 0.5f) return;
        foreach (var t in Rescuers)
            if (t != null && t.gameObject.activeInHierarchy && Vector3.Dot(Flat(t.position) - Flat(transform.position), f) < 0f &&
                GapAt(newPos, f, t.position, 0.45f) < 0.5f) return;
        Vector3 rear = transform.position - f * (HalfLength + 0.05f) + Vector3.up * 1f;
        if (Physics.Raycast(rear, -f, 1f, ~0, QueryTriggerInteraction.Ignore)) return;
        if (_backed == 0f) Debug.Log($"[SAR] {name}: 앞의 구조대원에게 길을 내주려고 후진");
        _backed += 1.2f * dt;
        transform.position = newPos;
    }
    bool _cycleLeader;                      // 순환 대기에서 먼저 가는 차
    float _cycleTime, _cycleUntil = -1f;

    /// <summary>HeldBy를 따라가 나로 돌아오면 순환 — 그중 출동 순서가 가장 빠른 차. 순환이 아니면 null.</summary>
    RescueVehicle CycleLeader()
    {
        RescueVehicle best = this, v = HeldBy;
        for (int k = 0; k < 12 && v != null; k++)
        {
            if (v == this) return best;
            if (v._seq < best._seq) best = v;
            v = v.HeldBy;
        }
        return null;
    }
    float _lastHardBlock = -99f;
    float _stoppedTime, _lastStopLog;       // 멈춰 서 있는 시간 (이유 상관없이)

    /// <summary>차체(중심 c, 방향 f)와 점 p(반지름 radius) 사이 거리 (0 이하면 겹침).</summary>
    static float GapAt(Vector3 c, Vector3 f, Vector3 p, float radius) => BoxDist(Flat(c), f, Flat(p)) - radius;

    /// <summary>내 차체(중심 c, 방향 f)와 다른 구급차 차체 사이 거리 (0 이하면 겹침). 서로의 모서리·변 중점·중심선 점으로 근사.</summary>
    static float BodyGap(Vector3 c, Vector3 f, RescueVehicle other)
    {
        Vector3 oc = Flat(other.transform.position), of = Flat(other.Fwd).normalized;
        float g = float.MaxValue;
        foreach (var p in BoxPoints(oc, of)) g = Mathf.Min(g, BoxDist(Flat(c), f, p));
        foreach (var p in BoxPoints(Flat(c), f)) g = Mathf.Min(g, BoxDist(oc, of, p));
        return g;
    }

    static readonly Vector2[] Samples =
    {
        new Vector2(-1, -1), new Vector2(1, -1), new Vector2(-1, 1), new Vector2(1, 1),     // 모서리
        new Vector2(-1, 0), new Vector2(1, 0),                                              // 긴 변 가운데
        new Vector2(0, -1), new Vector2(0, -0.5f), new Vector2(0, 0), new Vector2(0, 0.5f), new Vector2(0, 1),   // 중심선
    };

    static IEnumerable<Vector3> BoxPoints(Vector3 c, Vector3 f)
    {
        Vector3 r = Vector3.Cross(Vector3.up, f);
        foreach (var s in Samples) yield return c + r * (s.x * HalfWidth) + f * (s.y * HalfLength);
    }

    /// <summary>점 p에서 차체 상자(중심 c, 방향 f)까지 거리. 안에 있으면 음수(가장 가까운 면까지 깊이).</summary>
    static float BoxDist(Vector3 c, Vector3 f, Vector3 p)
    {
        Vector3 d = p - c, r = Vector3.Cross(Vector3.up, f);
        float x = Mathf.Abs(Vector3.Dot(d, r)) - HalfWidth, z = Mathf.Abs(Vector3.Dot(d, f)) - HalfLength;
        if (x <= 0f && z <= 0f) return Mathf.Max(x, z);
        return new Vector2(Mathf.Max(x, 0f), Mathf.Max(z, 0f)).magnitude;
    }

    // ── 지면 따라가기: 바퀴 4곳의 높이로 차체 높이·기울기, 바퀴가 턱을 넘으면 덜컹
    void LateUpdate()
    {
        float dt = Time.deltaTime;
        Vector3 f = Fwd, r = Vector3.Cross(Vector3.up, f), c = Flat(transform.position);
        float h0 = 0, h1 = 0, h2 = 0, h3 = 0;
        for (int k = 0; k < 4; k++)
        {
            Vector3 w = c + f * (k < 2 ? WheelZ : -WheelZ) + r * (k % 2 == 0 ? -WheelX : WheelX);
            float h = WheelGround(w);
            float step = Mathf.Abs(h - _prevH[k]);
            if (_groundInit && _speedNow > 0.5f && step > 0.03f)
                _jolt = Mathf.Max(_jolt, Mathf.Clamp01(step * 5f + _speedNow * 0.04f));
            _prevH[k] = h;
            if (k == 0) h0 = h; else if (k == 1) h1 = h; else if (k == 2) h2 = h; else h3 = h;
        }
        _groundInit = true;
        float hF = (h0 + h1) * 0.5f, hB = (h2 + h3) * 0.5f, hL = (h0 + h2) * 0.5f, hR = (h1 + h3) * 0.5f;
        float pitch = Mathf.Atan2(hB - hF, WheelZ * 2f) * Mathf.Rad2Deg;
        float roll = Mathf.Atan2(hL - hR, WheelX * 2f) * Mathf.Rad2Deg;

        // 덜컹: 짧게 위아래·앞뒤로 흔들리다 가라앉음 (약 0.35초)
        _jolt = Mathf.MoveTowards(_jolt, 0f, dt / 0.35f);
        float bounce = _jolt * 0.07f * Mathf.Sin(Time.time * 52f);
        float shakePitch = _jolt * 2.2f * Mathf.Sin(Time.time * 43f + 1f);
        float shakeRoll = _jolt * 1.5f * Mathf.Sin(Time.time * 37f);

        _bodyY = Mathf.Lerp(_bodyY, (hF + hB) * 0.5f, 1f - Mathf.Exp(-20f * dt));
        _tilt = Quaternion.Slerp(_tilt, Quaternion.Euler(pitch, 0, roll), 1f - Mathf.Exp(-15f * dt));
        transform.SetPositionAndRotation(new Vector3(c.x, _bodyY + bounce, c.z),
                                         _heading * _tilt * Quaternion.Euler(shakePitch, 0, shakeRoll));
    }

    float WheelGround(Vector3 p)
    {
        // 구급차·로봇에는 충돌체가 없고, 사람(구조대원·조난자)은 VictimLayer라 제외
        float refY = _groundInit ? _bodyY : transform.position.y;
        if (Physics.Raycast(new Vector3(p.x, refY + 1.2f, p.z), Vector3.down, out var hit, 3f, GroundMask, QueryTriggerInteraction.Ignore))
            return Mathf.Min(hit.point.y, _base.y + MaxStep);
        return refY;
    }

    void Arrive()
    {
        Arrived = true;
        // 현장 도착: 마지막 구간의 도로 방향(가로/세로 중 가까운 쪽)으로 차를 나란히 맞춘다
        if (!Returning && path.Count >= 2)
        {
            Vector3 d = Flat(path[path.Count - 1] - path[path.Count - 2]);
            Vector3 road = Mathf.Abs(d.x) > Mathf.Abs(d.z) ? new Vector3(Mathf.Sign(d.x), 0, 0) : new Vector3(0, 0, Mathf.Sign(d.z));
            if (Vector3.Angle(Flat(Fwd), road) < 60f) _heading = Quaternion.LookRotation(road);
        }
        Debug.Log($"[SAR] {name}: {(Returning ? "복귀" : "출동")} 중 로봇과 최소 간격 {_minGap:0.00} m{(_minGap <= 0f ? " (겹침!)" : "")}, " +
                  $"다른 구급차와 최소 간격 {(_minCarGap < float.MaxValue ? _minCarGap.ToString("0.00") + " m" : "없음")}{(_minCarGap <= 0f ? " (겹침!)" : "")}");
        _minGap = _minCarGap = float.MaxValue;
        _shift = 0f;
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
        _stoppedTime = _lastStopLog = _stuckTime = 0f;
        Arrived = false;
        Debug.Log($"[SAR] {name}: 기지로 복귀 출발");
    }
}
