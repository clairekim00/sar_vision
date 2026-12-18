// 구급차: 경로 주행, 경광등 점멸, 도착 시 구조대원 하차
//   - 로봇이 앞을 막으면 정지 (로봇이 비켜 줌)
//   - 다른 구급차: 같은 방향이면 뒤따라가고, 서 있는 차가 길을 막으면 반대 차선으로 비켜 지나감.
//     서로 막으면 우선순위가 낮은 차가 갓길 쪽으로 후진해 길을 비켜 줌 (Yield).
//     우선순위: 환자를 태우고 복귀 > 출동 > 빈 차로 복귀, 같으면 먼저 출동한 차.
//     2026-11-30: 교착을 풀려고 겹침을 허용하던 규칙(2초 뒤 0 m, 6초 뒤·순환 10초 뒤 그냥 통과)을 없앰 → 어떤 경우에도 겹치지 않음
//     2026-12-08: 줄 서서 기다리는 차는 추월하지 않음, 반대 차선은 30 m 앞 마주 오는 차까지 확인,
//     마주 막히면 반대 차선에 들어간 차가 비킴, 교차로·기지 진입로에는 막혀도 정차하지 않음 (진입로 11대 교착)
//   - 기지: 복귀하는 차는 기지 20 m 앞에서 바로 들어가 사라짐 (나가는 차와 기지 앞에서 겹치던 문제)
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
    public float robotStopGap = 0.6f;       // 이동 직전 안전장치: 로봇 차체와 이보다 가까워지면 멈춤
    public float parkRobotGap = 2.5f;       // 출동 중 로봇이 차체에서 이보다 가까우면 그 자리에 정차하지 않고 지나가길 기다림 (최대 15초)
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

    /// <summary>
    /// 수평 광선(o에서 d 방향)이 차체 바닥 사각형에 처음 닿는 거리 (안 닿거나 o가 차체 안이면 0). 라이다가 구급차를 보게 함.
    /// 구급차에는 충돌체가 없어 로봇 라이다가 못 보고 부딪혀 가며 돌았음 (2026-12-18: 105·85·1406초 대기의 공통 원인).
    /// 충돌체를 넣으면 바퀴 높이·후진·FreeAt·NavGrid 등 ~0 마스크 검사가 모두 바뀌어서 라이다에서만 따로 계산한다.
    /// </summary>
    public float RayHit(Vector3 o, Vector3 d, float max)
    {
        Vector3 f = Flat(Fwd).normalized, r = Vector3.Cross(Vector3.up, f), q = Flat(o) - Flat(transform.position);
        float px = Vector3.Dot(q, r), pz = Vector3.Dot(q, f), dx = Vector3.Dot(d, r), dz = Vector3.Dot(d, f);
        if (Mathf.Abs(px) < HalfWidth && Mathf.Abs(pz) < HalfLength) return 0f;
        float t0 = 0f, t1 = max;
        if (!Slab(px, dx, HalfWidth, ref t0, ref t1) || !Slab(pz, dz, HalfLength, ref t0, ref t1)) return 0f;
        return t0;
    }

    static bool Slab(float p, float d, float h, ref float t0, ref float t1)
    {
        if (Mathf.Abs(d) < 1e-6f) return Mathf.Abs(p) <= h;
        float a = (-h - p) / d, b = (h - p) / d;
        if (a > b) { float t = a; a = b; b = t; }
        t0 = Mathf.Max(t0, a); t1 = Mathf.Min(t1, b);
        return t0 <= t1;
    }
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
    bool _crewWait;                         // 앞에 구조대원이 있어 멈춤 (사람 안전장치에 걸린 경우 포함)
    float _crewClear;
    // 사람 안전장치에 걸리게 한 '아직 구조되지 않은 조난자' (구조대원이면 null).
    // 2026-12-02: 길에 누운 조난자 0.31 m 앞에서 9분 멈춤 — CrewInPath·CrewNearFront·Blocker가 구조대원만 봐서
    // 반대 차선으로 옮겼다가 1초 뒤 '길이 비었다'며 돌아오기를 521번 반복, 후진도 안 함.
    Transform _victimBlock;
    Transform _passingVictim;               // 반대 차선으로 비켜 지나가는 중인 조난자
    float _victimStuck;                     // 조난자 때문에 막혀 있는 시간 (멈췄다 조금 가다 다시 막히는 반복 포함)
    bool _victimStuckLogged;
    int _victimTries;                       // 조난자를 비켜 가려고 차선을 옮긴 횟수 (0: 아직, 1: 한쪽, 2: 반대쪽까지)
    float _victimLastLog;
    const float CurbShift = 1.2f;           // 조난자가 왼쪽(반대 차선 쪽)에 누워 있을 때 갓길 쪽으로 붙는 거리 (m)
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
        _dispatcher = FindAnyObjectByType<RescueDispatcher>();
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
        // 다음 지점이 차 뒤쪽(90° 넘게)이면 앞 검사는 빼고 경로만 봄 — 복귀 출발 때 갈 길과 반대인 정면 3.6 m 로봇에 105초 정지
        // (2026-12-18 Ambulance_7). 돌면서 로봇 쪽으로 쓸고 가는 것은 이동 직전 안전장치(robotStopGap)가 막음.
        bool turnAround = _i < path.Count && Vector3.Dot(Flat(LaneTarget(_i, shift)) - Flat(transform.position), f) < 0f;
        if (!turnAround && Mathf.Abs(Vector3.Dot(d, Vector3.Cross(Vector3.up, f))) < reach &&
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
        if (_crewWait && _victimBlock != null) return $"조난자 {_victimBlock.name} {P(VictimPos(_victimBlock))}";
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
        // 반대 차선으로 들어갈 때는 마주 오는 차를 멀리(30 m)까지 본다. VehicleInPath는 앞 약 14 m만 봐서
        // 추월하러 들어갔다가 복귀 차와 정면으로 막힘 (2026-12-07 Unity 진입로 교착)
        if (shift < -0.1f)
        {
            var on = OncomingInLane(shift, 30f);
            if (on != null) { _shiftFail = $"반대 차선에 마주 오는 {on.name}"; return false; }
        }
        // 로봇·사람은 여유 없이 검사: 도로 한가운데 선 로봇과 반대 차선 중심은 2.4 m(차체 사이 0.7 m)라 지나갈 수 있음.
        // 여유를 더하면 도로 위 조난자를 처치하는 구조대원 뒤에서 계속 서 있음 (2026-11-29). 실제 겹침은 이동 직전 안전장치가 막음.
        if (RobotInPath(0f, shift)) { _shiftFail = "반대 차선에 로봇"; return false; }
        if (CrewInPath(0f, shift)) { _shiftFail = "반대 차선에 구조대원"; return false; }
        _shiftFail = "";
        _shift = shift;
        _shiftClear = 0f;
        return true;
    }

    /// <summary>차선 shift 위에서 나를 향해 오는(정차하지 않은) 구급차가 range m 안에 있으면 그 차.</summary>
    RescueVehicle OncomingInLane(float shift, float range)
    {
        Vector3 me = Flat(transform.position), f = Flat(Fwd).normalized, r = Vector3.Cross(Vector3.up, f);
        float reach = HalfWidth * 2f + CarGap + CarResumeMargin;
        foreach (var v in All)
        {
            if (v == null || v == this || v.Arrived) continue;
            if (Vector3.Dot(Flat(v.Fwd).normalized, f) > -0.5f) continue;
            Vector3 d = Flat(v.transform.position) - me;
            float ahead = Vector3.Dot(d, f);
            if (ahead > -HalfLength && ahead < range && Mathf.Abs(Vector3.Dot(d, r) - shift) < reach) return v;
        }
        return null;
    }

    /// <summary>
    /// 반대 차선으로 추월해도 되는 차: 현장에 세운 차, 또는 다른 구급차 때문이 아닌 이유(로봇·사람)로 3초 넘게 서 있는 차.
    /// 앞차를 기다리며 줄 서 있는 차는 추월하지 않고 같이 기다림 — 줄 선 차를 추월하다 복귀 차와 마주 막혀 교착 (2026-12-07).
    /// </summary>
    static bool CanOvertake(RescueVehicle v) =>
        v.Arrived || (v.HeldBy == null && v._yieldTo == null && v._stoppedTime > 3f);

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
            {
                float g = BodyGap(transform.position, Flat(Fwd).normalized, v);
                _minCarGap = Mathf.Min(_minCarGap, g);
                if (g < 0f && _overlapLogged != v)
                {
                    // 진단: 처음 겹친 순간의 두 차 상태 (어디서 왜 겹치는지)
                    _overlapLogged = v;
                    Debug.Log($"[SAR] {name}: {v.name}와(과) 겹침 {g:0.00} m | 나 {P(transform.position)} {(Returning ? "복귀" : "출동")} 속도 {_speedNow:0.0} 차선이동 {_shift:0.0} " +
                              $"| 상대 {P(v.transform.position)} {(v.Arrived ? "정차" : v.Returning ? "복귀" : "출동")} 속도 {v.SpeedNow:0.0}");
                }
            }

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
        if (veh != null && veh.SpeedNow < 0.3f && _heldTime > 1.5f && Mathf.Approximately(_shift, 0f) && CanOvertake(veh) &&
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
            // 길에 누운 조난자도 완전히 지나야 돌아옴 (CrewInPath는 조난자를 안 봄)
            bool passedVictim = _passingVictim == null || !_passingVictim.gameObject.activeInHierarchy ||
                          Vector3.Dot(Flat(VictimPos(_passingVictim)) - Flat(transform.position), Flat(Fwd).normalized) < -(HalfLength + 3f);
            if (passed && passedVictim && _shiftClear > 1f && VehicleInPath(CarResumeMargin, 0f, alongside: true, includeParked: true) == null &&
                !RobotInPath(0f, 0f) && !CrewInPath(ResumeMargin, 0f))
            {
                _passing = null;
                _passingVictim = null;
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

        // 기지 20 m 앞이면 바로 들어감 (기지 앞에서 나가는 차와 겹치지 않게)
        if (Returning && RemainingDistance < 20f) { Arrive(); return; }

        // 비켜 주는 중이면 그것만 한다
        if (_yieldTo != null) { YieldStep(dt); return; }
        // 서로 기다리며 막힘(두 대가 서로를, 또는 순환) → 우선순위가 낮으면 비켜 줌
        if (HeldBy != null && _heldTime > 3f && (HeldBy.HeldBy == this || CycleLeader() != null) && ShouldYield(HeldBy))
        {
            StartYield(HeldBy);
            return;
        }

        // ── 길에 누운 조난자에 막힘 (2026-12-02 2차)
        // 1차 수정은 서 있는 동안만 시간을 셌고 속도가 0.3 m/s를 넘으면 기록을 지워서, '0.5초 서 있다 조금 가다 0.30 m에서 다시 막힘'
        // 반복(구급차 2호, Person_05_Curled)에서 후진 한 번 뒤 아무것도 안 함 → 조난자를 지나거나 사라질 때까지 기록을 유지하고 계속 셈.
        if (_victimBlock != null && !VictimStillAhead())
        {
            Debug.Log($"[SAR] {name}: 길에 누운 조난자 {_victimBlock.name}을(를) 지나감 ({_victimStuck:0}초 걸림)");
            ClearVictimBlock();
        }
        if (_victimBlock != null)
        {
            _victimStuck += dt;
            Vector3 vp = VictimPos(_victimBlock);
            Vector3 f0 = Flat(Fwd).normalized, r0 = Vector3.Cross(Vector3.up, f0);
            float side = Vector3.Dot(Flat(vp) - Flat(transform.position), r0);     // + 오른쪽, - 왼쪽
            if (_victimStuck - _victimLastLog >= 5f)
            {
                _victimLastLog = _victimStuck;
                Debug.Log($"[SAR] {name}: 조난자 {_victimBlock.name} 때문에 {_victimStuck:0}초째 막힘 ({(Returning ? "복귀" : "출동")}, 남은 거리 {RemainingDistance:0} m) " +
                          $"| 내 위치 {P(transform.position)} 방향 {P(Fwd)} 차선이동 {_shift:0.0} 후진 {_backed:0.0} m " +
                          $"| 조난자 {P(vp)} {(side < 0f ? "왼쪽" : "오른쪽")} {Mathf.Abs(side):0.0} m, 간격 {PersonGap(transform.position, f0, out _):0.00} m");
            }
            // 조난자 반대편으로 비켜 감: 1.5초 뒤 한 번, 12초 뒤에도 못 지나가면 한 번 더.
            // 매번 그 순간 조난자 반대편으로 — 조난자가 왼쪽이면 갓길 쪽, 오른쪽이면 반대 차선
            // (2026-12-02 주행 3: 두 번째를 '첫 시도와 반대쪽'으로 했더니 조난자가 있는 갓길 쪽으로 감)
            if ((_victimTries == 0 && _victimStuck > 1.5f) || (_victimTries == 1 && _victimStuck > 12f))
            {
                float shiftTo = side < 0f ? CurbShift : -2f * lane;
                _victimTries++;
                if (Mathf.Approximately(_shift, shiftTo))
                    Debug.Log($"[SAR] {name}: 조난자 {_victimBlock.name} 반대편 차선에 이미 있음 (차선이동 {_shift:0.0})");
                else if (shiftTo > 0f && !FreeAt(transform.position + r0 * (shiftTo - _shift), f0))
                    Debug.Log($"[SAR] {name}: 조난자 {_victimBlock.name}을(를) 갓길 쪽으로 비켜 갈 자리가 없음 (벽·잔해)");
                else if (TryShift(shiftTo))
                {
                    _passingVictim = _victimBlock;
                    Debug.Log($"[SAR] {name}: 길에 누운 조난자 {_victimBlock.name}을(를) {(shiftTo > 0f ? "갓길 쪽" : "반대 차선")}으로 비켜 지나감 " +
                              $"(조난자가 {(side < 0f ? "왼쪽" : "오른쪽")} {Mathf.Abs(side):0.0} m)");
                    _crewWait = false;
                    _crewClear = ResumeDelay;
                }
                else Debug.Log($"[SAR] {name}: 조난자 {_victimBlock.name}을(를) 비켜 갈 차선이 막힘 ({_shiftFail})");
            }
            if (_victimStuck > 30f && !_victimStuckLogged)
            {
                _victimStuckLogged = true;
                Debug.LogWarning($"[SAR] {name}: 조난자 {_victimBlock.name} 때문에 30초 넘게 못 지나감 ({(Returning ? "복귀" : "출동")}, 후진 {_backed:0.0} m, 차선이동 {_shift:0.0})");
            }
            // 목적지 30 m 안에서 막히면 5초 뒤 바로 정차 (로봇·다른 구급차에 막혔을 때처럼 구조대원이 걸어감)
            // (2026-12-02 주행 3: 목적지 10 m 앞에서 경로가 조난자 위를 지나 30초 동안 비켜 가기만 시도)
            if (!Returning && _victimStuck > 5f && RemainingDistance < 30f && CanParkHere())
            {
                Debug.Log($"[SAR] {name}: 목적지 근처에서 조난자 {_victimBlock.name}에 막혀 {RemainingDistance:0} m 앞에 정차 (구조대원이 걸어감)");
                ClearVictimBlock();
                Arrive();
                return;
            }
            // 영원히 서 있지 않게: 출동 중이면 30초 뒤 그 자리에 세우고 구조대원이 걸어감, 복귀 중이면 60초 뒤 기지로 들어간 것으로 처리
            if (!Returning && _victimStuck > 30f && CanParkHere())
            {
                Debug.LogWarning($"[SAR] {name}: 조난자 {_victimBlock.name} 때문에 30초 넘게 막혀 {RemainingDistance:0} m 앞에 정차 (구조대원이 걸어감)");
                ClearVictimBlock();
                Arrive();
                return;
            }
            if (Returning && _victimStuck > 60f)
            {
                Debug.LogWarning($"[SAR] {name}: 조난자 {_victimBlock.name} 때문에 60초 넘게 막혀 기지로 바로 복귀 처리");
                ClearVictimBlock();
                Arrive();
                return;
            }
        }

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
            // (누운 조난자에 막힌 경우는 위의 '길에 누운 조난자' 처리가 방향을 골라 비켜 감)
            if (_crewWait && _victimBlock == null && !Waiting && HeldBy == null && _stoppedTime > 1.5f && Mathf.Approximately(_shift, 0f) && TryShift(-2f * lane))
            {
                Debug.Log($"[SAR] {name}: 길에 있는 구조대원을 반대 차선으로 비켜 지나감");
                _crewWait = false;
                _crewClear = ResumeDelay;
            }
            // 로봇이 3초 넘게 길을 막으면 반대 차선으로 비켜 지나감 — 로봇도 구급차 앞에서 막혀 서로 기다리던 문제
            // (2026-12-17 Unity: 복귀 로봇과 정면 대치로 복귀 226초 중 약 155초 손실)
            // 이미 반대 차선이면 원래 차선으로 돌아가 비켜 감 (12-17 Unity: 반대 차선에서 교차로의 로봇에 다시 막혀 55초 정지).
            // 누운 조난자를 비켜 가는 중이면 돌아가지 않음 (CrewInPath는 조난자를 안 봄)
            // 비켜 간 뒤 RobotBypassMove m 움직이기 전에는 다시 옮기지 않음 — 로봇이 옆·뒤면 옮기자마자 안전장치(0.6 m)에 서서
            // 3초마다 차선을 왕복함 (2026-12-17 sharp1217b: 363번). 그동안은 로봇이 비킬 때까지 기다림.
            bool shifted = !Mathf.Approximately(_shift, 0f);
            if (Waiting && !_crewWait && _victimBlock == null && HeldBy == null && _stoppedTime > 3f && _sinceBypass > RobotBypassMove &&
                !(shifted && _passingVictim != null) && TryShift(shifted ? 0f : -2f * lane))
            {
                Debug.Log($"[SAR] {name}: 길에 있는 로봇을 {(shifted ? "원래" : "반대")} 차선으로 비켜 지나감");
                if (shifted) _passing = null;
                _sinceBypass = 0f;
                Waiting = false;
                _clearTime = ResumeDelay;
            }
            // 목적지 근처(30 m)에서만 그 자리에 세움 — 멀리서 차선에 세우면 그 차가 뒤차를 또 막아 줄이 생김 (2026-11-29)
            if (!Returning && _stoppedTime > 10f && RemainingDistance < 30f && CanParkHere())
            {
                Debug.Log($"[SAR] {name}: {why} 때문에 10초 넘게 막혀 {RemainingDistance:0} m 앞에 정차 (구조대원이 걸어감)");
                Arrive();
                return;
            }
            // 조난자 가까이에서 로봇(조난자를 확인하느라 서 있음)이나 다른 구급차에 막히면 여기 세우고 구조대원이 걸어간다.
            // 기지에 거의 다 와서 막히면 그 자리에서 복귀 처리.
            bool nearEnd = Returning ? RemainingDistance < 18f : RemainingDistance < earlyArriveDistance;
            if (nearEnd && (WaitTime > 1.5f || _heldTime > 1.2f) && CanParkHere())
            {
                Debug.Log($"[SAR] {name}: {(Waiting ? "로봇" : HeldBy != null ? HeldBy.name : "?")}이(가) 길을 막고 있어 {RemainingDistance:0} m 앞에 정차");
                Arrive();
                return;
            }
            // 구조대원이 차 바로 앞에서 3초 넘게 못 지나가면 천천히 물러나 길을 내줌 (최대 5 m)
            // (2026-11-29: 들것 앞 0.25 m에 선 구급차와 그 차에 막힌 구조대원이 서로 기다리며 25초 멈춤)
            // 길에 누운 조난자에 막혀도 물러남 (물러나야 반대 차선으로 꺾어 돌아갈 공간이 생김)
            if (_crewWait && !Waiting && HeldBy == null && _backed < 5f &&
                ((_stoppedTime > 3f && CrewNearFront()) || (_victimStuck > 3f && VictimNearFront())))
                BackUp(dt);
            return;
        }
        _backed = Mathf.Max(0f, _backed - _speedNow * dt * 0.5f);

        if (to.magnitude < (last ? 0.6f : 1.5f))
        {
            if (last) { if (CanParkHere()) Arrive(); else _speedNow = 0f; return; }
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

        // 로봇도 같은 안전장치: 로봇 차체와 robotStopGap 안으로 더 가까워지면 움직이지 않음
        // (갓길로 들어가는 마지막 구간에서 서 있는 로봇과 겹침, 2026-11-29 -0.34 m)
        // 2026-11-30: 0.2 → 0.6 m. 0.2 m까지 붙은 뒤 그 자리에 정차해 로봇이 차와 들것 사이에 갇힘
        if (_robot != null)
        {
            Vector3 rp = _robot.transform.position;
            float rNew = GapAt(newPos, fNew, rp, RobotHalfWidth), rCur = GapAt(transform.position, fCur, rp, RobotHalfWidth);
            if (rNew < robotStopGap && rNew < rCur - 1e-4f)
            {
                if (!Waiting) Debug.Log($"[SAR] {name}: 로봇에 너무 가까워 정지 (간격 {rCur:0.00} m)");
                Waiting = true;
                _clearTime = 0f;
                _speedNow = 0f;
                return;
            }
        }

        // 사람도 같은 안전장치: 구조대원·들것·조난자와 0.3 m 안으로 더 가까워지면 움직이지 않음 (교착 풀기 예외 없음)
        // (2026-11-30: 길의 구조대원을 반대 차선으로 비켜 가는 중 차선을 옮기며 구조대원을 깔고 지나감 —
        //  CrewInPath는 옮겨 갈 차선만 보고, 이동 직전 검사는 구급차·로봇만 했음)
        float pNew = PersonGap(newPos, fNew, out var person), pCur = PersonGap(transform.position, fCur, out _);
        if (pNew < 0.3f && pNew < pCur - 1e-4f)
        {
            if (!_crewWait && Time.time - _lastPersonLog > 5f)     // 같은 차는 5초에 한 번만 (1초에 두 번씩 반복되던 로그)
            {
                _lastPersonLog = Time.time;
                Debug.Log($"[SAR] {name}: 사람({person.name})에 너무 가까워 정지 (간격 {pCur:0.00} m)");
            }
            _crewWait = true;
            _crewClear = 0f;
            _speedNow = 0f;
            // 누운 조난자면 기록 (다른 조난자로 바뀌면 처음부터). 구조대원 때문이면 조난자 기록은 그대로 둠
            if (person != null && !Rescuers.Contains(person) && person != _victimBlock)
            {
                ClearVictimBlock();
                _victimBlock = person;
            }
            return;
        }
        // 다른 구급차: 어떤 경우에도 겹치지 않음 (교착은 우선순위가 낮은 차가 비켜 줘서 푼다)
        foreach (var v in All)
            {
                if (v == null || v == this) continue;
                float gNew = BodyGap(newPos, fNew, v), gCur = BodyGap(transform.position, fCur, v);
                bool yieldsToMe = v.HeldBy == this || v._yieldTo == this;   // 상대가 나를 기다리거나 비켜 주는 중이면 닿지만 않게
                float limit = yieldsToMe ? 0.05f : 0.3f;
                // 순환 대기에서 먼저 가는 차는 순환에 든 차와 닿지만 않으면 감 — 0.3 m에 막혀 순환이 안 풀림
                // (2026-12-18 5대 교착: 우회전하던 8의 뒤쪽이 반대 방향으로 선 10에 0.24 m, 더 돌면 0.03 m)
                if (_cycleLeader && WaitsOnMe(v)) limit = 0f;
                if (gNew < limit && gNew < gCur - 1e-4f)
                {
                    if (HeldBy != v) Debug.Log($"[SAR] {name}: {v.name}에 너무 가까워 정지 (간격 {gCur:0.00} m)");
                    // 서 있는 차에 막혔으면 반대 차선으로 비켜 지나가 본다
                    if (v.SpeedNow < 0.3f && Mathf.Approximately(_shift, 0f) && CanOvertake(v) && TryShift(-2f * lane))
                    {
                        _passing = v;
                        Debug.Log($"[SAR] {name}: 서 있는 {v.name}을(를) 반대 차선으로 비켜 지나감");
                    }
                    HeldBy = v;
                    _vehClearTime = 0f;
                    _speedNow = 0f;
                    _stuckTime += dt;
                    _lastHardBlock = Time.time;
                    if (_stuckTime > 6f && !Returning && RemainingDistance < 30f && CanParkHere())
                    {
                        Debug.Log($"[SAR] {name}: {v.name} 옆에서 6초 넘게 막혀 {RemainingDistance:0} m 앞에 정차 (구조대원이 걸어감)");
                        Arrive();
                    }
                    else if (_stuckTime > 2.5f && ShouldYield(v)) StartYield(v);
                    return;
                }
            }
        _stuckTime = Mathf.Max(0f, _stuckTime - dt);
        // 조난자 기록(_victimBlock)은 여기서 지우지 않음 — 조난자를 지나가거나 사라질 때만 (VictimStillAhead)
        if (_speedNow > 0.3f) _stoppedTime = _lastStopLog = 0f;
        _sinceBypass += Vector3.Distance(Flat(newPos), Flat(transform.position));
        _heading = newHeading;
        transform.position = newPos;
    }

    float _stuckTime;                       // 다른 구급차 때문에 움직이지 못한 시간 (교착 풀기용)
    bool _hasPatient;                       // 조난자를 태우고 복귀 중
    float _lastPersonLog = -99f;            // 사람 때문에 정지 로그를 마지막으로 남긴 시각
    RescueVehicle _yieldTo;                 // 길을 비켜 주는 상대
    float _yieldTime, _yieldMoved;
    RescueVehicle _overlapLogged;           // 겹침 진단 로그를 한 번만

    /// <summary>서로 막혔을 때 누가 먼저 가나: 환자 태운 복귀 2 > 출동 1 > 빈 차 복귀 0.</summary>
    int Priority => Returning ? (_hasPatient ? 2 : 0) : 1;

    /// <summary>v와 서로 막혔을 때 내가 비켜야 하는지 (서 있는 차·이미 비키는 차에는 비키지 않음 — 둘이 동시에 비키지 않게).</summary>
    /// 마주 보고 막혔으면 반대 차선에 들어가 있는(추월 중) 차가 비킨다 — 상대의 차선을 막고 있으므로 우선순위와 상관없이.
    /// (2026-12-07 Unity: 반대 차선의 출동 차가 우선순위가 높아 버티고, 자기 차선의 복귀 차는 뒤에 줄 선 차 때문에 못 물러나 교착)
    bool ShouldYield(RescueVehicle v)
    {
        if (v == null || v.Arrived || v._yieldTo == this) return false;
        if (Vector3.Dot(Flat(Fwd).normalized, Flat(v.Fwd).normalized) < -0.5f)
        {
            bool meWrong = _shift < -0.1f, vWrong = v._shift < -0.1f;
            if (meWrong != vWrong) return meWrong;
        }
        return Priority < v.Priority || (Priority == v.Priority && _seq > v._seq);
    }

    void StartYield(RescueVehicle v)
    {
        _yieldTo = v;
        _yieldTime = _yieldMoved = 0f;
        _freeFail = "";
        HeldBy = null;
        Debug.Log($"[SAR] {name}: {v.name}와(과) 서로 막힘 → 우선순위가 낮아 갓길 쪽으로 비켜 줌");
    }

    /// <summary>
    /// 비켜 주기: 갓길 쪽(오른쪽)으로 비스듬히 천천히 후진 (최대 8 m). 상대가 지나가거나 내 앞이 비면 끝.
    /// 뒤·옆에 벽·차·로봇·사람이 있으면 그 방향으로는 움직이지 않는다.
    /// </summary>
    void YieldStep(float dt)
    {
        var v = _yieldTo;
        _yieldTime += dt;
        _speedNow = 0f;
        Vector3 f = Flat(Fwd).normalized, r = Vector3.Cross(Vector3.up, f);
        bool gone = v == null || !v.isActiveAndEnabled ||
                    (BodyGap(transform.position, f, v) > 3f && v.VehicleInPath(0f, v._shift) != this && VehicleInPath(0f, _shift) != v);
        if (gone || _yieldTime > 25f)
        {
            if (!gone)
            {
                bool stuck = _yieldMoved < 0.5f;
                Debug.Log($"[SAR] {name}: {v.name}에게 25초 비켜 줬지만 안 풀림 (물러난 거리 {_yieldMoved:0.0} m{(stuck ? $", 못 움직인 이유: {_freeFail}" : "")}) → 다시 시도");
                // 한 걸음도 못 물러났으면 역할을 바꿔 상대가 비킴 (2026-12-17 Unity: 반대 차선의 추월 차가 0 m 비키기만 Play 끝까지 반복)
                if (stuck && !v.Arrived && v._yieldTo == null)
                {
                    Debug.Log($"[SAR] {name}: 못 물러나서 {v.name}이(가) 대신 비켜 줌");
                    v.StartYield(this);
                }
            }
            _yieldTo = null;
            _stuckTime = 0f;
            _cycleUntil = -1f;
            return;
        }
        if (_yieldMoved >= 8f) return;
        // 뒤로 + 갓길 쪽(오른쪽), 막히면 뒤로만
        foreach (var dir in new[] { -f * 1.4f + r * 0.7f, -f * 1.4f })
        {
            Vector3 np = transform.position + dir * dt;
            if (!FreeAt(np, f)) continue;
            transform.position = np;
            _yieldMoved += dir.magnitude * dt;
            return;
        }
    }

    /// <summary>차체를 p(방향 f)에 둬도 되는지: 다른 구급차와 겹치지 않고(0.3 m, 멀어지는 건 허용), 로봇·사람·벽과 닿지 않음.</summary>
    string _freeFail = "";                  // 진단용: FreeAt이 마지막으로 거부한 이유

    bool FreeAt(Vector3 p, Vector3 f)
    {
        Vector3 cur = transform.position, fc = Flat(Fwd).normalized;
        foreach (var o in All)
        {
            if (o == null || o == this) continue;
            float gNew = BodyGap(p, f, o);
            if (gNew < 0.3f && gNew < BodyGap(cur, fc, o) - 1e-4f) { _freeFail = $"구급차 {o.name}"; return false; }
        }
        if (_robot != null && GapAt(p, f, _robot.transform.position, RobotHalfWidth) < robotStopGap &&
            GapAt(p, f, _robot.transform.position, RobotHalfWidth) < GapAt(cur, fc, _robot.transform.position, RobotHalfWidth)) { _freeFail = "로봇"; return false; }
        float pn = PersonGap(p, f, out _);
        if (pn < 0.3f && pn < PersonGap(cur, fc, out _)) { _freeFail = "사람"; return false; }
        // 벽·큰 잔해 (바닥에서 0.6 m 위, 사람 레이어 제외). CheckBox와 같은 상자로 OverlapBox — 진단 로그에 물체 이름을 남기려고
        var hits = Physics.OverlapBox(Flat(p) + Vector3.up * (_bodyY + 1.2f), new Vector3(HalfWidth, 0.6f, HalfLength),
                                      Quaternion.LookRotation(f), GroundMask, QueryTriggerInteraction.Ignore);
        if (hits.Length > 0) { _freeFail = $"벽·잔해 {hits[0].name}"; return false; }
        return true;
    }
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

    /// <summary>안전장치에 걸리게 한 조난자가 차 앞쪽 가까이(차 길이 + 2.5 m, 옆 반폭 + 2 m) 있는지.</summary>
    bool VictimNearFront()
    {
        if (_victimBlock == null || !_victimBlock.gameObject.activeInHierarchy) return false;
        Vector3 f = Flat(Fwd).normalized, r = Vector3.Cross(Vector3.up, f);
        Vector3 d = Flat(VictimPos(_victimBlock)) - Flat(transform.position);
        float ahead = Vector3.Dot(d, f);
        return ahead > 0f && ahead < HalfLength + 2.5f && Mathf.Abs(Vector3.Dot(d, r)) < HalfWidth + 2f;
    }

    /// <summary>막았던 조난자가 아직 앞이나 옆 가까이(15 m 안, 차 뒤끝 + 1 m보다 앞, 옆 4.5 m 안)에 있는지. 지나갔거나 구조돼 사라지면 false.</summary>
    bool VictimStillAhead()
    {
        if (_victimBlock == null || !_victimBlock.gameObject.activeInHierarchy) return false;
        Vector3 f = Flat(Fwd).normalized, r = Vector3.Cross(Vector3.up, f);
        Vector3 d = Flat(VictimPos(_victimBlock)) - Flat(transform.position);
        float ahead = Vector3.Dot(d, f);
        return d.magnitude < 15f && ahead > -(HalfLength + 1f) && Mathf.Abs(Vector3.Dot(d, r)) < HalfWidth + 0.9f + 2.5f;
    }

    void ClearVictimBlock()
    {
        _victimBlock = null;
        _victimStuck = _victimLastLog = 0f;
        _victimStuckLogged = false;
        _victimTries = 0;
    }

    /// <summary>쓰러진 조난자 몸 중심 (PersonGap과 같은 캐시).</summary>
    static Vector3 VictimPos(Transform t)
    {
        if (!VictimCenters.TryGetValue(t, out var vc)) VictimCenters[t] = vc = RescueCrew.VictimCenter(t);
        return vc;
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
        // 뒤에 누운 조난자에게도 더 가까워지지 않게
        float pn = PersonGap(newPos, f, out _);
        if (pn < 0.3f && pn < PersonGap(transform.position, f, out _)) return;
        Vector3 rear = transform.position - f * (HalfLength + 0.05f) + Vector3.up * 1f;
        if (Physics.Raycast(rear, -f, 1f, ~0, QueryTriggerInteraction.Ignore)) return;
        if (_backed == 0f) Debug.Log(_victimBlock != null
            ? $"[SAR] {name}: 길에 누운 조난자 {_victimBlock.name}을(를) 돌아가려고 후진"
            : $"[SAR] {name}: 앞의 구조대원에게 길을 내주려고 후진");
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
    /// <summary>v에서 HeldBy를 따라가면 나에게 오는지 (v가 직접·간접으로 나를 기다림).</summary>
    bool WaitsOnMe(RescueVehicle v)
    {
        for (int k = 0; k < 12 && v != null; k++, v = v.HeldBy)
            if (v == this) return true;
        return false;
    }
    float _lastHardBlock = -99f;
    float _stoppedTime, _lastStopLog;       // 멈춰 서 있는 시간 (이유 상관없이)
    const float RobotBypassMove = 4f;       // 로봇을 비켜 차선을 옮긴 뒤 다시 옮기려면 이만큼 움직여야 함 (m)
    float _sinceBypass = 99f;               // 마지막 로봇 비켜 가기 뒤 움직인 거리 (m)

    float _parkWait;
    bool _parkWaitLogged;
    float _noParkWait;                      // 교차로·진입로에서 정차하지 못하고 기다린 시간
    bool _noParkLogged;
    RescueDispatcher _dispatcher;

    /// <summary>
    /// 출동 중 지금 자리에 정차해도 되는지. 로봇이 차체 parkRobotGap 안에 있으면 서서 로봇이 지나가길 기다린다
    /// (2026-11-30: 구조대원에 막혀 로봇 0.23 m 옆에 정차 → 로봇이 차와 들것 사이에 끼어 계속 부딪힘).
    /// 15초 넘게 안 비키면 교착을 피하려고 그냥 정차.
    /// </summary>
    bool CanParkHere()
    {
        if (Returning) return true;
        // 교차로·기지 진입로에서는 막혀도 세우지 않고 기다림 (정해진 정차 지점에 왔거나 60초 넘게 막히면 예외 — 영원히 서 있지 않게)
        bool atStop = _i == path.Count - 1 && RemainingDistance < 1.5f;
        if (!atStop && _dispatcher != null && _dispatcher.NoParkZone(transform.position) && _noParkWait < 60f)
        {
            _noParkWait += Time.deltaTime;
            if (!_noParkLogged)
            {
                _noParkLogged = true;
                Debug.Log($"[SAR] {name}: 교차로·진입로 {P(transform.position)}라 정차하지 않고 기다림");
            }
            return false;
        }
        if (_noParkWait >= 60f && _noParkLogged)
        {
            _noParkLogged = false;
            Debug.LogWarning($"[SAR] {name}: 교차로·진입로에서 60초 넘게 막혀 그 자리에 정차");
        }
        if (_robot == null) return true;
        float g = GapAt(transform.position, Flat(Fwd).normalized, _robot.transform.position, RobotHalfWidth);
        if (g >= parkRobotGap || _parkWait > 15f)
        {
            _parkWait = 0f;
            _parkWaitLogged = false;
            return true;
        }
        _parkWait += Time.deltaTime;
        if (!_parkWaitLogged)
        {
            _parkWaitLogged = true;
            Debug.Log($"[SAR] {name}: 로봇이 {g:0.0} m 옆에 있어 정차하지 않고 지나가길 기다림");
        }
        return false;
    }

    static readonly Dictionary<Transform, Vector3> VictimCenters = new Dictionary<Transform, Vector3>();
    static Transform _peopleRoot;

    /// <summary>
    /// 차체(중심 c, 방향 f)와 가장 가까운 사람 사이 거리: 걸어 다니는 구조대원·들것·부축받는 조난자(반지름 0.45 m)와
    /// 아직 구조되지 않은 조난자(몸 중심, 누운 키를 감안해 반지름 0.9 m).
    /// </summary>
    float PersonGap(Vector3 c, Vector3 f, out Transform who)
    {
        float best = float.MaxValue;
        who = null;
        foreach (var t in Rescuers)
        {
            if (t == null || !t.gameObject.activeInHierarchy) continue;
            float g = GapAt(c, f, t.position, 0.45f);
            if (g < best) { best = g; who = t; }
        }
        if (_peopleRoot == null) _peopleRoot = GameObject.Find("People")?.transform;
        if (_peopleRoot != null)
            foreach (Transform t in _peopleRoot)
            {
                if (!t.gameObject.activeInHierarchy || Rescuers.Contains(t)) continue;
                // 쓰러진 조난자는 움직이지 않으므로 중심을 한 번만 계산
                if (!VictimCenters.TryGetValue(t, out var vc)) VictimCenters[t] = vc = RescueCrew.VictimCenter(t);
                float g = GapAt(c, f, vc, 0.9f);
                if (g < best) { best = g; who = t; }
            }
        return best;
    }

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
            gameObject.SetActive(false);    // 바로 기지 안으로 (2초 서 있으면 나가는 차와 겹침)
            Destroy(gameObject);
            return;
        }
        // 구조대원 2명이 들것을 들고 하차 → 조난자 구조 → 탑승하면 기지로 복귀
        var go = new GameObject($"RescueCrew_{name}");
        Crew = go.AddComponent<RescueCrew>();
        Crew.Begin(this, victim, found =>
        {
            onLoaded?.Invoke(found);
            _hasPatient = found;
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
