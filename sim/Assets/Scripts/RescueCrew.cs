// 구조대원 팀 (구급차가 현장에 도착하면 생성):
//   하차 → 들것을 들고 조난자에게 걸어감(장애물 지도 경로) → 응급 처치(잔해 치우기)
//   → 걸을 수 있는 자세(서 있음·손 흔듦·앉음)면 일으켜 세워 부축, 아니면 들것에 실음
//   → 구급차로 돌아와 탑승 → done(조난자 찾음 여부) 호출 → 구급차가 기지로 복귀
//   신고 위치 근처에 사람이 없으면(오탐) 주변을 둘러보고 빈 들것으로 돌아온다.

using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class RescueCrew : MonoBehaviour
{
    public float walkSpeed = 1.6f;
    public float carrySpeed = 1.1f;
    public float supportSpeed = 0.9f;       // 걸을 수 있는 조난자를 양옆에서 부축하며 걷는 속도
    public float searchRadius = 3.5f;       // 신고 위치에서 이 거리 안의 사람을 찾는다
    public float carryHeight = 0.85f;       // 들것을 들었을 때 높이
    public float halfLength = 1.25f;        // 대열 중심 ↔ 구조대원 거리

    public string Status { get; private set; } = "하차 중";
    public bool OnFoot { get; private set; } = true;
    /// <summary>대열 중심 (카메라가 따라감).</summary>
    public Transform Focus => transform;

    static readonly HashSet<Transform> Taken = new HashSet<Transform>();

    // Play 모드 옵션이 도메인 재로드를 꺼서 static이 Play 사이에 남음 → 이전 Play에서 이송한 사람을 '조난자 없음'으로 판정 (2026-12-17)
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ResetStatics()
    {
        Taken.Clear();
        RescueVehicle.All.Clear();
        RescueVehicle.Rescuers.Clear();
    }
    static readonly string[] WalkablePoses = { "Standing", "Waving", "Sitting" };
    const int GroundMask = ~(1 << SurvivorTracker.VictimLayer);

    RescueVehicle _vehicle;
    Vector3 _reported;
    Action<bool> _done;

    readonly Transform[] _crew = new Transform[2];
    readonly Gait[] _gait = new Gait[2];
    Transform _stretcher;
    GameObject _patient;
    Transform _victim;
    Gait _victimGait;
    bool _victimWalks;
    float _stretcherY;
    float _groundY;
    Vector3 _victimFrom;
    float _victimBlend = 1f;

    public void Begin(RescueVehicle vehicle, Vector3 reported, Action<bool> done)
    {
        _vehicle = vehicle;
        _reported = reported;
        _done = done;
        StartCoroutine(Run());
    }

    IEnumerator Run()
    {
        var vt = _vehicle.transform;
        // 조난자 쪽 옆문으로 내린다 (예전: 차 뒤 3.4 m → 뒤에 선 구급차와 겹침).
        // 대열은 차와 나란히, 차 옆면에서 1.1 m 떨어진 곳에 선다.
        Vector3 carC = Flat(vt.position), carF = Flat(_vehicle.Fwd).normalized, carR = Vector3.Cross(Vector3.up, carF);
        float sideSign = Vector3.Dot(Flat(_reported) - carC, carR) >= 0f ? 1f : -1f;
        Vector3 door = carC + carR * sideSign * (RescueVehicle.HalfWidth + 1.1f);
        _groundY = vt.position.y;

        for (int k = 0; k < 2; k++)
        {
            var r = AmbulanceFactory.Rescuer(null).transform;
            r.name = $"Rescuer_{_vehicle.name}_{k}";
            // 깊이 센서 광선이 맞아야 위치가 정확히 잡히고 탐지 제외(NearRescuer)가 동작한다
            var col = r.gameObject.AddComponent<CapsuleCollider>();
            col.center = new Vector3(0, 0.9f, 0);
            col.height = 1.85f;
            col.radius = 0.3f;
            r.gameObject.layer = SurvivorTracker.VictimLayer;
            RescueVehicle.Rescuers.Add(r);
            _crew[k] = r;
            _gait[k] = new Gait(r, carrying: true);
        }
        _stretcher = AmbulanceFactory.Stretcher(null, out _patient).transform;
        // 들것에도 충돌체: 로봇이 두 구조대원 사이(들것)로 파고들지 않게 (VictimLayer라 지면·깊이 광선에는 안 걸림)
        var sc = _stretcher.gameObject.AddComponent<BoxCollider>();
        sc.center = new Vector3(0, -0.2f, 0);
        sc.size = new Vector3(0.7f, 0.9f, 2.0f);
        _stretcher.gameObject.layer = SurvivorTracker.VictimLayer;
        RescueVehicle.Rescuers.Add(_stretcher);
        _stretcherY = carryHeight;
        Place(door, carF, 0f);

        _victim = FindVictim(_reported);
        Vector3 goal = _victim != null ? VictimCenter(_victim) : _reported;
        if (_victim != null) Taken.Add(_victim);

        // ── 조난자에게 이동
        Status = _victim != null ? "조난자에게 이동 중" : "신고 위치로 이동 중";
        var path = MakePath(door, goal);
        yield return Walk(path, walkSpeed);

        // ── 들것을 조난자 옆에 나란히 내려놓기
        Vector3 toVictim = Flat(goal - transform.position);
        if (toVictim.sqrMagnitude < 0.01f) toVictim = transform.forward;
        yield return Turn(Vector3.Cross(Vector3.up, toVictim.normalized), 0.8f);
        yield return MoveStretcher(0.3f, 0.7f);

        if (_victim == null)
        {
            Status = "현장 수색 — 조난자 없음";
            Debug.Log($"[SAR] {_vehicle.name}: 신고 위치 주변 {searchRadius} m 안에 조난자 없음 (오탐)");
            yield return LookAround(3f, goal);
        }
        else
        {
            Status = "응급 처치 중";
            ClearDebris(goal);
            yield return Treat(3f, goal);

            _victimWalks = Array.Exists(WalkablePoses, p => _victim.name.Contains(p));
            if (_victimWalks)
            {
                Status = "조난자를 일으켜 세우는 중";
                yield return StandUp(_victim, 1.5f, Flat(door - _victim.position));
                _victimGait = new Gait(_victim, carrying: false);
                _victimFrom = _victim.position;
                _victimBlend = 0f;
                RescueVehicle.Rescuers.Add(_victim);
                Status = "부축 준비 중";
                yield return BeginSupport();
            }
            else
            {
                Status = "들것에 옮기는 중";
                yield return new WaitForSeconds(1f);
                _victim.gameObject.SetActive(false);
                _patient.SetActive(true);
            }
            Debug.Log($"[SAR] {_vehicle.name}: 조난자 {_victim.name} 구조 → {(_victimWalks ? "부축해서" : "들것으로")} 구급차로 이동");
        }
        yield return MoveStretcher(carryHeight, 0.7f);

        // ── 구급차로 돌아가기
        Status = _victim == null ? "구급차로 복귀 중" : _victimWalks ? "부축해서 구급차로 이동 중" : "들것으로 구급차까지 이송 중";
        var back = MakePath(transform.position, door);
        back.Add(door);
        yield return Walk(back, _victim == null ? walkSpeed : _victimWalks ? supportSpeed : carrySpeed);

        // ── 탑승: 차와 나란히 선 뒤 차 쪽으로 돌아서 옆문으로 들어가며 사라짐
        Status = "구급차 탑승";
        yield return Turn(carF, 0.5f);
        yield return Turn(-carR * sideSign, 0.6f);
        Vector3 from = transform.position, to = carC + carR * sideSign * 0.4f;
        for (float t = 0; t < 1f; t += Time.deltaTime / 1.2f)
        {
            Place(Vector3.Lerp(from, to, t), transform.forward, Time.deltaTime * walkSpeed * 0.5f);
            yield return null;
        }

        OnFoot = false;
        if (_minGap < float.MaxValue)
            Debug.Log($"[SAR] {_vehicle.name}: 구조대원 걷는 동안 로봇과 최소 간격 {_minGap:F2} m, 최대로 비킨 거리 {_sideMax:F1} m");
        foreach (var r in _crew) { RescueVehicle.Rescuers.Remove(r); Destroy(r.gameObject); }
        RescueVehicle.Rescuers.Remove(_stretcher);
        Destroy(_stretcher.gameObject);
        if (_victim != null && _victimWalks)
        {
            RescueVehicle.Rescuers.Remove(_victim);
            _victim.gameObject.SetActive(false);
        }
        _done?.Invoke(_victim != null);
        Destroy(gameObject);
    }

    // ───────────────────────── 대열 배치 ─────────────────────────

    /// <summary>대열 중심 c, 진행 방향 dir: 앞·뒤 구조대원이 들것 양 끝을 들고, 부축하는 조난자는 뒤 구조대원 옆.</summary>
    void Place(Vector3 c, Vector3 dir, float moved)
    {
        dir = Flat(dir).normalized;
        if (dir.sqrMagnitude < 1e-4f) dir = transform.forward;
        var rot = Quaternion.LookRotation(dir);
        _groundY = GroundY(c, _groundY);
        transform.SetPositionAndRotation(new Vector3(c.x, _groundY, c.z), rot);

        Vector3 right = Vector3.Cross(Vector3.up, dir);
        for (int k = 0; k < 2; k++)
        {
            // 들것: 앞·뒤 / 부축: 조난자 왼쪽(0)·오른쪽(1)
            Vector3 p = c + dir * (k == 0 ? halfLength : -halfLength);
            if (_supporting) p = Vector3.Lerp(p, c + right * (k == 0 ? -SupportSide : SupportSide), _supportBlend);
            p.y = GroundY(p, _groundY);
            _crew[k].SetPositionAndRotation(p, rot);
            _gait[k].Step(moved, Time.deltaTime);
        }
        _stretcher.SetPositionAndRotation(new Vector3(c.x, _groundY + _stretcherY, c.z), rot);

        if (_victim != null && _victimWalks && _victimGait != null)
        {
            // 부축: 두 구조대원 사이 (대열 중심)
            Vector3 slot = c;
            _victimBlend = Mathf.MoveTowards(_victimBlend, 1f, Time.deltaTime / 1.5f);
            slot = Vector3.Lerp(_victimFrom, slot, _victimBlend);
            slot.y = GroundY(slot, _groundY);
            _victim.SetPositionAndRotation(slot, rot);
            _victimGait.Step(moved, Time.deltaTime);
        }
    }

    // ── 부축: 걸을 수 있는 조난자는 구조대원 두 명이 양옆에서 부축 (2026-11-30, 예전: 들것 든 대열 뒤를 혼자 따라 걸음)
    const float SupportSide = 0.55f;        // 조난자 중심 ↔ 구조대원 중심 (어깨가 맞닿는 거리)
    bool _supporting;
    float _supportBlend;                    // 0 = 들것 대열(앞·뒤), 1 = 부축 대열(양옆)

    /// <summary>들것은 숨기고, 구조대원이 조난자 양옆으로 와서 팔을 감싼다 (대열 중심을 조난자 자리로 옮기며 1.2초).</summary>
    IEnumerator BeginSupport()
    {
        _supporting = true;
        _stretcher.gameObject.SetActive(false);         // 부축하는 동안 들것은 쓰지 않음
        // 조난자는 제자리(일어서며 구급차 쪽을 봄), 대열 중심이 조난자 자리로 옴
        Vector3 from = Flat(transform.position), to = Flat(_victim.position);
        Vector3 dir = Flat(_victim.forward).sqrMagnitude > 0.01f ? Flat(_victim.forward).normalized : transform.forward;
        _victimFrom = _victim.position;
        _victimBlend = 0f;
        for (float t = 0; t < 1f; t += Time.deltaTime / 1.2f)
        {
            float e = Mathf.SmoothStep(0, 1, t);
            _supportBlend = e;
            Place(Vector3.Lerp(from, to, e), dir, Time.deltaTime * 0.8f);
            yield return null;
        }
        _supportBlend = 1f;
        Place(to, dir, 0f);

        // 팔 자세 (어깨 관절: 기본 = 아래로 늘어뜨림, z+ = 오른쪽(+x)으로 들어 올림, x− = 앞으로)
        for (int k = 0; k < 2; k++)
        {
            float s = k == 0 ? 1f : -1f;                // 조난자가 있는 쪽: 구조대원 0은 오른쪽, 1은 왼쪽
            _gait[k].HoldArms = true;
            SetJoint(_crew[k], k == 0 ? "ShoulderR" : "ShoulderL", Quaternion.Euler(20f, 0, 55f * s));   // 안쪽 팔로 조난자 허리를 감쌈
            SetJoint(_crew[k], k == 0 ? "ShoulderL" : "ShoulderR", Quaternion.Euler(-70f, 0, 20f * s));  // 바깥 손으로 어깨에 걸친 조난자 손목을 잡음
        }
        _victimGait.HoldArms = true;
        SetJoint(_victim, "ShoulderL", Quaternion.Euler(0, 0, -80f));   // 두 팔을 구조대원 어깨에 걸침
        SetJoint(_victim, "ShoulderR", Quaternion.Euler(0, 0, 80f));
        yield return new WaitForSeconds(0.3f);
    }

    static void SetJoint(Transform root, string joint, Quaternion local)
    {
        foreach (var t in root.GetComponentsInChildren<Transform>(true))
            if (t.name == joint) { t.localRotation = local; return; }
    }

    /// <summary>대열의 두 끝점 방향 (들것: 앞뒤, 부축: 좌우)과 중심에서 끝까지 거리.</summary>
    Vector3 FormationAxis(Vector3 dir) => _supporting ? Vector3.Cross(Vector3.up, Flat(dir).normalized) : Flat(dir).normalized;
    float FormationHalf => _supporting ? SupportSide : halfLength;

    // ── 로봇 피하기: 걷는 동안 로봇이 앞을 막으면 대열 전체가 옆으로 비켜서 지나감
    const float RobotRadius = 0.97f;        // 로봇 차체(반폭 0.6, 반길이 0.75)를 감싸는 원
    const float CrewRadius = 0.35f;
    const float AvoidMargin = 0.35f;
    const float SideSpeed = 1.2f;           // 옆걸음 속도 (m/s)
    const float MaxSide = 2.6f;             // 경로에서 최대 이만큼 비킴
    const float LookAhead = 4f;             // 대열 앞 끝에서 이 거리 안의 로봇을 고려
    RobotController _robot;
    float _side;                            // 경로 중심선에서 오른쪽(+)으로 비킨 거리

    /// <summary>대열 중심선과 로봇 중심 사이에 필요한 거리 (부축하는 조난자가 옆에 있으면 더 넓게).</summary>
    float Clearance => RobotRadius + CrewRadius + AvoidMargin + (_supporting ? SupportSide : 0f);

    IEnumerator Walk(List<Vector3> path, float speed)
    {
        Vector3 pos = Flat(transform.position);     // 경로 위 기준점 (대열 중심 = pos + 오른쪽 * _side)
        Vector3 dir = transform.forward;
        _side = 0f;
        int i = 0;
        float settle = 0f;
        float blockedFor = 0f, nextReplan = 3f;     // 안전장치에 막힌 시간 (교착 풀기)
        // 경로 끝에 도착해도 비켜 있던 만큼은 경로로 돌아온다 (로봇이 계속 막고 있으면 최대 6초까지만)
        while (i < path.Count || (Mathf.Abs(_side) > 0.02f && settle < 6f))
        {
            if (i >= path.Count) settle += Time.deltaTime;
            Vector3 right = Vector3.Cross(Vector3.up, Flat(dir).normalized);
            bool hold = AvoidRobot(pos, Flat(dir).normalized, right, out float wantSide);
            float side0 = _side;
            _side = Mathf.MoveTowards(_side, wantSide, SideSpeed * Time.deltaTime);

            float budget = hold ? 0f : speed * Time.deltaTime, moved = Mathf.Abs(_side - side0);
            Vector3 pos0 = pos, dir0 = dir;
            int i0 = i;
            Vector3 heading = dir;
            while (budget > 0f && i < path.Count)
            {
                Vector3 to = Flat(path[i]) - pos;
                float d = to.magnitude;
                if (d < 1e-3f) { i++; continue; }
                heading = to / d;
                float step = Mathf.Min(d, budget);
                pos += heading * step;
                budget -= step;
                moved += step;
                if (step >= d) i++;
            }
            dir = Vector3.Slerp(dir, heading, 1f - Mathf.Exp(-5f * Time.deltaTime));
            // 마지막 안전장치: 이번 걸음이 로봇에 더 파고드는 걸음이면 내딛지 않고 기다린다
            // (양쪽이 막힌 길에서 로봇이 옆·뒤에 서 있을 때 걸어 들어가던 문제, 2026-11-29 간격 -0.72 m)
            Vector3 cNew = pos + Vector3.Cross(Vector3.up, Flat(dir).normalized) * _side;
            float gNew = FormationGap(cNew, dir);
            float cNewGap = CarGap(cNew, FormationAxis(dir), FormationHalf, _vehicle);
            // 교착 풀기 (2026-11-29: 로봇은 구조대원 앞에서 서고, 구조대원은 로봇 쪽으로 못 걸어 2분 넘게 멈춤)
            //   3초 넘게 막히면 로봇·구급차 자리를 피해 경로를 다시 계산 (6초마다),
            //   8초 넘으면 닿지만 않게(0 m), 15초 넘으면 안전장치를 끄고 지나감 (마지막 수단)
            float robotLimit = blockedFor > 8f ? 0f : 0.15f, carLimit = blockedFor > 8f ? 0f : 0.1f;
            bool off = blockedFor > 15f;
            bool intoRobot = !off && gNew < robotLimit && gNew < FormationGap(transform.position, transform.forward) - 1e-4f;
            bool intoCar = !off && cNewGap < carLimit && cNewGap < CarGap(transform.position, FormationAxis(transform.forward), FormationHalf, _vehicle) - 1e-4f;
            if (intoRobot || intoCar)
            {
                pos = pos0; dir = dir0; i = i0; _side = side0; moved = 0f;
                cNew = Flat(transform.position);
                blockedFor += Time.deltaTime;
                if (blockedFor > nextReplan && path.Count > 0)
                {
                    nextReplan += 6f;
                    Vector3 target = path[path.Count - 1];
                    var np = MakePath(cNew, target, avoidRobot: true);
                    path.Clear();
                    path.AddRange(np);
                    i = 0;
                    pos = cNew;
                    Debug.Log($"[SAR] {_vehicle.name}: 구조대원이 {(intoRobot ? "로봇" : "구급차")}에 막혀 {blockedFor:0}초 → 경로 다시 계산");
                }
            }
            else
            {
                if (off && blockedFor < 1e5f) { Debug.Log($"[SAR] {_vehicle.name}: 구조대원이 15초 넘게 막혀 그대로 지나감"); blockedFor = 1e5f; }
                if (blockedFor < 1e5f) blockedFor = Mathf.Max(0f, blockedFor - Time.deltaTime);
            }
            Place(cNew, dir, moved);
            TrackGap();
            yield return null;
        }
        _side = 0f;     // 다음 Walk는 현재 위치(비킨 위치 포함)에서 새로 시작
    }

    /// <summary>
    /// 로봇이 대열이 지나갈 자리에 있으면 비킬 거리(wantSide, 오른쪽 +)를 정한다.
    /// 반환 true = 앞으로 가지 말고 멈춤 (옆으로 다 비키기 전에 부딪히거나, 양쪽이 다 막혀 기다려야 할 때).
    /// </summary>
    bool AvoidRobot(Vector3 pos, Vector3 dir, Vector3 right, out float wantSide)
    {
        wantSide = 0f;
        if (_robot == null) _robot = FindFirstObjectByType<RobotController>();
        if (_robot == null) return false;

        Vector3 rel = Flat(_robot.transform.position) - pos;
        float ahead = Vector3.Dot(rel, dir), lat = Vector3.Dot(rel, right);
        float need = Clearance;
        if (ahead < -halfLength - need || ahead > halfLength + need + LookAhead) return false;   // 앞뒤로 멀리 있음
        if (Mathf.Abs(lat) >= need) return false;       // 원래 경로로 가도 안 부딪힘 → 경로로 복귀

        // 로봇 왼쪽(lat - need)이나 오른쪽(lat + need)으로 비켜 감. 지금 비킨 쪽에 가까운 후보를 먼저 (좌우로 흔들리지 않게)
        float a = lat - need, b = lat + need;
        if (Mathf.Abs(a - _side) > Mathf.Abs(b - _side)) (a, b) = (b, a);
        bool hold;
        if (Mathf.Abs(a) <= MaxSide && Walkable(pos + right * a, dir)) wantSide = a;
        else if (Mathf.Abs(b) <= MaxSide && Walkable(pos + right * b, dir)) wantSide = b;
        else
        {
            // 양쪽 다 막힘 (좁은 길) → 지금 자리에서 로봇이 지나갈 때까지 기다림
            wantSide = _side;
            return ahead > -halfLength && ahead < halfLength + need + 0.5f;
        }
        // 아직 충분히 비키지 못했는데 로봇이 코앞이면 옆걸음만 하고 앞으로는 가지 않음
        hold = Mathf.Abs(lat - _side) < need && ahead > -halfLength - need && ahead < halfLength + need + 0.3f;
        return hold;
    }

    float _minGap = float.MaxValue;     // 걷는 동안 로봇 차체와 구조대원·들것 사이 최소 간격 (검증 로그용)
    float _sideMax;

    void TrackGap()
    {
        _sideMax = Mathf.Max(_sideMax, Mathf.Abs(_side));
        if (_robot == null) return;
        _minGap = Mathf.Min(_minGap, FormationGap(transform.position, transform.forward));
    }

    /// <summary>대열(중심 c, 방향 dir) = 앞·뒤 구조대원을 잇는 선분. 로봇 중심에서 선분까지 거리 - 반지름들 (0 이하면 겹침).</summary>
    float FormationGap(Vector3 c, Vector3 dir)
    {
        if (_robot == null) return float.MaxValue;
        Vector3 f = FormationAxis(dir) * FormationHalf;
        Vector3 rp = Flat(_robot.transform.position), a = Flat(c) - f, ab = 2f * f;
        float t = Mathf.Clamp01(Vector3.Dot(rp - a, ab) / ab.sqrMagnitude);
        return Vector3.Distance(rp, a + ab * t) - RobotRadius - CrewRadius;
    }

    /// <summary>대열 중심 c에서 앞·가운데·뒤 세 점이 장애물 지도에서 막히지 않았는지.</summary>
    bool Walkable(Vector3 c, Vector3 dir)
    {
        var g = _robot != null ? _robot.Grid : null;
        if (g == null) return true;
        Vector3 ax = FormationAxis(dir);
        foreach (float k in new[] { -FormationHalf, 0f, FormationHalf })
        {
            var cell = g.CellOf(c + ax * k);
            if (g.In(cell.x, cell.y) && !g.Free(cell)) return false;
        }
        return true;
    }

    IEnumerator Turn(Vector3 newDir, float seconds)
    {
        Vector3 c = Flat(transform.position), from = transform.forward;
        for (float t = 0; t < 1f; t += Time.deltaTime / seconds)
        {
            Place(c, Vector3.Slerp(from, newDir, t), Time.deltaTime * 0.8f);
            yield return null;
        }
        Place(c, newDir, 0f);
    }

    IEnumerator MoveStretcher(float height, float seconds)
    {
        float from = _stretcherY;
        for (float t = 0; t < 1f; t += Time.deltaTime / seconds)
        {
            _stretcherY = Mathf.Lerp(from, height, t);
            Place(Flat(transform.position), transform.forward, 0f);
            yield return null;
        }
        _stretcherY = height;
    }

    /// <summary>응급 처치: 두 사람이 조난자 쪽으로 몸을 숙이고 있음.</summary>
    IEnumerator Treat(float seconds, Vector3 victim)
    {
        for (float t = 0; t < seconds; t += Time.deltaTime)
        {
            foreach (var r in _crew)
            {
                var look = Flat(victim - r.position);
                if (look.sqrMagnitude > 0.01f)
                    r.rotation = Quaternion.Slerp(r.rotation, Quaternion.LookRotation(look) * Quaternion.Euler(28f, 0, 0), 4f * Time.deltaTime);
            }
            yield return null;
        }
    }

    IEnumerator LookAround(float seconds, Vector3 center)
    {
        for (float t = 0; t < seconds; t += Time.deltaTime)
        {
            for (int k = 0; k < 2; k++)
            {
                var look = Flat(center - _crew[k].position);
                if (look.sqrMagnitude < 0.01f) continue;
                float yaw = Mathf.Sin(t * 2f + k * 2f) * 70f;
                _crew[k].rotation = Quaternion.LookRotation(Quaternion.Euler(0, yaw, 0) * look);
            }
            yield return null;
        }
    }

    // ───────────────────────── 조난자 ─────────────────────────

    Transform FindVictim(Vector3 p)
    {
        var people = GameObject.Find("People");
        if (people == null) return null;
        Transform best = null;
        float bestD = searchRadius;
        foreach (Transform t in people.transform)
        {
            if (!t.gameObject.activeSelf || Taken.Contains(t)) continue;
            float d = Vector3.Distance(Flat(VictimCenter(t)), Flat(p));
            if (d < bestD) { bestD = d; best = t; }
        }
        return best;
    }

    internal static Vector3 VictimCenter(Transform t)
    {
        var rs = t.GetComponentsInChildren<Renderer>();
        if (rs.Length == 0) return t.position;
        var b = rs[0].bounds;
        foreach (var r in rs) b.Encapsulate(r.bounds);
        return b.center;
    }

    /// <summary>깔린 조난자 위 콘크리트 판을 치운다.</summary>
    static void ClearDebris(Vector3 victim)
    {
        var debris = GameObject.Find("VictimDebris");
        if (debris == null) return;
        foreach (Transform s in debris.transform)
            if (Vector3.Distance(Flat(s.position), Flat(victim)) < 2.2f) s.gameObject.SetActive(false);
    }

    /// <summary>쓰러지거나 앉아 있던 조난자를 서 있는 자세로 (관절 회전을 천천히 되돌림).</summary>
    IEnumerator StandUp(Transform v, float seconds, Vector3 face)
    {
        var joints = new List<(Transform t, Vector3 p0, Quaternion r0, Vector3 p1, Quaternion r1)>();
        foreach (var t in v.GetComponentsInChildren<Transform>(true))
        {
            Vector3 p1 = t.localPosition;
            Quaternion r1;
            switch (t.name)
            {
                case "Body": p1 = Vector3.zero; r1 = Quaternion.identity; break;
                case "Hips": p1 = new Vector3(0, 0.92f, 0); r1 = Quaternion.identity; break;
                case "Spine": case "Head": case "Elbow": case "Knee": case "HipR": case "HipL": r1 = Quaternion.identity; break;
                case "ShoulderR": r1 = Quaternion.Euler(0, 0, 8f); break;
                case "ShoulderL": r1 = Quaternion.Euler(0, 0, -8f); break;
                default: continue;
            }
            joints.Add((t, t.localPosition, t.localRotation, p1, r1));
        }
        if (face.sqrMagnitude < 0.01f) face = v.forward;
        Quaternion rootFrom = v.rotation, rootTo = Quaternion.LookRotation(Flat(face).normalized);
        for (float t = 0; t < 1f; t += Time.deltaTime / seconds)
        {
            float e = Mathf.SmoothStep(0, 1, t);
            foreach (var j in joints)
            {
                j.t.localPosition = Vector3.Lerp(j.p0, j.p1, e);
                j.t.localRotation = Quaternion.Slerp(j.r0, j.r1, e);
            }
            v.rotation = Quaternion.Slerp(rootFrom, rootTo, e);
            yield return null;
        }
        foreach (var j in joints) { j.t.localPosition = j.p1; j.t.localRotation = j.r1; }
        v.rotation = rootTo;
    }

    // ───────────────────────── 경로·지면 ─────────────────────────

    /// <summary>
    /// 장애물 지도로 경로 계산. 지도는 건물·잔해만 알기 때문에, 세워 둔 구급차 자리(+여유)를 잠시 막힌 칸으로 표시하고
    /// 경로를 구한 뒤 되돌린다 → 구급차 사이를 뚫고 가지 않고 돌아서 간다.
    /// </summary>
    static List<Vector3> MakePath(Vector3 from, Vector3 to, bool avoidRobot = false)
    {
        var robot = FindFirstObjectByType<RobotController>();
        var g = robot != null ? robot.Grid : null;
        var path = new List<Vector3>();
        if (g != null)
        {
            var stamped = new List<int>();
            foreach (var v in RescueVehicle.All)
                if (v != null) StampVehicle(g, v, CarMargin, stamped);
            if (avoidRobot) StampCircle(g, robot.transform.position, RobotRadius + CrewRadius + 0.4f, stamped);
            path = g.FindPath(from, to, 4);
            foreach (int idx in stamped) g.free[idx] = true;
        }
        if (path.Count == 0) path.Add(to);           // 지도에 길이 없으면 직선
        // 조난자 바로 앞(대열 중심이 1.6 m 떨어진 곳)에서 멈춤
        while (path.Count > 1 && Vector3.Distance(Flat(path[path.Count - 1]), Flat(to)) < 1.6f &&
               Vector3.Distance(Flat(path[path.Count - 2]), Flat(to)) < 1.6f)
            path.RemoveAt(path.Count - 1);
        return path;
    }

    const float CarMargin = 0.9f;   // 경로가 구급차 옆면에서 이만큼 떨어지게 (대열 반폭 + 여유)

    static void StampCircle(NavGrid g, Vector3 c, float r, List<int> stamped)
    {
        var lo = g.CellOf(c - new Vector3(r, 0, r));
        var hi = g.CellOf(c + new Vector3(r, 0, r));
        for (int z = lo.y; z <= hi.y; z++)
        for (int x = lo.x; x <= hi.x; x++)
        {
            if (!g.Free(x, z) || Vector3.Distance(g.Center(x, z), Flat(c)) > r) continue;
            int i = x + z * g.w;
            g.free[i] = false;
            stamped.Add(i);
        }
    }

    static void StampVehicle(NavGrid g, RescueVehicle v, float margin, List<int> stamped)
    {
        Vector3 c = Flat(v.transform.position), f = Flat(v.Fwd).normalized, r = Vector3.Cross(Vector3.up, f);
        float hw = RescueVehicle.HalfWidth + margin, hl = RescueVehicle.HalfLength + margin;
        float ext = Mathf.Sqrt(hw * hw + hl * hl);
        var lo = g.CellOf(c - new Vector3(ext, 0, ext));
        var hi = g.CellOf(c + new Vector3(ext, 0, ext));
        for (int z = lo.y; z <= hi.y; z++)
        for (int x = lo.x; x <= hi.x; x++)
        {
            if (!g.Free(x, z)) continue;
            Vector3 d = g.Center(x, z) - c;
            if (Mathf.Abs(Vector3.Dot(d, r)) < hw && Mathf.Abs(Vector3.Dot(d, f)) < hl)
            {
                int i = x + z * g.w;
                g.free[i] = false;
                stamped.Add(i);
            }
        }
    }

    /// <summary>대열(중심 c, 방향 dir)의 앞·가운데·뒤 점에서 구급차 차체까지 가장 가까운 거리 - 사람 반지름.</summary>
    /// 자기 구급차는 뺀다: 옆문에서 내려 방향을 틀 때 대열 끝이 자기 차에 가까워져 출발하자마자 막힘 (2026-11-29).
    /// 경로는 이미 자기 차를 피해서(CarMargin) 짜므로 걷다가 파고들 일은 없다.
    static float CarGap(Vector3 c, Vector3 dir, float halfLen, RescueVehicle own)
    {
        float best = float.MaxValue;
        Vector3 f0 = Flat(dir).normalized;
        foreach (var v in RescueVehicle.All)
        {
            if (v == null || v == own) continue;
            Vector3 vc = Flat(v.transform.position), vf = Flat(v.Fwd).normalized, vr = Vector3.Cross(Vector3.up, vf);
            for (int k = -1; k <= 1; k++)
            {
                Vector3 d = Flat(c) + f0 * (k * halfLen) - vc;
                float dx = Mathf.Max(Mathf.Abs(Vector3.Dot(d, vr)) - RescueVehicle.HalfWidth, 0f);
                float dz = Mathf.Max(Mathf.Abs(Vector3.Dot(d, vf)) - RescueVehicle.HalfLength, 0f);
                best = Mathf.Min(best, Mathf.Sqrt(dx * dx + dz * dz) - CrewRadius);
            }
        }
        return best;
    }

    static float GroundY(Vector3 p, float refY) =>
        Physics.Raycast(new Vector3(p.x, refY + 1.2f, p.z), Vector3.down, out var hit, 4f, GroundMask, QueryTriggerInteraction.Ignore)
            ? hit.point.y : refY;

    static Vector3 Flat(Vector3 v) => new Vector3(v.x, 0, v.z);

    /// <summary>다리·팔 흔들기 (걸은 거리에 맞춰 위상 진행).</summary>
    class Gait
    {
        readonly Transform _hl, _hr, _sl, _sr;
        readonly Quaternion _bhl, _bhr, _bsl, _bsr;
        readonly bool _carrying;
        float _phase, _amp;
        public bool HoldArms;               // 팔 자세를 밖에서 정함 (부축) → 다리만 움직임

        public Gait(Transform root, bool carrying)
        {
            _carrying = carrying;
            foreach (var t in root.GetComponentsInChildren<Transform>(true))
            {
                if (t.name == "HipL") _hl = t; else if (t.name == "HipR") _hr = t;
                else if (t.name == "ShoulderL") _sl = t; else if (t.name == "ShoulderR") _sr = t;
            }
            if (_hl) _bhl = _hl.localRotation; if (_hr) _bhr = _hr.localRotation;
            if (_sl) _bsl = _sl.localRotation; if (_sr) _bsr = _sr.localRotation;
        }

        public void Step(float moved, float dt)
        {
            _phase += moved / 1.3f * Mathf.PI * 2f;
            _amp = Mathf.MoveTowards(_amp, moved > 1e-4f ? 1f : 0f, dt * 4f);
            float s = Mathf.Sin(_phase) * _amp;
            if (_hl) _hl.localRotation = _bhl * Quaternion.Euler(28f * s, 0, 0);
            if (_hr) _hr.localRotation = _bhr * Quaternion.Euler(-28f * s, 0, 0);
            if (HoldArms) return;
            float arm = _carrying ? 0f : 22f * s;
            float hold = _carrying ? -8f : 0f;
            if (_sl) _sl.localRotation = _bsl * Quaternion.Euler(hold - arm, 0, 0);
            if (_sr) _sr.localRotation = _bsr * Quaternion.Euler(hold + arm, 0, 0);
        }
    }
}
