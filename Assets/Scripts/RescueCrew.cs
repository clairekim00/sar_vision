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
    public float searchRadius = 3.5f;       // 신고 위치에서 이 거리 안의 사람을 찾는다
    public float carryHeight = 0.85f;       // 들것을 들었을 때 높이
    public float halfLength = 1.25f;        // 대열 중심 ↔ 구조대원 거리

    public string Status { get; private set; } = "하차 중";
    public bool OnFoot { get; private set; } = true;
    /// <summary>대열 중심 (카메라가 따라감).</summary>
    public Transform Focus => transform;

    static readonly HashSet<Transform> Taken = new HashSet<Transform>();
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
        Vector3 rear = Flat(vt.position - vt.forward * 3.4f);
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
        RescueVehicle.Rescuers.Add(_stretcher);
        _stretcherY = carryHeight;
        Place(rear, -vt.forward, 0f);

        _victim = FindVictim(_reported);
        Vector3 goal = _victim != null ? VictimCenter(_victim) : _reported;
        if (_victim != null) Taken.Add(_victim);

        // ── 조난자에게 이동
        Status = _victim != null ? "조난자에게 이동 중" : "신고 위치로 이동 중";
        var path = MakePath(rear, goal);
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
                yield return StandUp(_victim, 1.5f, Flat(rear - _victim.position));
                _victimGait = new Gait(_victim, carrying: false);
                _victimFrom = _victim.position;
                _victimBlend = 0f;
                RescueVehicle.Rescuers.Add(_victim);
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
        var back = MakePath(transform.position, rear);
        back.Add(rear);
        yield return Walk(back, _victim != null && !_victimWalks ? carrySpeed : walkSpeed);

        // ── 탑승: 뒷문 쪽으로 들어가며 사라짐
        Status = "구급차 탑승";
        yield return Turn(Flat(vt.position - transform.position).normalized, 0.6f);
        Vector3 from = transform.position, to = Flat(vt.position - vt.forward * 2.2f);
        for (float t = 0; t < 1f; t += Time.deltaTime / 1.2f)
        {
            Place(Vector3.Lerp(from, to, t), transform.forward, Time.deltaTime * walkSpeed * 0.5f);
            yield return null;
        }

        OnFoot = false;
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

        for (int k = 0; k < 2; k++)
        {
            Vector3 p = c + dir * (k == 0 ? halfLength : -halfLength);
            p.y = GroundY(p, _groundY);
            _crew[k].SetPositionAndRotation(p, rot);
            _gait[k].Step(moved, Time.deltaTime);
        }
        _stretcher.SetPositionAndRotation(new Vector3(c.x, _groundY + _stretcherY, c.z), rot);

        if (_victim != null && _victimWalks && _victimGait != null)
        {
            Vector3 slot = c - dir * (halfLength + 0.2f) + Vector3.Cross(Vector3.up, dir) * 0.75f;
            _victimBlend = Mathf.MoveTowards(_victimBlend, 1f, Time.deltaTime / 1.5f);
            slot = Vector3.Lerp(_victimFrom, slot, _victimBlend);
            slot.y = GroundY(slot, _groundY);
            _victim.SetPositionAndRotation(slot, rot);
            _victimGait.Step(moved, Time.deltaTime);
        }
    }

    IEnumerator Walk(List<Vector3> path, float speed)
    {
        Vector3 pos = Flat(transform.position);
        Vector3 dir = transform.forward;
        int i = 0;
        while (i < path.Count)
        {
            float budget = speed * Time.deltaTime, moved = 0f;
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
            Place(pos, dir, moved);
            yield return null;
        }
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

    static Vector3 VictimCenter(Transform t)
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

    static List<Vector3> MakePath(Vector3 from, Vector3 to)
    {
        var robot = FindFirstObjectByType<RobotController>();
        var path = robot != null && robot.Grid != null ? robot.Grid.FindPath(from, to, 4) : new List<Vector3>();
        if (path.Count == 0) path.Add(to);           // 지도에 길이 없으면 직선
        // 조난자 바로 앞(대열 중심이 1.6 m 떨어진 곳)에서 멈춤
        while (path.Count > 1 && Vector3.Distance(Flat(path[path.Count - 1]), Flat(to)) < 1.6f &&
               Vector3.Distance(Flat(path[path.Count - 2]), Flat(to)) < 1.6f)
            path.RemoveAt(path.Count - 1);
        return path;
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
            float arm = _carrying ? 0f : 22f * s;
            float hold = _carrying ? -8f : 0f;
            if (_sl) _sl.localRotation = _bsl * Quaternion.Euler(hold - arm, 0, 0);
            if (_sr) _sr.localRotation = _bsr * Quaternion.Euler(hold + arm, 0, 0);
        }
    }
}
