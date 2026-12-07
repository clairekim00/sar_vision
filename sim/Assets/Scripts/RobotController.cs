// 궤도형 수색 로봇: 지도 전체를 구석구석 탐색하며, 센서 헤드를 천천히 360° 돌려 사방을 살핀다.
//
// 자동 탐색(기본):
//   1) 시작 시 장애물 지도(NavGrid)를 만들고, 지도 전체에 일정 간격으로 탐색 지점을 깐다
//      (도로·골목·건물 사이·무너진 건물 안쪽까지, 로봇이 갈 수 있는 곳만)
//   2) 가장 가까운 미방문 지점까지 길을 찾아 이동 (지나가며 근처 지점은 방문 처리)
//   3) 모든 지점을 방문하면 다시 처음부터
// 센서 헤드: 이동 중에도 scanSpeed(도/초)로 계속 360° 회전 → 사방을 빠짐없이 촬영
//
// 조작:
//   P 자동/수동 전환   W/S 전진/후진   A/D 회전   Shift 빠르게
//   C 헤드 회전 켜기/끄기   마우스 오른쪽 드래그: 헤드 팬·틸트   F 탐조등   V 시점 전환

using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;

public class RobotController : MonoBehaviour
{
    [Header("주행")]
    public bool autopilot = true;
    public float speed = 1.2f;              // m/s (천천히 꼼꼼하게)
    public float turnSpeed = 70f;           // 도/초
    public Vector3[] waypoints;             // (예비) 도로 순찰 경로 — explore가 꺼져 있을 때 사용

    [Header("탐색")]
    public bool explore = true;
    public Vector2 areaMin = new Vector2(-105f, -105f);
    public Vector2 areaMax = new Vector2(105f, 105f);
    public float viewpointSpacing = 12f;    // 탐색 지점 간격 (m)
    public float visitRadius = 5f;          // 이 거리 안으로 지나가면 방문 처리
    public float lookahead = 2.5f;          // 경로 추종 시 앞쪽 목표 거리
    public Transform obstaclePeople;        // 밟지 않도록 피할 조난자들
    public Vector3[] perimeterViewpoints;   // 바깥 탐색 지점: 건물 둘레 + 도로 (있으면 격자 대신 사용)
    public Vector3[] interiorViewpoints;    // 건물 안쪽 탐색 지점 (도착하면 멈춰서 한 바퀴 수색)
    public Vector3[] structureCenters;      // 헤드가 바라볼 건물·잔해 중심
    public float structureLookRange = 30f;
    public float interiorVisitRadius = 1.5f;

    [Header("센서 헤드")]
    public Transform pan;
    public Transform tilt;
    public bool scan = true;
    public float scanSpeed = 20f;           // 도/초 — 한 바퀴 18초
    [Range(-30f, 60f)] public float tiltAngle = 4f;    // 아래로 숙인 각도
    public Light spotlight;

    [Header("표시")]
    public Transform chassis;
    public bool showHud = true;
    public double baseLat = 37.5665;        // HUD 좌표 기준점
    public double baseLon = 126.9780;

    public float PanAngle => _panAngle;
    public bool Focusing => Time.time < _focusUntil;
    public bool Yielding { get; private set; }
    bool _givingWay, _giveWayFlip;      // 구급차에 길을 비켜 주는 중 / 비키는 쪽 반대로
    public bool Investigating => _investigating;
    public Vector3 InvestigateTarget => _invTarget;
    public bool Dwelling => Time.time < _dwellUntil;
    public int InteriorCount { get; private set; }
    public int InteriorVisited { get; private set; }

    // 미니맵용
    public NavGrid Grid { get; private set; }
    public IReadOnlyList<Vector3> Viewpoints => _viewpoints;
    public IReadOnlyList<bool> Visited => _visited;
    public IReadOnlyList<Vector3> CurrentPath => _path;
    public int Rounds { get; private set; }
    public int VisitedCount { get; private set; }

    float _focusUntil;
    Vector3 _focusPoint;

    // ───────── 외부 제어 (자율주행 3단계, 2026-12-02) ─────────
    // Python(src/autonomy)이 cmd_vel을 보내면 자체 탐색(정답 지도 NavGrid·탐색 지점)을 멈추고 그 속도로만 움직인다.
    // 명령이 cmdTimeout초 넘게 끊기면 정지. {"type":"drive","on":false}를 받으면 자체 탐색으로 돌아감.
    // 비상 정지(범퍼): 통신 지연과 상관없이 차체 앞 estopDistance 안에 장애물·조난자가 있으면 전진만 막는다.
    [Header("외부 제어 (Python 자율주행)")]
    public bool externalControl;
    public float cmdTimeout = 0.5f;
    public float maxExternalSpeed = 1.2f;
    public float estopDistance = 0.5f;
    public bool EStop { get; private set; }
    public float CmdLin => _cmdLin;
    public float CmdAng => _cmdAng;
    float _cmdLin, _cmdAng, _cmdTime = -99f;
    FrameStreamer _streamer;

    void OnStreamerMessage(SarMsg m)
    {
        if (m.type == "cmd_vel")
        {
            if (!externalControl) Debug.Log("[SAR] 외부 제어 시작: Python 자율주행이 로봇을 운전 (자체 탐색 멈춤)");
            externalControl = true;
            _cmdLin = m.lin;
            _cmdAng = m.ang;
            _cmdTime = Time.time;
        }
        else if (m.type == "look")
        {
            // Python 생존자 확인: 헤드(카메라)를 그 위치로 돌림. 몸체는 cmd_vel 그대로 (외부 제어 중 Focus는 헤드만 움직임)
            // 전에는 헤드가 몸체와 따로 360° 회전·±70° 훑기를 해서, 몸체가 사람을 향해도 카메라는 다른 쪽을 봄 (2026-12-06)
            Focus(new Vector3(m.x, transform.position.y, m.y), m.sec > 0f ? m.sec : 2f);
        }
        else if (m.type == "drive" && !m.on && externalControl)
        {
            externalControl = false;
            _path.Clear();
            _goal = -1;
            Debug.Log("[SAR] 외부 제어 끝: 자체 탐색으로 돌아감");
        }
    }

    /// <summary>범퍼: 지금 방향으로 estopDistance 앞에 차체가 닿는 물체(벽·큰 잔해·구급차·조난자)가 있는지.</summary>
    bool FrontBlocked()
    {
        Vector3 fwd = Quaternion.Euler(0, _yaw, 0) * Vector3.forward;
        Vector3 ahead = transform.position + fwd * estopDistance;
        if (BodyBlocked(ahead, _yaw, out _)) return true;
        if (AmbulanceBlocked(ahead) && !AmbulanceBlocked(transform.position)) return true;
        if (obstaclePeople != null)
            foreach (Transform p in obstaclePeople)
            {
                Vector3 d = Flat(p.position) - Flat(transform.position);
                float along = Vector3.Dot(d, fwd);
                if (along > 0f && along < 0.75f + estopDistance + 0.4f && Mathf.Abs(Vector3.Dot(d, Vector3.Cross(Vector3.up, fwd))) < 0.9f)
                    return true;
            }
        return false;
    }

    /// <summary>가까운 애매한 탐지: 이미 보고 있지 않으면 잠깐 멈춰서 바라본다.</summary>
    public bool Hold(Vector3 worldPos, float duration = 2.5f)
    {
        if (Focusing || !autopilot || externalControl) return false;
        Focus(worldPos, duration);
        return true;
    }

    /// <summary>멈춰서 헤드를 worldPos 쪽으로 돌려 duration초 동안 바라본다 (생존자 확인).</summary>
    public void Focus(Vector3 worldPos, float duration)
    {
        _focusPoint = worldPos;
        _focusUntil = Time.time + duration;
    }

    float _yaw, _panAngle, _speedNow, _sweepT, _blockedTime;
    int _wp;
    readonly List<Transform> _wheels = new List<Transform>();

    readonly List<Vector3> _viewpoints = new List<Vector3>();
    readonly List<bool> _visited = new List<bool>();
    readonly List<bool> _interior = new List<bool>();
    bool _investigating;
    Vector3 _invTarget;
    readonly System.Collections.Generic.List<(Vector3 pos, float time)> _lowConfVisited = new System.Collections.Generic.List<(Vector3, float)>();
    float _invUntil, _nextInvestigate, _dwellUntil;
    List<Vector3> _path = new List<Vector3>();
    int _pathIdx, _goal = -1;
    Vector3 _stuckPos;
    float _stuckTimer;

    void Start()
    {
        Application.runInBackground = true;
        _yaw = transform.eulerAngles.y;
        foreach (var t in GetComponentsInChildren<Transform>())
            if (t.name.StartsWith("Wheel") || t.name == "Sprocket") _wheels.Add(t);
        if (waypoints != null && waypoints.Length > 0) _wp = NearestWaypoint();
        if (explore) BuildExploration();
        _stuckPos = transform.position;
        _streamer = FindAnyObjectByType<FrameStreamer>();
        if (_streamer != null) _streamer.MessageReceived += OnStreamerMessage;
    }

    void OnDestroy()
    {
        if (_streamer != null) _streamer.MessageReceived -= OnStreamerMessage;
    }

    // ───────────────────────── 탐색 계획 ─────────────────────────
    void BuildExploration()
    {
        float t0 = Time.realtimeSinceStartup;
        Grid = NavGrid.Build(areaMin, areaMax, 1f, 0.8f, 0.45f, 1.6f, obstaclePeople, 0.6f);

        var start = Grid.CellOf(transform.position);
        Grid.NearestFree(start, 6, out start);
        var dist = Grid.Flood(start);

        var candidates = new List<Vector3>();
        if (perimeterViewpoints != null && perimeterViewpoints.Length > 0) candidates.AddRange(perimeterViewpoints);
        else
            for (float z = areaMin.y + viewpointSpacing / 2; z < areaMax.y; z += viewpointSpacing)
            for (float x = areaMin.x + viewpointSpacing / 2; x < areaMax.x; x += viewpointSpacing)
                candidates.Add(new Vector3(x, 0, z));

        foreach (var vp in candidates)
        {
            var c = Grid.CellOf(vp);
            if (!Grid.NearestFree(c, 3, out c)) continue;
            if (dist[c.x + c.y * Grid.w] < 0) continue;          // 갈 수 없는 곳
            _viewpoints.Add(Grid.Center(c.x, c.y));
            _visited.Add(false);
            _interior.Add(false);
        }
        if (interiorViewpoints != null)
            foreach (var p in interiorViewpoints)
            {
                var c = Grid.CellOf(p);
                if (!Grid.NearestFree(c, 2, out c) || dist[c.x + c.y * Grid.w] < 0) continue;
                _viewpoints.Add(Grid.Center(c.x, c.y));
                _visited.Add(false);
                _interior.Add(true);
                InteriorCount++;
            }
        Debug.Log($"[SAR] 탐색 지도 생성: {Grid.w}x{Grid.h} 칸, 탐색 지점 {_viewpoints.Count}개 (건물 안 {InteriorCount}) ({(Time.realtimeSinceStartup - t0) * 1000:0} ms)");
    }

    void MarkVisited()
    {
        Vector3 p = Flat(transform.position);
        for (int i = 0; i < _viewpoints.Count; i++)
        {
            if (_visited[i]) continue;
            float r = _interior[i] ? interiorVisitRadius : visitRadius;
            if ((Flat(_viewpoints[i]) - p).sqrMagnitude >= r * r) continue;
            _visited[i] = true;
            VisitedCount++;
            if (_interior[i])
            {
                InteriorVisited++;
                _dwellUntil = Time.time + 360f / Mathf.Max(5f, scanSpeed);   // 건물 안: 멈춰서 헤드 한 바퀴
            }
        }
    }

    bool PlanNext()
    {
        if (Grid == null || _viewpoints.Count == 0) return false;
        if (VisitedCount >= _viewpoints.Count)
        {
            for (int i = 0; i < _visited.Count; i++) _visited[i] = false;
            VisitedCount = 0;
            InteriorVisited = 0;
            Rounds++;
            Debug.Log($"[SAR] 전체 구역 탐색 {Rounds}회 완료 → 다시 처음부터");
        }

        var start = Grid.CellOf(transform.position);
        if (!Grid.NearestFree(start, 6, out start)) return false;
        var dist = Grid.Flood(start);

        int best = -1, bestD = int.MaxValue;
        for (int i = 0; i < _viewpoints.Count; i++)
        {
            if (_visited[i]) continue;
            var c = Grid.CellOf(_viewpoints[i]);
            int d = dist[c.x + c.y * Grid.w];
            if (d < 0) { _visited[i] = true; VisitedCount++; continue; }   // 막혀서 못 감
            if (d < bestD) { bestD = d; best = i; }
        }
        if (best < 0) return false;

        _goal = best;
        _path = Grid.PathTo(Grid.CellOf(_viewpoints[best]));
        _pathIdx = 0;
        return _path.Count > 0;
    }

    /// <summary>경로에서 '장애물 없이 곧장 갈 수 있는' 가장 먼 점 (최대 lookahead+2 m). 모서리·벽을 질러가지 않는다.</summary>
    Vector3 PathTarget()
    {
        Vector3 p = Flat(transform.position);
        while (_pathIdx < _path.Count - 1 && (Flat(_path[_pathIdx]) - p).magnitude < 1.0f) _pathIdx++;
        int best = _pathIdx;
        for (int j = _pathIdx + 1; j < _path.Count; j++)
        {
            if ((Flat(_path[j]) - p).magnitude > lookahead + 2f || !LineFree(p, _path[j])) break;
            best = j;
        }
        return _path[best];
    }

    bool LineFree(Vector3 a, Vector3 b)
    {
        float len = (Flat(b) - Flat(a)).magnitude;
        int n = Mathf.Max(1, Mathf.CeilToInt(len / 0.4f));
        for (int i = 1; i <= n; i++)
            if (!Grid.Free(Grid.CellOf(Vector3.Lerp(a, b, i / (float)n)))) return false;
        return true;
    }

    /// <summary>차체가 p에 있을 때 벽·큰 잔해와 겹치는지 (낮은 잔해는 넘어갈 수 있으므로 무시).</summary>
    static bool AmbulanceBlocked(Vector3 p)
    {
        foreach (var v in RescueVehicle.All)
            if (v != null && v.Overlaps(p, 0.75f, 0.75f)) return true;
        return false;
    }

    static readonly Vector3 BodyHalf = new Vector3(0.5f, 0.45f, 0.72f);   // 차체 검사 상자 (바닥에서 0.55~1.45 m: 낮은 잔해는 타고 넘음)
    readonly Collider[] _hitsNew = new Collider[16], _hitsCur = new Collider[16];

    /// <summary>
    /// p로 움직이면 단단한 물체(벽·기둥·차·큰 잔해·사람)에 부딪히는지. hit = 부딪힌 물체.
    /// 지금 이미 겹쳐 있는 물체는 '빠져나가는 방향'으로만 움직일 수 있다
    /// (예전에는 지금 위치가 겹쳐 있으면 검사를 건너뛰어서, 잔해 조각에 걸린 채 벽을 통과할 수 있었음).
    /// 잔해 더미(오목한 메시 충돌체)는 지면으로 보고 타고 넘는다 (높이는 Ground()가 처리).
    /// </summary>
    bool BodyBlocked(Vector3 p, float yaw, out Collider hit)
    {
        hit = null;
        var rot = Quaternion.Euler(0, yaw, 0);
        Vector3 cNew = p + Vector3.up * 1.0f, cCur = transform.position + Vector3.up * 1.0f;
        int nNew = Physics.OverlapBoxNonAlloc(cNew, BodyHalf, _hitsNew, rot, ~0, QueryTriggerInteraction.Ignore);
        if (nNew == 0) return false;
        int nCur = Physics.OverlapBoxNonAlloc(cCur, BodyHalf, _hitsCur, rot, ~0, QueryTriggerInteraction.Ignore);
        Vector3 move = cNew - cCur;
        for (int i = 0; i < nNew; i++)
        {
            var c = _hitsNew[i];
            if (c is MeshCollider mc && !mc.convex) continue;          // 잔해 더미 = 지면
            bool already = false;
            for (int j = 0; j < nCur; j++) if (_hitsCur[j] == c) { already = true; break; }
            if (!already) { hit = c; return true; }                     // 새로 닿음 → 부딪힘
            // 이미 겹친 물체: 그 물체 쪽으로 더 들어가면 막고, 멀어지는 쪽은 허용
            Vector3 toward = c.ClosestPoint(cCur) - cCur;
            if (toward.sqrMagnitude < 1e-6f) toward = c.bounds.center - cCur;   // 중심이 물체 안이면 물체 중심 쪽
            toward.y = 0;
            if (Vector3.Dot(move, toward) > 0f) { hit = c; return true; }
        }
        return false;
    }

    // 부딪힌 느낌: 살짝 튕겨 나오고 차체가 앞뒤로 덜컹
    float _bump, _bumpDir, _lastBumpLog;

    /// <summary>
    /// 애매하게 탐지된 지점을 가까이 가서 확인한다: target에서 2.5~5.5 m 떨어진 갈 수 있는 칸으로 이동 후 바라봄.
    /// 이미 확인 중이거나 최근에 확인했으면 false.
    /// </summary>
    public bool Investigate(Vector3 target, bool lowConf = false)
    {
        if (!autopilot || externalControl || Grid == null || _investigating || Focusing || Time.time < _nextInvestigate) return false;
        if ((Flat(target) - Flat(transform.position)).magnitude < 4.5f) return false; // 이미 충분히 가까움
        // 신뢰도 낮은 탐지로 이미 확인하러 갔던 곳(4 m, 150초)은 다시 가지 않음
        // (2026-11-29: 같은 잔해·불빛을 보러 55번 넘게 왔다 갔다 해서 한 바퀴를 30분 넘게 못 끝냄)
        _lowConfVisited.RemoveAll(v => Time.time - v.time > 150f);
        if (lowConf)
            foreach (var v in _lowConfVisited)
                if ((Flat(v.pos) - Flat(target)).magnitude < 4f) return false;

        var start = Grid.CellOf(transform.position);
        if (!Grid.NearestFree(start, 6, out start)) return false;
        var dist = Grid.Flood(start);
        var tc = Grid.CellOf(target);
        int best = -1, bestD = int.MaxValue;
        for (int dz = -6; dz <= 6; dz++)
        for (int dx = -6; dx <= 6; dx++)
        {
            int x = tc.x + dx, z = tc.y + dz;
            if (!Grid.Free(x, z)) continue;
            float r = new Vector2(dx, dz).magnitude * Grid.cell;
            if (r < 2.5f || r > 4f) continue;            // 3~4 m 앞까지
            int d = dist[x + z * Grid.w];
            if (d >= 0 && d < bestD) { bestD = d; best = x + z * Grid.w; }
        }
        if (best < 0) return false;

        _path = Grid.PathTo(new Vector2Int(best % Grid.w, best / Grid.w));
        if (_path.Count == 0) return false;
        _pathIdx = 0;
        _goal = -1;
        _invTarget = target;
        _investigating = true;
        _invUntil = Time.time + 40f;
        if (lowConf) _lowConfVisited.Add((target, Time.time));
        Debug.Log($"[SAR] 의심 지점 확인하러 이동: {LatLonText(target)} (경로 {_path.Count} m{(lowConf ? ", 낮은 신뢰도" : "")})");
        return true;
    }

    void EndInvestigate(bool look)
    {
        _investigating = false;
        _nextInvestigate = Time.time + 2f;
        _path.Clear();
        if (look) Focus(_invTarget, 4f);
    }

    int NearestWaypoint()
    {
        int best = 0;
        float bd = float.MaxValue;
        for (int i = 0; i < waypoints.Length; i++)
        {
            float d = (Flat(waypoints[i]) - Flat(transform.position)).sqrMagnitude;
            if (d < bd) { bd = d; best = i; }
        }
        return best;
    }

    static Vector3 Flat(Vector3 v) => new Vector3(v.x, 0, v.z);

    /// <summary>가장 가까운 건물·잔해 중심의 방향(차체 기준 각도). 범위 안에 없으면 false.</summary>
    bool NearestStructure(out float panAngle)
    {
        panAngle = 0f;
        if (structureCenters == null || structureCenters.Length == 0) return false;
        Vector3 p = Flat(transform.position);
        float best = structureLookRange * structureLookRange;
        int bi = -1;
        for (int i = 0; i < structureCenters.Length; i++)
        {
            float d = (Flat(structureCenters[i]) - p).sqrMagnitude;
            if (d < best) { best = d; bi = i; }
        }
        if (bi < 0) return false;
        Vector3 local = transform.InverseTransformPoint(structureCenters[bi]);
        panAngle = Mathf.Atan2(local.x, local.z) * Mathf.Rad2Deg;
        return true;
    }

    // ───────────────────────── 매 프레임 ─────────────────────────
    void Update()
    {
        // 수동 조작 없음 (2026-11-29): 로봇은 스스로 탐색하고 사람을 찾아 확인한다.
        // 화면 키(V 시점·Tab 구조대·M 지도)는 FollowCamera·SurvivorTracker에서 처리.
        float dt = Time.deltaTime;

        if (explore) MarkVisited();

        // ── 주행 목표 ──
        float targetSpeed = 0f;
        Yielding = false;
        float spd = speed;
        Vector3? steerTo = null;
        bool ext = externalControl;
        EStop = false;

        if (ext)
        {
            // Python 자율주행: 받은 속도 그대로 (끊기면 정지). 회전은 지도 기준 반시계 + → Unity yaw(시계 +)는 반대
            bool fresh = Time.time - _cmdTime < cmdTimeout;
            float v = fresh ? Mathf.Clamp(_cmdLin, -0.5f, maxExternalSpeed) : 0f;
            float w = fresh ? Mathf.Clamp(_cmdAng, -turnSpeed * Mathf.Deg2Rad, turnSpeed * Mathf.Deg2Rad) : 0f;
            if (v > 0f && FrontBlocked()) { v = 0f; EStop = true; }
            _yaw -= w * Mathf.Rad2Deg * dt;
            targetSpeed = v;
        }
        else if (Focusing || Dwelling)
        {
            targetSpeed = 0f;
        }
        else if (autopilot && _investigating)
        {
            bool arrived = _path.Count == 0 || (_pathIdx >= _path.Count - 1 && (Flat(_path[_path.Count - 1]) - Flat(transform.position)).magnitude < 1.2f);
            if (arrived) EndInvestigate(true);
            else if (Time.time > _invUntil) EndInvestigate(false);
            else { steerTo = PathTarget(); targetSpeed = spd; }
        }
        else if (autopilot && explore && Grid != null)
        {
            bool needPlan = _goal < 0 || _path.Count == 0 || _visited[_goal] ||
                            (_pathIdx >= _path.Count - 1 && (Flat(_path[_path.Count - 1]) - Flat(transform.position)).magnitude < 1.5f);
            if (needPlan) PlanNext();
            if (_path.Count > 0) { steerTo = PathTarget(); targetSpeed = spd; }
        }
        else if (autopilot && waypoints != null && waypoints.Length > 0)
        {
            if ((Flat(waypoints[_wp]) - Flat(transform.position)).magnitude < 1.5f) _wp = (_wp + 1) % waypoints.Length;
            steerTo = waypoints[_wp];
            targetSpeed = spd;
        }

        // 구급차 양보 (외부 제어 중에는 Python이 판단 — 구급차는 자체 안전장치로 로봇 앞에서 멈춤)
        if (!ext)
        foreach (var v in RescueVehicle.All)
        {
            if (v == null || v.Arrived) continue;              // 정차한 구급차는 아래 차체 겹침 검사로만 피함
            Vector3 tv = v.transform.position - transform.position;
            tv.y = 0;
            if (v.Waiting && v.WaitTime > 0.8f && tv.magnitude < 15f)
            {
                // 구급차가 나 때문에 서 있음 → 구급차 진행 방향의 옆으로 비켜 준다 (원래 있던 쪽으로)
                Vector3 vf = Flat(v.transform.forward).normalized;
                Vector3 side = Vector3.Cross(Vector3.up, vf);
                float s = Vector3.Dot(-tv, side) >= 0f ? 1f : -1f;
                if (_giveWayFlip) s = -s;
                steerTo = transform.position + side * s * 4f + vf * 1f;
                targetSpeed = spd;
                Yielding = true;
                _givingWay = true;
                break;
            }
            if (tv.magnitude < 7f && Vector3.Dot(transform.forward, tv.normalized) > 0.4f) { targetSpeed = Mathf.Min(targetSpeed, 0f); Yielding = true; }
        }
        if (!Yielding) { _givingWay = false; _giveWayFlip = false; }

        if (steerTo.HasValue)
        {
            Vector3 to = Flat(steerTo.Value) - Flat(transform.position);
            if (to.sqrMagnitude > 0.01f)
            {
                float targetYaw = Mathf.Atan2(to.x, to.z) * Mathf.Rad2Deg;
                _yaw = Mathf.MoveTowardsAngle(_yaw, targetYaw, turnSpeed * dt);
                float align = Mathf.Clamp01(1f - Mathf.Abs(Mathf.DeltaAngle(_yaw, targetYaw)) / 45f);
                targetSpeed *= align;                       // 방향을 돌리는 동안은 제자리 회전
            }
        }

        _speedNow = Mathf.MoveTowards(_speedNow, targetSpeed, (Yielding || EStop ? 8f : 3f) * dt);

        // 끼임 감지: 이동 명령 중인데 5초 동안 1 m도 못 가면 다른 지점으로
        if (autopilot && explore && !ext && !Focusing && !Yielding)
        {
            _stuckTimer += dt;
            if (_stuckTimer > 5f)
            {
                bool stuck = (Flat(transform.position) - Flat(_stuckPos)).magnitude < 1f && !Dwelling;
                if (stuck && _investigating) EndInvestigate(false);
                else if (stuck && _goal >= 0 && !_visited[_goal])
                {
                    _visited[_goal] = true;
                    VisitedCount++;
                    _goal = -1;
                }
                _stuckTimer = 0f;
                _stuckPos = transform.position;
            }
        }

        Vector3 fwd = Quaternion.Euler(0, _yaw, 0) * Vector3.forward;
        Vector3 pos = transform.position + fwd * _speedNow * dt;

        // 충돌: 벽을 뚫고 지나가지 않도록, 새 위치가 막히면 제자리 (경로 재계획은 끼임 감지가 처리)
        // 구급차 차체 안으로는 들어가지 않음 (구급차에는 충돌체가 없어서 따로 검사)
        bool hitAmbulance = AmbulanceBlocked(pos) && !AmbulanceBlocked(transform.position);
        Collider hitCol = null;
        if (Mathf.Abs(_speedNow) > 0.01f && (hitAmbulance || BodyBlocked(pos, _yaw, out hitCol)))
        {
            pos = transform.position;
            // 어느 정도 속도로 닿았으면 '쿵': 반대로 살짝 밀려나고 차체가 덜컹 (멈춰 있다 다시 미는 건 제외)
            if (Mathf.Abs(_speedNow) > 0.25f)
            {
                _bump = 1f;
                _bumpDir = Mathf.Sign(_speedNow);
                _speedNow = -_bumpDir * Mathf.Min(0.35f, Mathf.Abs(_speedNow) * 0.3f);
                if (Time.time - _lastBumpLog > 2f)
                {
                    _lastBumpLog = Time.time;
                    Debug.Log($"[SAR] 로봇 충돌: {(hitAmbulance ? "구급차" : hitCol != null ? hitCol.name : "?")} (위치 {transform.position.x:F1}, {transform.position.z:F1})");
                }
            }
            else _speedNow = 0f;
            // 튕겨 나온 뒤 다시 같은 곳에 부딪히는 반복도 '막힘'으로 셈 (한 번 부딪힐 때마다 0.5초)
            _blockedTime += _bump == 1f ? 0.5f : dt;
            if (_blockedTime > 1.5f)
            {
                _blockedTime = 0f;
                if (_givingWay) _giveWayFlip = !_giveWayFlip;  // 비키는 쪽이 막혔으면 반대쪽으로
                if (_investigating) EndInvestigate(false);
                else if (_goal >= 0 && !_visited[_goal]) { _visited[_goal] = true; VisitedCount++; }
                _goal = -1;
                _path.Clear();
            }
        }
        else _blockedTime = Mathf.Max(0f, _blockedTime - dt * 0.3f);   // 바로 0으로 두지 않음 (쿵-후진-쿵 반복 감지)

        // ── 지면 따라가기: 양쪽 궤도의 앞·뒤 4점에서 높이를 재서 차체 높이·기울기 결정 ──
        Vector3 right = Vector3.Cross(Vector3.up, fwd);
        const float halfLen = 0.7f, halfW = 0.57f;
        float hFL = Ground(pos + fwd * halfLen - right * halfW), hFR = Ground(pos + fwd * halfLen + right * halfW);
        float hBL = Ground(pos - fwd * halfLen - right * halfW), hBR = Ground(pos - fwd * halfLen + right * halfW);
        float hF = Mathf.Max(hFL, hFR), hB = Mathf.Max(hBL, hBR);     // 궤도는 높은 쪽에 걸친다
        float hL = Mathf.Max(hFL, hBL), hR = Mathf.Max(hFR, hBR);
        float maxH = Mathf.Max(hF, hB);
        float targetY = Mathf.Max((hF + hB) * 0.5f, maxH - 0.2f);
        float k = targetY > transform.position.y ? 18f : 9f;          // 올라탈 때는 빠르게, 내려올 때는 부드럽게
        pos.y = Mathf.Lerp(transform.position.y, targetY, 1f - Mathf.Exp(-k * dt));

        float pitch = Mathf.Atan2(hB - hF, halfLen * 2f) * Mathf.Rad2Deg;
        if (_bump > 0f)
        {
            // 충돌 순간 진행 방향으로 앞이 숙여졌다가 흔들리며 가라앉음 (약 0.5초)
            _bump = Mathf.MoveTowards(_bump, 0f, dt / 0.5f);
            float e = 1f - _bump;
            pitch += _bumpDir * 6f * _bump * Mathf.Cos(e * Mathf.PI * 3f);
        }
        float roll = Mathf.Atan2(hL - hR, halfW * 2f) * Mathf.Rad2Deg;
        var targetRot = Quaternion.Euler(Mathf.Clamp(pitch, -35, 35), _yaw, Mathf.Clamp(roll, -30, 30));
        transform.SetPositionAndRotation(pos, Quaternion.Slerp(transform.rotation, targetRot, 1f - Mathf.Exp(-12f * dt)));

        // ── 센서 헤드: 천천히 360° 회전 ──
        if (Focusing && pan != null)
        {
            Vector3 local = transform.InverseTransformPoint(_focusPoint);
            float want = Mathf.Atan2(local.x, local.z) * Mathf.Rad2Deg;
            _panAngle = Mathf.MoveTowardsAngle(_panAngle, want, 90f * dt);
        }
        else if (scan)
        {
            if (Dwelling || !NearestStructure(out float toward))
            {
                // 건물 안에서 멈춰 있을 때·주변에 건물이 없을 때: 천천히 360° 회전
                _panAngle = Mathf.DeltaAngle(0, _panAngle + scanSpeed * dt);
            }
            else
            {
                // 가장 가까운 건물 쪽을 중심으로 ±70° 천천히 훑기
                _sweepT += dt;
                float want = toward + Mathf.Sin(_sweepT * Mathf.PI * 2f / 9f) * 70f;
                _panAngle = Mathf.MoveTowardsAngle(_panAngle, want, scanSpeed * 1.5f * dt);
            }
        }
        if (pan != null) pan.localRotation = Quaternion.Euler(0, _panAngle, 0);
        if (tilt != null) tilt.localRotation = Quaternion.Euler(tiltAngle, 0, 0);

        // ── 바퀴 회전 ──
        float spin = _speedNow * dt / 0.13f * Mathf.Rad2Deg;
        foreach (var w in _wheels) w.Rotate(0, spin, 0, Space.Self);
    }

    float Ground(Vector3 p)
    {
        // 로봇 자신은 콜라이더가 없으므로 그냥 아래로 쏜다
        if (Physics.Raycast(new Vector3(p.x, transform.position.y + 1.5f, p.z), Vector3.down, out var hit, 6f, ~(1 << SurvivorTracker.VictimLayer), QueryTriggerInteraction.Ignore))
            return hit.point.y;
        return transform.position.y;
    }

    public Vector2 ToLatLon(Vector3 world)
    {
        double lat = baseLat + world.z / 111320.0;
        double lon = baseLon + world.x / (111320.0 * System.Math.Cos(baseLat * System.Math.PI / 180.0));
        return new Vector2((float)lat, (float)lon);
    }

    public string LatLonText(Vector3 world)
    {
        double lat = baseLat + world.z / 111320.0;
        double lon = baseLon + world.x / (111320.0 * System.Math.Cos(baseLat * System.Math.PI / 180.0));
        return $"{lat:0.00000}, {lon:0.00000}";
    }

    void OnGUI()
    {
        if (!showHud) return;
        float heading = (transform.eulerAngles.y + 360f) % 360f;

        var box = new Rect(10, 30, 430, 110);
        GUI.Box(box, GUIContent.none);
        string mode = externalControl ? (EStop ? "PYTHON AUTONOMY — E-STOP (범퍼)" : $"PYTHON AUTONOMY  v {_cmdLin:0.0} m/s  w {_cmdAng:0.0} rad/s")
                    : Focusing ? "TARGET LOCK" : Yielding ? "YIELD (구급차 대기)" : _investigating ? "INVESTIGATE (가까이 확인)"
                    : Dwelling ? "INDOOR SCAN (건물 내부 수색)" : "SEARCH MODE";
        Hud.Label(new Rect(18, 34, 420, 22), $"{mode}  [{(autopilot ? "자동 탐색" : "수동")}]  헤드 360° {(scan ? "ON" : "OFF")}  조명 {(spotlight != null && spotlight.enabled ? "ON" : "OFF")}");
        Hud.Label(new Rect(18, 54, 420, 22), $"Location : {LatLonText(transform.position)}   방향 {heading:000}°");
        float pct = _viewpoints.Count > 0 ? 100f * VisitedCount / _viewpoints.Count : 0f;
        Hud.Label(new Rect(18, 74, 420, 22), $"탐색 {VisitedCount}/{_viewpoints.Count} ({pct:0}%)  건물 안 {InteriorVisited}/{InteriorCount}{(Rounds > 0 ? $"  {Rounds + 1}회차" : "")}  {_speedNow:0.0} m/s");
        Hud.Label(new Rect(18, 98, 420, 40), "자동 탐색 전용 (수동 조작 없음)\nV 시점  Tab 구조대  M 지도");
    }
}
