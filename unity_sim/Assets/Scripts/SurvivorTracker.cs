// 생존자 추적·구조 요청:
//   1) Python 탐지 박스 → 촬영 당시 카메라 자세로 광선을 쏴 월드 위치 계산
//   2) 같은 자리(반경 mergeRadius)에서 confirmHits번 이상 잡히면 생존자로 확정
//   3) 확정 시: 로봇 정지·주시, 빨간 눈, 위치 마커, Python에 survivor_confirmed 전송(구조대 알림)
//   4) Python의 alert_ack 수신(또는 시간 초과) → 구조대 출동 → 도착 → 구조대원이 조난자를 구급차로 옮김 → 기지 복귀
//   화면: RESCUE TARGET 패널, 구조 요청 기록, 미니맵

using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using UnityEngine.InputSystem;

public class SurvivorTracker : MonoBehaviour
{
    /// <summary>조난자 충돌체 레이어 — 깊이 센서(박스 중앙 거리 측정) 시뮬레이션에만 사용.</summary>
    public const int VictimLayer = 8;

    public FrameStreamer streamer;
    public RobotController robot;
    public RobotEyes eyes;
    public RescueDispatcher dispatcher;

    [Header("확정 기준")]
    public float minConf = 0.35f;
    public float closeConf = 0.25f;        // 6 m 안에서는 이 정도면 탐지로 인정 (가까이 보면 오탐이 적음)
    public float closeRange = 6.5f;
    public float candidateConf = 0.15f;     // 이보다 높으면 '의심 지점' → 로봇이 가까이 가서 확인
    // 2026-11-29: 5 → 2 m, 4 → 2 m. 깊이 센서 위치가 정확(정답과 0.0 m)하므로 사람 한 명 크기로.
    // 넓으면 팔 든 사람 바로 뒤에 누운 사람이 '이미 찾은 사람'으로 묻혀 지나침 (누운 사람은 머리~발 1.8 m라 2 m)
    public float sameSurvivorRadius = 2f;  // 이미 확정된 생존자 근처면 같은 사람으로 봄
    public float confirmMaxRange = 20f;    // 이보다 멀면 확정하지 않고 다가가서 확인
    public float confirmMinBoxPx = 40f;    // 박스가 이보다 작으면(멀리 있는 작은 점) 다가가서 확인
    public float holdSeconds = 3f;         // 탐지되면 멈춰서 기다리는 시간
    public int maxHolds = 4;
    public float mergeRadius = 2f;
    public float rescuerRadius = 1.5f;     // 구조대원·들것·부축받는 조난자 주변은 탐지에서 제외 (예전 4 m)
    // 불빛 오탐 대책 (2026-11-29: 잔해 아래 불빛 하나가 5번 '생존자'로 확정됨)
    public float uncertainRadius = 5f;     // 깊이 센서가 박스 안 물체 표면을 못 찾아 바닥 기준으로 잡은 위치는 오차가 커서 넓게 묶음
    public float confirmPeakConf = 0.5f;   // 확정하려면 한 번은 이 신뢰도 이상 (정탐 70건 모두 0.50 이상, 오탐 일부는 0.31~0.49)
    public float falseSpotRadius = 8f;     // (2026-12-02: 4 → 8 m, 같은 잔해 더미를 방향만 바꿔 5~7 m 떨어진 자리로 다시 확정) 구조대가 '조난자 없음'이라고 확인한 자리 주변은 Play가 끝날 때까지 다시 확정하지 않음
    public int confirmHits = 4;
    public float minRange = 2.5f;          // 너무 가까운 물체(로봇 옆 잔해 등)는 제외
    public float minSize = 0.2f;           // 발·손만 보이는 경우도 허용          // 박스를 실제 크기(m)로 환산했을 때 사람 크기 범위
    public float maxSize = 2.6f;
    public int edgeMargin = 3;             // 화면 가장자리에 걸친(잘린) 박스 제외

    [Header("시뮬레이션 검증 (정답 위치와 비교, 판단에는 쓰지 않음)")]
    public Transform groundTruthPeople;
    public float gtMatchRadius = 2.5f;
    public float trackTimeout = 4f;
    public float maxRange = 40f;
    public float ackTimeout = 3f;

    [Header("미니맵 (월드 범위)")]
    public float mapHalfSize = 110f;
    public bool showMiniMap = true;         // M 키로 켜고 끔
    public float miniMapSize = 150f;        // 미니맵 한 변 (px). 2026-11-29: 260 → 150 (화면을 덜 가리게)
    public float[] streetLines = { -87f, -29f, 29f, 87f };
    public float streetWidth = 14f;

    public enum Stage { Tracking, Sending, Dispatched, Arrived, Evacuating, Done }

    public class Survivor
    {
        public int id;
        public Vector3 pos;
        public int hits;
        public float firstSeen, lastSeen, confirmedAt, sentAt;
        public float conf;
        public Stage stage;
        public bool confirmed;
        public bool noVictim;              // 구조대가 현장에서 조난자를 못 찾음 (오탐)
        public string latlon;
        public string snapshot;
        public GameObject marker;
        public RescueVehicle vehicle;
        public int holds;
        public float gtDist = -1f;         // 가장 가까운 실제 조난자까지 거리 (검증용)
        public bool IsTrue(float r) => gtDist >= 0 && gtDist <= r;
    }

    public int Rejected { get; private set; }

    Texture2D _gridTex;
    readonly List<Survivor> _tracks = new List<Survivor>();
    readonly List<Survivor> _confirmed = new List<Survivor>();
    Survivor _latest;
    int _nextId;

    void Start()
    {
        if (streamer != null) streamer.MessageReceived += OnMessage;
        // 씬에서 연결이 빠졌으면(예전 씬 파일) 찾아서 연결 — 없으면 구급차가 출동하지 않는다
        if (dispatcher == null) dispatcher = FindFirstObjectByType<RescueDispatcher>();
        if (dispatcher == null) Debug.LogError("[SAR] RescueDispatcher가 없습니다. SAR > Build Disaster City로 맵을 다시 만드세요.");
    }

    void OnDestroy()
    {
        if (streamer != null) streamer.MessageReceived -= OnMessage;
    }

    void OnMessage(SarMsg msg)
    {
        if (msg.type == "detections") HandleDetections(msg);
        else if (msg.type == "alert_ack") HandleAck(msg);
    }

    void HandleDetections(SarMsg msg)
    {
        if (msg.dets == null || msg.dets.Length == 0) return;
        if (!streamer.TryGetPose(msg.id, out var pose)) return;

        bool any = false;
        foreach (var d in msg.dets)
        {
            if (d.conf < candidateConf) continue;
            if (d.x1 <= edgeMargin || d.y1 <= edgeMargin || d.x2 >= msg.w - edgeMargin || d.y2 >= msg.h - edgeMargin)
            { Rejected++; continue; }

            // 위치 추정 (RGB-D 깊이 센서처럼): 박스 안 몇 점의 거리를 재서 사람 표면에 맞는 점을 사용,
            // 없으면 박스 아래쪽 중앙(발 근처)이 지면과 만나는 점
            float px = (d.x1 + d.x2) * 0.5f;
            RaycastHit hit = default;
            bool found = false;
            foreach (float fy in new[] { 0.5f, 0.3f, 0.7f, 0.85f })
            {
                var r = FrameStreamer.PixelRay(pose, px, d.y1 + (d.y2 - d.y1) * fy, msg.w, msg.h);
                if (Physics.Raycast(r, out var h, maxRange) && h.collider.gameObject.layer == VictimLayer) { hit = h; found = true; break; }
            }
            if (!found)
            {
                var ray = FrameStreamer.PixelRay(pose, px, d.y2 - (d.y2 - d.y1) * 0.08f, msg.w, msg.h);
                if (!Physics.Raycast(ray, out hit, maxRange, ~(1 << VictimLayer))) continue;
            }
            if (hit.distance < minRange) { Rejected++; continue; }

            // 박스 크기 → 실제 크기 (해당 거리에서 화면 1픽셀이 몇 m인지)
            float mPerPx = 2f * hit.distance * Mathf.Tan(pose.fov * 0.5f * Mathf.Deg2Rad) / msg.h;
            float size = Mathf.Max(d.x2 - d.x1, d.y2 - d.y1) * mPerPx;
            if (size < minSize || size > maxSize) { Rejected++; continue; }

            float robotDist = robot != null ? Vector3.Distance(Flat(robot.transform.position), Flat(hit.point)) : 99f;
            if (NearRescuer(hit.point)) continue;                       // 구조대원은 제외
            if (NearFalseSpot(hit.point)) { Rejected++; continue; }     // 구조대가 '없음'이라고 확인한 자리
            float radius = found ? sameSurvivorRadius : uncertainRadius;

            // 이미 확정된 생존자 → 다시 확인하러 가지 않고 위치·신뢰도만 갱신
            var known = ConfirmedNear(hit.point, radius);
            if (known != null)
            {
                known.lastSeen = Time.time;
                known.conf = Mathf.Max(known.conf, d.conf);
                continue;
            }

            // 멀거나 작은 박스는 확정하지 않고 다가가서 확인. 크기는 긴 쪽으로 판단:
            // 누운 사람은 박스가 납작해서 높이만 보면 늘 '작은 박스' (2026-11-30 진단: LyingBack_Indoor 284번 탐지·신뢰도 0.84인데
            // 높이 중앙값 13 px라 높이 40 px 조건을 4번만 통과 → 확정 못 함)
            bool tooFar = robotDist > confirmMaxRange || Mathf.Max(d.x2 - d.x1, d.y2 - d.y1) < confirmMinBoxPx;
            if (tooFar)
            {
                // 'person'이 보이면 그쪽으로 다가가서 확인
                if (d.conf >= candidateConf && robot != null) robot.Investigate(hit.point, lowConf: d.conf < minConf);
                continue;
            }

            float need = robotDist < closeRange ? closeConf : minConf;
            if (d.conf >= need)
            {
                any = true;
                var tr = AddObservation(hit.point, d.conf, radius);
                if (tr != null && !tr.confirmed && robot != null)
                {
                    // 빨간 박스 → 3~4 m까지 다가가고, 가까우면 멈춰서 기다리며 계속 확인
                    if (robotDist > 4.5f && robot.Investigate(tr.pos)) { }
                    else if (tr.holds < maxHolds && robot.Hold(tr.pos, holdSeconds)) tr.holds++;
                }
            }
            else if (robot != null && robotDist > 4.5f)
            {
                robot.Investigate(hit.point, lowConf: true);           // 신뢰도가 낮아도 'person'이면 다가가 봄
            }
            else
            {
                AddCandidate(hit.point, robotDist);
            }
        }
        if (any && eyes != null) eyes.SetDetected(true);
    }

    static Vector3 Flat(Vector3 v) => new Vector3(v.x, 0, v.z);

    // 의심 지점: 낮은 신뢰도로 2번 이상 잡히면 로봇에게 확인 요청
    readonly List<(Vector3 pos, int count, float last)> _candidates = new List<(Vector3, int, float)>();
    readonly List<(Vector3 pos, float time)> _investigated = new List<(Vector3, float)>();
    public int CandidateRequests { get; private set; }

    /// <summary>
    /// p 근처의 확정된 생존자. 이미 구급차에 태워 옮긴(이송 중·완료) 사람은 그 자리에 없으므로 제외
    /// (예전: 옮긴 뒤에도 그 자리 5 m가 계속 '찾은 곳'이라 근처의 다른 사람을 지나침).
    /// </summary>
    Survivor ConfirmedNear(Vector3 p, float radius = -1f)
    {
        if (radius < 0f) radius = sameSurvivorRadius;
        foreach (var s in _confirmed)
            if (StillThere(s) && Vector3.Distance(Flat(s.pos), Flat(p)) < radius) return s;
        return null;
    }

    // 구조대가 가서 '조난자 없음'을 확인한 자리 (오탐) — 같은 불빛·잔해를 반복해서 확정하지 않게.
    // 2026-11-30: 180초가 지나면 풀던 것을 없앰 (잔해는 움직이지 않으므로 3분 뒤 같은 잔해를 다시 확정할 이유가 없음)
    readonly List<(Vector3 pos, float time)> _falseSpots = new List<(Vector3, float)>();

    bool NearFalseSpot(Vector3 p)
    {
        foreach (var f in _falseSpots)
            if (Vector3.Distance(Flat(f.pos), Flat(p)) < falseSpotRadius) return true;
        return false;
    }

    static bool StillThere(Survivor s) => s.stage != Stage.Evacuating && s.stage != Stage.Done;

    bool NearRescuer(Vector3 p)
    {
        foreach (var t in RescueVehicle.Rescuers)
            if (t != null && t.gameObject.activeInHierarchy && Vector3.Distance(Flat(t.position), Flat(p)) < rescuerRadius) return true;
        foreach (var v in RescueVehicle.All)
            if (v != null && v.Overlaps(p, 1f, 1f)) return true;
        return false;
    }

    void AddCandidate(Vector3 p, float robotDist, bool force = false)
    {
        float now = Time.time;
        _candidates.RemoveAll(c => now - c.last > 4f);
        if (ConfirmedNear(p) != null) return;
        _investigated.RemoveAll(c => now - c.time > 90f);
        foreach (var c in _investigated)
            if (Vector3.Distance(Flat(c.pos), Flat(p)) < 3f) return;     // 예전 6 m

        int idx = _candidates.FindIndex(c => Vector3.Distance(Flat(c.pos), Flat(p)) < mergeRadius);
        (Vector3 pos, int count, float last) cand;
        if (idx < 0)
        {
            cand = (p, 1, now);
            _candidates.Add(cand);
            idx = _candidates.Count - 1;
        }
        else
        {
            cand = _candidates[idx];
            cand = (Vector3.Lerp(cand.pos, p, 0.5f), cand.count + 1, now);
            _candidates[idx] = cand;
        }
        int needCount = force ? 1 : 2;
        if (cand.count >= needCount && robot != null && robotDist < closeRange && robot.Hold(cand.pos, 2f))
        {
            _investigated.Add((cand.pos, now));
            _candidates.RemoveAt(idx);
        }
        else if (cand.count >= needCount && robot != null && robot.Investigate(cand.pos, lowConf: true))
        {
            CandidateRequests++;
            _investigated.Add((cand.pos, now));
            _candidates.RemoveAt(idx);
        }
    }

    Survivor AddObservation(Vector3 p, float conf, float radius)
    {
        float now = Time.time;
        // 이미 확정된 생존자 근처 → 같은 사람 (위치만 보정)
        var known = ConfirmedNear(p, radius);
        if (known != null)
        {
            known.lastSeen = now;
            known.conf = Mathf.Max(known.conf, conf);
            return known;
        }

        Survivor best = null;
        float bestD = Mathf.Max(mergeRadius, radius);
        foreach (var s in _tracks)
        {
            float dd = Vector2.Distance(new Vector2(s.pos.x, s.pos.z), new Vector2(p.x, p.z));
            if (dd < bestD) { bestD = dd; best = s; }
        }
        // 이미 확정된 생존자 근처면 위치만 보정
        if (best == null)
        {
            best = new Survivor { pos = p, firstSeen = now };
            _tracks.Add(best);
        }
        else
        {
            best.pos = Vector3.Lerp(best.pos, p, 1f / (best.hits + 1));
        }
        best.hits++;
        best.lastSeen = now;
        best.conf = Mathf.Max(best.conf, conf);

        if (!best.confirmed && best.hits >= confirmHits && best.conf >= confirmPeakConf) Confirm(best);
        return best;
    }

    void Confirm(Survivor s)
    {
        s.confirmed = true;
        s.id = ++_nextId;
        s.confirmedAt = Time.time;
        s.stage = Stage.Sending;
        s.latlon = robot != null ? robot.LatLonText(s.pos) : $"{s.pos.x:0.0}, {s.pos.z:0.0}";
        s.marker = MakeMarker(s.pos, s.id);
        s.gtDist = NearestTruth(s.pos);
        _confirmed.Add(s);
        _latest = s;

        if (robot != null) robot.Focus(s.pos, 4f);
        if (eyes != null) eyes.SetDetected(true, 4f);

        var ll = robot != null ? robot.ToLatLon(s.pos) : new Vector2(s.pos.z, s.pos.x);
        string json = string.Format(CultureInfo.InvariantCulture,
            "{{\"type\":\"survivor_confirmed\",\"survivor_id\":{0},\"lat\":{1:0.000000},\"lon\":{2:0.000000}," +
            "\"x\":{3:0.00},\"z\":{4:0.00},\"conf\":{5:0.00},\"hits\":{6},\"gt_dist\":{7:0.00}}}",
            s.id, ll.x, ll.y, s.pos.x, s.pos.z, s.conf, s.hits, s.gtDist);
        s.sentAt = Time.time;
        streamer.SendEvent(json);
        Debug.Log($"[SAR] 생존자 #{s.id} 확정: {s.latlon} → 구조대에 위치 전송 (검증: 정답까지 {s.gtDist:0.0} m, {(s.IsTrue(gtMatchRadius) ? "정탐" : "오탐")})");
    }

    float NearestTruth(Vector3 p)
    {
        if (groundTruthPeople == null) return -1f;
        float best = float.MaxValue;
        foreach (Transform t in groundTruthPeople)
        {
            var b = new Bounds(t.position, Vector3.zero);
            foreach (var r in t.GetComponentsInChildren<Renderer>()) b.Encapsulate(r.bounds);
            var c = b.ClosestPoint(p);
            float d = Vector2.Distance(new Vector2(c.x, c.z), new Vector2(p.x, p.z));
            if (d < best) best = d;
        }
        return best;
    }

    void HandleAck(SarMsg msg)
    {
        var s = _confirmed.Find(x => x.id == msg.survivor_id);
        if (s == null || s.stage != Stage.Sending) return;
        s.snapshot = msg.snapshot;
        DispatchRescue(s);
    }

    void DispatchRescue(Survivor s)
    {
        s.stage = Stage.Dispatched;
        if (dispatcher != null)
            s.vehicle = dispatcher.Dispatch(s.pos, s.id,
                onArrived: () =>
                {
                    s.stage = Stage.Arrived;
                    Debug.Log($"[SAR] 구조대 도착: 생존자 #{s.id}");
                },
                onLoaded: found =>
                {
                    s.noVictim = !found;
                    if (!found) _falseSpots.Add((s.pos, Time.time));
                    s.stage = found ? Stage.Evacuating : Stage.Done;
                    if (s.marker != null) Destroy(s.marker);
                    Debug.Log(found ? $"[SAR] 생존자 #{s.id} 구급차 탑승 → 기지로 이송" : $"[SAR] 생존자 #{s.id}: 현장에 조난자 없음 (오탐)");
                },
                onReturned: () =>
                {
                    if (s.stage == Stage.Evacuating) s.stage = Stage.Done;
                    Debug.Log($"[SAR] 생존자 #{s.id} 이송 완료");
                });
    }

    void Update()
    {
        var kb = Keyboard.current;
        if (kb != null && kb.mKey.wasPressedThisFrame) showMiniMap = !showMiniMap;
        float now = Time.time;
        _tracks.RemoveAll(s => !s.confirmed && now - s.lastSeen > trackTimeout);

        foreach (var s in _confirmed)
        {
            // Python 응답이 없으면 (구버전 등) 시간 초과 후 그냥 출동
            if (s.stage == Stage.Sending && now - s.sentAt > ackTimeout) DispatchRescue(s);

            if (s.marker != null)
            {
                float pulse = 1f + 0.25f * Mathf.Sin(now * 4f + s.id);
                var ring = s.marker.transform.Find("Ring");
                if (ring != null) ring.localScale = new Vector3(2.2f * pulse, 0.02f, 2.2f * pulse);
                if (s.stage == Stage.Arrived)
                {
                    var beam = s.marker.transform.Find("Beam");
                    if (beam != null) beam.GetComponent<Renderer>().sharedMaterial = AmbulanceFactory.Mat(new Color(0.2f, 1f, 0.3f), 0.5f, new Color(0.2f, 1.5f, 0.3f));
                }
            }
        }
    }

    GameObject MakeMarker(Vector3 p, int id)
    {
        var root = new GameObject($"SurvivorMarker_{id}");
        root.transform.position = p;
        var red = AmbulanceFactory.Mat(new Color(1f, 0.1f, 0.05f), 0.5f, new Color(2f, 0.15f, 0.05f));

        var beam = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        Destroy(beam.GetComponent<Collider>());
        beam.name = "Beam";
        beam.transform.SetParent(root.transform, false);
        beam.transform.localPosition = new Vector3(0, 4f, 0);
        beam.transform.localScale = new Vector3(0.12f, 4f, 0.12f);
        beam.GetComponent<Renderer>().sharedMaterial = red;

        var ring = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        Destroy(ring.GetComponent<Collider>());
        ring.name = "Ring";
        ring.transform.SetParent(root.transform, false);
        ring.transform.localPosition = new Vector3(0, 0.05f, 0);
        ring.transform.localScale = new Vector3(2.2f, 0.02f, 2.2f);
        ring.GetComponent<Renderer>().sharedMaterial = red;

        var lg = new GameObject("Light");
        lg.transform.SetParent(root.transform, false);
        lg.transform.localPosition = new Vector3(0, 2f, 0);
        var l = lg.AddComponent<Light>();
        l.type = LightType.Point;
        l.color = new Color(1f, 0.2f, 0.1f);
        l.range = 8f;
        l.intensity = 3f;
        foreach (var t in root.GetComponentsInChildren<Transform>()) t.gameObject.layer = FrameStreamer.OverlayLayer;
        return root;
    }

    // ───────────────────────── 화면 ─────────────────────────
    void OnGUI()
    {
        DrawRescuePanel();
        DrawAlertLog();
        if (showMiniMap) DrawMiniMap(new Rect(10, 150, miniMapSize, miniMapSize));
    }

    void DrawRescuePanel()
    {
        if (_latest == null) return;
        var s = _latest;
        float w = 470, h = 118;
        var r = new Rect(Screen.width - w - 10, Screen.height - h - 10, w, h);
        FrameStreamer.DrawRect(r, new Color(0.03f, 0.05f, 0.08f, 0.85f));

        bool flash = s.stage == Stage.Sending || Time.time - s.confirmedAt < 3f;
        var head = new Rect(r.x, r.y, w, 24);
        FrameStreamer.DrawRect(head, flash && Mathf.Repeat(Time.time * 2f, 1f) < 0.5f
            ? new Color(0.85f, 0.05f, 0.05f, 0.95f) : new Color(0.55f, 0.05f, 0.05f, 0.95f));
        Hud.Label(new Rect(r.x + 8, r.y + 3, w, 20), $"RESCUE TARGET #{s.id} : FOUND   (신뢰도 {s.conf:0.00})");

        Hud.Label(new Rect(r.x + 8, r.y + 30, w, 20), $"Location : {s.latlon}");
        string status;
        switch (s.stage)
        {
            case Stage.Sending:
                int dots = (int)(Time.time * 3f) % 4;
                status = "구조대에 위치 전송 중" + new string('.', dots);
                break;
            case Stage.Dispatched:
                float dist = s.vehicle != null ? s.vehicle.RemainingDistance : 0f;
                float eta = s.vehicle != null && s.vehicle.speed > 0 ? dist / s.vehicle.speed : 0f;
                status = $"전송 완료 ✓  구조대 출동 중 — 남은 거리 {dist:0} m, ETA {eta:0} s";
                break;
            case Stage.Arrived:
                status = "구조대 도착 ✓  " + (s.vehicle != null ? s.vehicle.StatusText : "구조 진행 중");
                break;
            case Stage.Evacuating:
                float back = s.vehicle != null ? s.vehicle.RemainingDistance : 0f;
                status = $"환자 이송 중 — 기지까지 {back:0} m";
                break;
            default:
                status = s.noVictim ? "현장 확인: 조난자 없음 (오탐)" : "기지 도착 ✓  이송 완료";
                break;
        }
        Hud.Label(new Rect(r.x + 8, r.y + 52, w - 16, 20), status);
        if (!string.IsNullOrEmpty(s.snapshot))
            Hud.Label(new Rect(r.x + 8, r.y + 74, w - 16, 20), $"사진: {s.snapshot}");
        Hud.Label(new Rect(r.x + 8, r.y + 94, w - 16, 20), $"발견 {_confirmed.Count}명  |  출동 {CountStage(Stage.Dispatched)}  |  구조 중 {CountStage(Stage.Arrived)}  |  이송 {CountStage(Stage.Evacuating)}  |  완료 {_confirmed.FindAll(x => x.stage == Stage.Done && !x.noVictim).Count}");
    }

    int CountStage(Stage st) => _confirmed.FindAll(x => x.stage == st).Count;

    void DrawAlertLog()
    {
        if (_confirmed.Count == 0) return;
        int n = Mathf.Min(6, _confirmed.Count);
        float w = 420, lh = 20, h = 26 + n * lh;
        var r = new Rect(10, Screen.height - h - 10, w, h);
        FrameStreamer.DrawRect(r, new Color(0.03f, 0.05f, 0.08f, 0.8f));
        int tp = _confirmed.FindAll(x => x.IsTrue(gtMatchRadius)).Count;
        Hud.Label(new Rect(r.x + 8, r.y + 3, w, 20), $"구조 요청 기록   (시뮬레이션 검증: 정탐 {tp}/{_confirmed.Count}, 걸러낸 박스 {Rejected})");
        for (int i = 0; i < n; i++)
        {
            var s = _confirmed[_confirmed.Count - 1 - i];
            string st = s.stage == Stage.Sending ? "전송 중" : s.stage == Stage.Dispatched ? "출동"
                      : s.stage == Stage.Arrived ? "구조 중" : s.stage == Stage.Evacuating ? "이송 중"
                      : s.noVictim ? "조난자 없음" : "이송 완료";
            string gt = s.gtDist < 0 ? "" : s.IsTrue(gtMatchRadius) ? "  검증 ✓" : "  검증 ✗(오탐)";
            Hud.Label(new Rect(r.x + 8, r.y + 24 + i * lh, w, lh), $"#{s.id}  {s.latlon}   [{st}]{gt}");
        }
    }

    void DrawMiniMap(Rect r)
    {
        FrameStreamer.DrawRect(r, new Color(0.05f, 0.08f, 0.1f, 0.85f));
        Vector2 ToMap(Vector3 w) => new Vector2(
            r.x + (w.x + mapHalfSize) / (2 * mapHalfSize) * r.width,
            r.y + (1f - (w.z + mapHalfSize) / (2 * mapHalfSize)) * r.height);
        float sc = r.width / (2 * mapHalfSize);

        // 도로
        foreach (var c in streetLines)
        {
            var a = ToMap(new Vector3(c, 0, 0));
            FrameStreamer.DrawRect(new Rect(a.x - streetWidth * sc / 2, r.y, streetWidth * sc, r.height), new Color(0.25f, 0.3f, 0.32f, 0.9f));
            var b = ToMap(new Vector3(0, 0, c));
            FrameStreamer.DrawRect(new Rect(r.x, b.y - streetWidth * sc / 2, r.width, streetWidth * sc), new Color(0.25f, 0.3f, 0.32f, 0.9f));
        }

        // 장애물 지도·탐색 지점·경로 (로봇 탐색 계획)
        if (robot != null && robot.Grid != null)
        {
            var g = robot.Grid;
            if (_gridTex == null) _gridTex = g.ToTexture(new Color(0.55f, 0.5f, 0.42f, 0.95f));
            var a = ToMap(new Vector3(g.min.x, 0, g.min.y + g.h * g.cell));
            var b = ToMap(new Vector3(g.min.x + g.w * g.cell, 0, g.min.y));
            GUI.DrawTexture(new Rect(a.x, a.y, b.x - a.x, b.y - a.y), _gridTex);

            var vps = robot.Viewpoints; var vis = robot.Visited;
            for (int i = 0; i < vps.Count; i++)
                Dot(ToMap(vps[i]), 3, vis[i] ? new Color(0.3f, 0.9f, 0.4f, 0.55f) : new Color(1f, 1f, 1f, 0.7f), null);
            var path = robot.CurrentPath;
            for (int i = 0; i < path.Count; i += 2) Dot(ToMap(path[i]), 2, new Color(0.3f, 0.8f, 1f, 0.9f), null);
        }

        // 구급차
        if (dispatcher != null)
            foreach (var v in dispatcher.Vehicles)
                if (v != null) Dot(ToMap(v.transform.position), 7, Color.white, new Color(1f, 0.2f, 0.2f));

        // 생존자
        foreach (var s in _tracks)
            if (!s.confirmed) Dot(ToMap(s.pos), 5, new Color(1f, 0.6f, 0.1f), null);
        foreach (var s in _confirmed)
        {
            if (s.stage == Stage.Evacuating || s.stage == Stage.Done) continue;   // 이미 옮김
            bool blink = s.stage != Stage.Arrived && Mathf.Repeat(Time.time * 2f, 1f) < 0.5f;
            Dot(ToMap(s.pos), blink ? 9 : 7, s.stage == Stage.Arrived ? new Color(0.2f, 1f, 0.3f) : new Color(1f, 0.15f, 0.1f), null);
        }

        // 로봇 (방향 표시)
        if (robot != null)
        {
            var p = ToMap(robot.transform.position);
            Dot(p, 8, new Color(0.3f, 0.8f, 1f), null);
            var f = robot.transform.forward;
            Dot(p + new Vector2(f.x, -f.z) * 8f, 4, new Color(0.3f, 0.8f, 1f), null);
        }
        if (_small == null)
        {
            _small = new GUIStyle(GUI.skin.label) { fontSize = 10, fontStyle = FontStyle.Bold };
            _small.normal.textColor = Color.white;     // 회색 기본 글씨는 지도 위에서 안 보임
        }
        Hud.Label(new Rect(r.x + 3, r.y + 1, r.width, 14), "MAP  [M]", _small);
        DrawLegend(new Vector2(r.x, r.yMax + 2));
    }

    GUIStyle _small;

    /// <summary>
    /// 지도 아래 범례 줄: 지도 위 점과 같은 색 점 + 흰 글씨. 지도 안에 넣으면 폭(150 px)이 좁아 잘려서 밖으로 뺌.
    /// </summary>
    void DrawLegend(Vector2 at)
    {
        var items = new (string label, Color col, Color? border)[]
        {
            ("로봇", new Color(0.3f, 0.8f, 1f), null),
            ("생존자", new Color(1f, 0.15f, 0.1f), null),
            ("구조대", Color.white, new Color(1f, 0.2f, 0.2f)),
        };
        const float dot = 7f, padX = 6f, gap = 10f, h = 18f;
        float w = padX;
        foreach (var it in items) w += dot + 4f + _small.CalcSize(new GUIContent(it.label)).x + gap;
        w += padX - gap;
        FrameStreamer.DrawRect(new Rect(at.x, at.y, w, h), new Color(0.05f, 0.08f, 0.1f, 0.85f));
        float x = at.x + padX, cy = at.y + h / 2f;
        foreach (var it in items)
        {
            Dot(new Vector2(x + dot / 2f, cy), dot, it.col, it.border);
            x += dot + 4f;
            float tw = _small.CalcSize(new GUIContent(it.label)).x;
            Hud.Label(new Rect(x, at.y + 2f, tw + 2f, h - 2f), it.label, _small);
            x += tw + gap;
        }
    }

    static void Dot(Vector2 c, float size, Color col, Color? border)
    {
        if (border.HasValue) FrameStreamer.DrawRect(new Rect(c.x - size / 2 - 1, c.y - size / 2 - 1, size + 2, size + 2), border.Value);
        FrameStreamer.DrawRect(new Rect(c.x - size / 2, c.y - size / 2, size, size), col);
    }
}
