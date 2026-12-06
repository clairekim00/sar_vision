// 진단 전용 (판단에는 쓰지 않음): 조난자별로 카메라에 보였을 때 모델이 잡았는지, 잡았으면 확정 조건 중 무엇에 걸렸는지 기록.
// 2026-11-30: "누워 있는 사람을 잘 못 잡는다" → 모델이 못 잡는 것인지, SurvivorTracker 조건(박스 높이·신뢰도·거리)에 걸리는 것인지 구분하려고 추가.
// 씬에 따로 넣지 않아도 Play 시작 때 FrameStreamer가 있으면 자동으로 붙는다. 60초마다, 그리고 Play를 멈출 때 요약을 남긴다.

using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;

public class VictimDiagnostics : MonoBehaviour
{
    public float viewRange = 25f;          // 이보다 먼 조난자는 '보임'으로 세지 않음
    public float logEvery = 60f;

    class Rec
    {
        public string name;
        public int seen, detected, okConf, okBox, okRange;
        public float maxConf, maxBoxH, minDist = float.MaxValue, firstSeen = -1f, firstDet = -1f;
        public readonly List<float> boxH = new List<float>();
    }

    FrameStreamer _streamer;
    SurvivorTracker _tracker;
    Transform _people;
    readonly List<(Transform t, string name)> _victims = new List<(Transform, string)>();   // Play 종료 때 오브젝트가 먼저 지워져도 요약을 쓸 수 있게 이름을 기억
    readonly Dictionary<Transform, Rec> _recs = new Dictionary<Transform, Rec>();
    float _start, _nextLog;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AutoAttach()
    {
        var s = FindFirstObjectByType<FrameStreamer>();
        if (s != null && s.GetComponent<VictimDiagnostics>() == null) s.gameObject.AddComponent<VictimDiagnostics>();
    }

    void Start()
    {
        _streamer = GetComponent<FrameStreamer>();
        _tracker = FindFirstObjectByType<SurvivorTracker>();
        _people = _tracker != null && _tracker.groundTruthPeople != null ? _tracker.groundTruthPeople : GameObject.Find("People")?.transform;
        if (_streamer == null || _people == null) { enabled = false; return; }
        foreach (Transform v in _people) _victims.Add((v, v.name));
        _streamer.MessageReceived += OnMessage;
        _start = Time.time;
        _nextLog = Time.time + logEvery;
    }

    void OnDestroy()
    {
        if (_streamer != null) _streamer.MessageReceived -= OnMessage;
        if (_recs.Count > 0) Summary("Play 종료");
    }

    void Update()
    {
        if (Time.time >= _nextLog) { _nextLog = Time.time + logEvery; Summary($"{Time.time - _start:0}초"); }
    }

    void OnMessage(SarMsg msg)
    {
        if (msg.type != "detections" || !_streamer.TryGetPose(msg.id, out var pose)) return;
        float t = Mathf.Tan(pose.fov * 0.5f * Mathf.Deg2Rad), aspect = (float)msg.w / msg.h;
        var inv = Quaternion.Inverse(pose.rotation);

        foreach (var (v, _) in _victims)
        {
            if (v == null || !v.gameObject.activeInHierarchy) continue;
            var rs = v.GetComponentsInChildren<Renderer>();
            if (rs.Length == 0) continue;
            var b = rs[0].bounds;
            foreach (var r in rs) b.Encapsulate(r.bounds);
            float dist = Vector3.Distance(pose.position, b.center);
            if (dist > viewRange) continue;

            // 화면 안 박스 (bounds 8꼭짓점 투영)
            float x1 = float.MaxValue, y1 = float.MaxValue, x2 = float.MinValue, y2 = float.MinValue;
            bool behind = false;
            for (int k = 0; k < 8; k++)
            {
                var c = new Vector3((k & 1) == 0 ? b.min.x : b.max.x, (k & 2) == 0 ? b.min.y : b.max.y, (k & 4) == 0 ? b.min.z : b.max.z);
                var l = inv * (c - pose.position);
                if (l.z < 0.1f) { behind = true; break; }
                float px = (l.x / (l.z * t * aspect) + 1f) * 0.5f * msg.w, py = (1f - l.y / (l.z * t)) * 0.5f * msg.h;
                x1 = Mathf.Min(x1, px); x2 = Mathf.Max(x2, px); y1 = Mathf.Min(y1, py); y2 = Mathf.Max(y2, py);
            }
            if (behind) continue;
            float cx = Mathf.Clamp((x1 + x2) * 0.5f, 0, msg.w), cy = Mathf.Clamp((y1 + y2) * 0.5f, 0, msg.h);
            if (x2 < 0 || x1 > msg.w || y2 < 0 || y1 > msg.h) continue;

            // 가려졌는지: 몸 중심·윗부분 중 하나라도 보이면 보임 (조난자 충돌체 또는 자기 몸에 먼저 닿으면 보임)
            if (!Visible(pose.position, b.center, v) && !Visible(pose.position, new Vector3(b.center.x, b.max.y - 0.1f, b.center.z), v)) continue;

            if (!_recs.TryGetValue(v, out var rec)) _recs[v] = rec = new Rec { name = v.name };
            rec.seen++;
            rec.minDist = Mathf.Min(rec.minDist, dist);
            if (rec.firstSeen < 0) rec.firstSeen = Time.time - _start;

            // 이 조난자의 화면 박스와 겹치는 탐지 중 신뢰도가 가장 높은 것
            SarDet best = null;
            if (msg.dets != null)
                foreach (var d in msg.dets)
                {
                    float ix = Mathf.Min(d.x2, x2) - Mathf.Max(d.x1, x1), iy = Mathf.Min(d.y2, y2) - Mathf.Max(d.y1, y1);
                    if (ix <= 0 || iy <= 0) continue;
                    float iou = ix * iy / ((d.x2 - d.x1) * (d.y2 - d.y1) + (x2 - x1) * (y2 - y1) - ix * iy);
                    if (iou < 0.1f) continue;
                    if (best == null || d.conf > best.conf) best = d;
                }
            if (best == null) continue;

            rec.detected++;
            if (rec.firstDet < 0) rec.firstDet = Time.time - _start;
            rec.maxConf = Mathf.Max(rec.maxConf, best.conf);
            float bh = best.y2 - best.y1, bl = Mathf.Max(best.x2 - best.x1, bh);   // 높이, 긴 쪽
            rec.maxBoxH = Mathf.Max(rec.maxBoxH, bh);
            rec.boxH.Add(bh);
            if (_tracker != null)
            {
                float robotDist = Vector3.Distance(new Vector3(pose.position.x, 0, pose.position.z), new Vector3(b.center.x, 0, b.center.z));
                float need = robotDist < _tracker.closeRange ? _tracker.closeConf : _tracker.minConf;
                if (best.conf >= need) rec.okConf++;
                if (bl >= _tracker.confirmMinBoxPx) rec.okBox++;            // SurvivorTracker와 같은 기준 (긴 쪽)
                if (robotDist <= _tracker.confirmMaxRange) rec.okRange++;
            }
        }
    }

    static bool Visible(Vector3 from, Vector3 to, Transform victim)
    {
        Vector3 d = to - from;
        if (!Physics.Raycast(from, d.normalized, out var hit, d.magnitude + 0.3f, ~0, QueryTriggerInteraction.Ignore)) return true;
        return hit.transform.IsChildOf(victim) || hit.distance > d.magnitude - 0.3f;
    }

    void Summary(string when)
    {
        var sb = new StringBuilder($"[SAR] 조난자별 탐지 진단 ({when}) — 보임: 화면 안·{viewRange:0} m 이내·안 가려짐 / 탐지: 박스가 겹치는 탐지(신뢰도 0.15 이상)");
        foreach (var (v, vname) in _victims)
        {
            if (!_recs.TryGetValue(v, out var r)) { sb.Append($"\n  {vname}: 아직 화면에 안 보임"); continue; }
            float med = r.boxH.Count > 0 ? r.boxH.OrderBy(x => x).ElementAt(r.boxH.Count / 2) : 0f;
            sb.Append($"\n  {r.name}: 보임 {r.seen}프레임 (처음 {r.firstSeen:0}초, 최소 {r.minDist:0.0} m) → 탐지 {r.detected} ({100f * r.detected / r.seen:0}%)");
            if (r.detected > 0)
                sb.Append($", 처음 탐지 {r.firstDet:0}초, 최고 신뢰도 {r.maxConf:0.00}, 박스 높이 중앙값 {med:0}px·최대 {r.maxBoxH:0}px" +
                          $" | 확정 조건 통과: 신뢰도 {r.okConf}, 박스 긴 쪽≥{(_tracker != null ? _tracker.confirmMinBoxPx : 0):0}px {r.okBox}, 거리 {r.okRange}");
        }
        Debug.Log(sb.ToString());
    }
}
