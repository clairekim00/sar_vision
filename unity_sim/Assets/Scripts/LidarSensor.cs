// 자율주행 1단계 (2026-12-02): 2D 라이다 + 주행 기록(오도메트리) 시뮬레이션 → Python(src/autonomy)으로 전송.
// 로봇은 아직 정답 지도(NavGrid)로 움직이고, Python은 이 센서 데이터만으로 지도를 만든다.
// Play 시작 시 RobotController가 있는 로봇에 자동으로 붙는다 (씬 수정 불필요).
//
// 좌표계 (Python과 같음): 지도 x = Unity x, 지도 y = Unity z, 각도 θ = 지도 x축에서 반시계 (라디안).
//   Unity의 yaw(Y축 회전, +z에서 시계 방향, 도)와는 θ = 90° - yaw 관계.
//
// 센서 패킷: FrameStreamer payload[0] = 2, 이후 little-endian
//   uint32 seq | float64 t | float32 odomX, odomY, odomθ | float32 gtX, gtY, gtθ
//   | float32 angleMin, angleInc, rangeMax | uint16 n | float32 ranges[n]   (0 = 반사 없음)
// 깊이 카메라(낮은 잔해)는 DepthSensor.cs — 이 스캔 패킷을 보낸 직후 같은 seq로 깊이 이벤트를 보냄.
// 정답 격자 (평가용 이벤트 JSON, 접속할 때마다 한 번):
//   {"type":"gt_grid","min":[x,y],"cell":0.5,"w":W,"h":H,"z":라이다높이,"occ":"base64, 1바이트/칸, 1=장애물"}

using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;

public class LidarSensor : MonoBehaviour
{
    [Header("라이다")]
    public int beams = 360;                 // 한 바퀴 빔 수 (1°)
    public float rate = 10f;                // Hz
    public float rangeMax = 30f;            // m
    public float height = 0.8f;             // 바닥에서 라이다 높이 (m) — 이보다 낮은 잔해는 안 보임 (실제 2D 라이다와 같음)
    public float rangeNoise = 0.02f;        // 거리 노이즈 표준편차 (m)
    public float dropout = 0.01f;           // 빔이 반사 없이 사라질 확률

    [Header("주행 기록 노이즈 (이동량에 비례)")]
    public float transNoise = 0.03f;        // 전진 거리 1 m당 표준편차 (m)
    public float rotNoisePerRad = 0.03f;    // 회전 1 rad당 표준편차 (rad)
    public float rotNoisePerM = 0.01f;      // 전진 1 m당 방향 오차 표준편차 (rad)
    public float yawBias = 0.002f;          // 전진 1 m당 한쪽으로 쏠리는 방향 오차 (rad) — 궤도 미끄러짐

    [Header("정답 격자 (평가용)")]
    public float gtCell = 0.5f;

    public static LidarSensor Instance { get; private set; }
    public float[] LastRanges => _ranges;

    FrameStreamer _streamer;
    RobotController _robot;
    float[] _ranges;
    float _next;
    uint _seq;
    readonly RaycastHit[] _hits = new RaycastHit[8];
    int _mask;

    // 주행 기록 (적분된 추정 위치) — 시작은 정답 위치와 같음
    Vector3 _odom;                           // (x, y, θ)
    Vector3 _prevGt;
    bool _wasConnected;
    byte[] _gtGrid;
    int _gtW, _gtH;
    Vector2 _gtMin;
    System.Random _rng = new System.Random(1234);

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Attach()
    {
        var robot = FindAnyObjectByType<RobotController>();
        if (robot != null && robot.GetComponent<LidarSensor>() == null) robot.gameObject.AddComponent<LidarSensor>();
    }

    void Start()
    {
        Instance = this;
        _robot = GetComponent<RobotController>();
        _streamer = FindAnyObjectByType<FrameStreamer>();
        _ranges = new float[beams];
        _mask = ~(1 << 2);                   // Ignore Raycast 제외
        _prevGt = _odom = GtPose();
        BuildGtGrid();
        Debug.Log($"[SAR] 라이다: {beams}빔 {rate:0} Hz, 최대 {rangeMax:0} m, 높이 {height:0.0} m / 정답 격자 {_gtW}x{_gtH} ({gtCell} m)");
    }

    /// <summary>정답 위치 (x, y, θ).</summary>
    Vector3 GtPose()
    {
        Vector3 f = transform.forward;
        return new Vector3(transform.position.x, transform.position.z, Mathf.Atan2(f.z, f.x));
    }

    void Update()
    {
        if (_streamer == null) return;
        bool connected = _streamer.Connected;
        if (connected && !_wasConnected) SendGtGrid();
        _wasConnected = connected;

        IntegrateOdometry();
        if (Time.time < _next) return;
        _next = Time.time + 1f / rate;
        Scan();
        if (connected)
        {
            _streamer.SendSensor(Pack());
            if (DepthSensor.Instance != null) DepthSensor.Instance.Capture(_seq - 1);      // 같은 seq·같은 위치의 깊이 이미지 (낮은 잔해 감지)
        }
    }

    float Gauss(float sigma)
    {
        if (sigma <= 0f) return 0f;
        double u1 = 1.0 - _rng.NextDouble(), u2 = _rng.NextDouble();
        return (float)(Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Sin(2.0 * Math.PI * u2)) * sigma;
    }

    /// <summary>매 프레임 실제 이동량(로봇 기준 전진·옆·회전)에 노이즈를 더해 주행 기록 위치를 적분.</summary>
    void IntegrateOdometry()
    {
        Vector3 gt = GtPose();
        float dx = gt.x - _prevGt.x, dy = gt.y - _prevGt.y;
        float dth = Mathf.DeltaAngle(_prevGt.z * Mathf.Rad2Deg, gt.z * Mathf.Rad2Deg) * Mathf.Deg2Rad;
        // 로봇 기준 이동량
        float c = Mathf.Cos(_prevGt.z), s = Mathf.Sin(_prevGt.z);
        float fwd = c * dx + s * dy, side = -s * dx + c * dy;
        _prevGt = gt;
        float dist = Mathf.Sqrt(fwd * fwd + side * side);
        if (dist < 1e-5f && Mathf.Abs(dth) < 1e-6f) return;

        float sq = Mathf.Sqrt(dist);        // 표준편차는 거리의 제곱근에 비례 (분산이 거리에 비례)
        float nFwd = fwd + Gauss(transNoise * sq);
        float nSide = side + Gauss(transNoise * 0.3f * sq);
        float nTh = dth + Gauss(rotNoisePerRad * Mathf.Sqrt(Mathf.Abs(dth)) + rotNoisePerM * sq) + yawBias * dist;

        float th = _odom.z + nTh * 0.5f;    // 중간 방향으로 적분
        _odom.x += Mathf.Cos(th) * nFwd - Mathf.Sin(th) * nSide;
        _odom.y += Mathf.Sin(th) * nFwd + Mathf.Cos(th) * nSide;
        _odom.z = Mathf.Repeat(_odom.z + nTh + Mathf.PI, 2f * Mathf.PI) - Mathf.PI;
    }

    void Scan()
    {
        Vector3 origin = new Vector3(transform.position.x, Ground() + height, transform.position.z);
        float th0 = GtPose().z;
        float inc = 2f * Mathf.PI / beams;
        for (int i = 0; i < beams; i++)
        {
            float a = th0 - Mathf.PI + i * inc;                 // 로봇 뒤쪽(-π)부터 반시계로 한 바퀴
            var dir = new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a));
            int n = Physics.RaycastNonAlloc(origin, dir, _hits, rangeMax, _mask, QueryTriggerInteraction.Ignore);
            float best = 0f;
            for (int k = 0; k < n; k++)
            {
                if (_hits[k].collider.transform.IsChildOf(transform)) continue;    // 로봇 자기 몸
                if (best == 0f || _hits[k].distance < best) best = _hits[k].distance;
            }
            if (best > 0f && _rng.NextDouble() < dropout) best = 0f;
            if (best > 0f) best = Mathf.Clamp(best + Gauss(rangeNoise), 0.05f, rangeMax);
            _ranges[i] = best;
        }
    }

    public float Ground()
    {
        // 로봇 원점이 바닥 근처라고 보고, 아래로 쏴서 바닥 높이를 찾는다 (자기 몸 제외)
        Vector3 p = transform.position + Vector3.up * 2f;
        int n = Physics.RaycastNonAlloc(p, Vector3.down, _hits, 6f, _mask, QueryTriggerInteraction.Ignore);
        float best = float.MaxValue, y = transform.position.y;
        for (int k = 0; k < n; k++)
        {
            if (_hits[k].collider.transform.IsChildOf(transform)) continue;
            if (_hits[k].distance < best) { best = _hits[k].distance; y = _hits[k].point.y; }
        }
        return y;
    }

    byte[] Pack()
    {
        Vector3 gt = GtPose();
        using (var ms = new MemoryStream(64 + beams * 4))
        using (var w = new BinaryWriter(ms))            // BinaryWriter는 항상 little-endian
        {
            w.Write(_seq++);
            w.Write((double)Time.time);
            w.Write(_odom.x); w.Write(_odom.y); w.Write(_odom.z);
            w.Write(gt.x); w.Write(gt.y); w.Write(gt.z);
            w.Write(-Mathf.PI);                        // angleMin (로봇 기준): 뒤쪽부터
            w.Write(2f * Mathf.PI / beams);
            w.Write(rangeMax);
            w.Write((ushort)beams);
            foreach (var r in _ranges) w.Write(r);
            return ms.ToArray();
        }
    }

    /// <summary>평가용 정답 격자: 라이다 높이에서 각 칸에 장애물이 있는지 (로봇 몸 제외).</summary>
    void BuildGtGrid()
    {
        float t0 = Time.realtimeSinceStartup;
        Vector2 min = _robot != null ? _robot.areaMin : new Vector2(-105f, -105f);
        Vector2 max = _robot != null ? _robot.areaMax : new Vector2(105f, 105f);
        _gtMin = min;
        _gtW = Mathf.CeilToInt((max.x - min.x) / gtCell);
        _gtH = Mathf.CeilToInt((max.y - min.y) / gtCell);
        _gtGrid = new byte[_gtW * _gtH];
        var half = new Vector3(gtCell * 0.5f, 0.05f, gtCell * 0.5f);
        var buf = new Collider[8];
        for (int z = 0; z < _gtH; z++)
        for (int x = 0; x < _gtW; x++)
        {
            float cx = min.x + (x + 0.5f) * gtCell, cz = min.y + (z + 0.5f) * gtCell;
            float gy = GroundAt(cx, cz) + height;
            int n = Physics.OverlapBoxNonAlloc(new Vector3(cx, gy, cz), half, buf, Quaternion.identity, _mask, QueryTriggerInteraction.Ignore);
            for (int k = 0; k < n; k++)
                if (!buf[k].transform.IsChildOf(transform)) { _gtGrid[x + z * _gtW] = 1; break; }
        }
        Debug.Log($"[SAR] 라이다 정답 격자 생성 ({(Time.realtimeSinceStartup - t0) * 1000:0} ms)");
    }

    float GroundAt(float x, float z)
    {
        // 지형이 거의 평평하다고 보고 로봇 시작 높이를 쓴다 (잔해 더미 위는 실제보다 낮게 잡힘 — 평가 오차로 감안)
        return transform.position.y;
    }

    void SendGtGrid()
    {
        if (_gtGrid == null) return;
        string json = "{\"type\":\"gt_grid\",\"min\":[" + F(_gtMin.x) + "," + F(_gtMin.y) + "],\"cell\":" + F(gtCell) +
                      ",\"w\":" + _gtW + ",\"h\":" + _gtH + ",\"z\":" + F(height) +
                      ",\"occ\":\"" + Convert.ToBase64String(_gtGrid) + "\"}";
        _streamer.SendEvent(json);
        Debug.Log($"[SAR] 라이다 정답 격자 전송 ({_gtW}x{_gtH})");
        SendGtPeople();
        if (DepthSensor.Instance != null) DepthSensor.Instance.SendGtLow();
    }

    // 평가 전용: 실제 조난자 위치 (Python은 알고리즘에 쓰지 않고, 탐지 위치 오차를 잴 때만 비교)
    void SendGtPeople()
    {
        var tracker = FindAnyObjectByType<SurvivorTracker>();
        var people = tracker != null ? tracker.groundTruthPeople : null;
        if (people == null) return;
        var sb = new System.Text.StringBuilder("{\"type\":\"gt_people\",\"people\":[");
        bool first = true;
        foreach (Transform t in people)
        {
            if (!first) sb.Append(',');
            first = false;
            sb.Append("{\"name\":\"").Append(t.name).Append("\",\"x\":").Append(F(t.position.x)).Append(",\"y\":").Append(F(t.position.z)).Append('}');
        }
        sb.Append("]}");
        _streamer.SendEvent(sb.ToString());
    }

    static string F(float v) => v.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture);
}
