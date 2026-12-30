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
//   | uint16 nImu | (float32 dt, gyroZ, accX)[nImu]   (2026-12-07 추가: 지난 스캔 뒤의 IMU 샘플, 20 Hz. 옛 파서는 이 꼬리를 무시)
// 궤도 슬립 (2026-12-07, src/autonomy/sim2d.py TrackSlip과 같은 수치): Unity 로봇은 명령대로 움직이므로
//   엔코더(주행 기록) = 실제 이동 ÷ 슬립 계수 (전진 ÷ (1−s), 회전 ÷ η). 막혀서 못 가면 궤도가 헛돌아 명령만큼 기록.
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

    [Header("궤도 슬립 (sim2d TrackSlip과 같은 수치)")]
    public bool trackSlip = true;
    public float slipTau = 2f;              // s, η가 변하는 시간 상수 (OU 과정)
    public float trackWidth = 0.8f;         // 궤도 중심 간격 (m) — 제자리 회전 정도 p 계산
    public float slipZoneDensity = 6f / 3600f;   // 미끄러운 구역 개수 / m² (sim2d: 60×60 m 세계에 6개)
    public int slipSeed = 500;
    // 보통 바닥 / 미끄러운 구역: 전진 슬립 s 평균·표준편차, 회전 효율 η 평균·표준편차·제자리 회전 추가 표준편차
    static readonly float[] SurfNormal = { 0f, 0.03f, 1f, 0.04f, 0.10f };
    static readonly float[] SurfSlip = { 0.25f, 0.10f, 0.7f, 0.10f, 0.15f };

    [Header("IMU (sim2d Imu와 같은 수치)")]
    public bool imu = true;
    public float imuRate = 20f;             // Hz
    public float gyroNoise = 0.004f;        // rad/s, 샘플당
    public float gyroBias0 = 0.0003f;       // rad/s, 처음 바이어스 범위 (±)
    public float gyroBiasWalk = 2e-5f;      // rad/s/√s
    public float accNoise = 0.05f;          // m/s²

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
    // 궤도 슬립
    System.Random _slipRng = new System.Random(600);
    float _zs, _ze;                          // OU 상태 (표준정규)
    Rect[] _slipZones = new Rect[0];
    float _spinTime;                         // 명령은 있는데 차체가 안 움직인 시간
    public float SlipTime { get; private set; }     // 미끄러운 구역에서 움직인 시간 (s)
    // IMU
    System.Random _imuRng = new System.Random(700);
    float _gyroBias, _imuAcc, _imuDth, _imuDist, _imuVPrev;
    readonly List<Vector3> _imuBuf = new List<Vector3>();   // (dt, gyroZ, accX)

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
        _gyroBias = ((float)_imuRng.NextDouble() * 2f - 1f) * gyroBias0;
        BuildSlipZones();
        BuildGtGrid();
        Debug.Log($"[SAR] 라이다: {beams}빔 {rate:0} Hz, 최대 {rangeMax:0} m, 높이 {height:0.0} m / 정답 격자 {_gtW}x{_gtH} ({gtCell} m)"
                  + $" / 궤도 슬립 {(trackSlip ? "켬" : "끔")} (미끄러운 구역 {_slipZones.Length}개) / IMU {(imu ? $"{imuRate:0} Hz" : "끔")}");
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
            RearCamera.Depth?.Capture(_seq - 1);
            if (DepthSensor.Instance != null) DepthSensor.Instance.Capture(_seq - 1);      // 같은 seq·같은 위치의 깊이 이미지 (낮은 잔해 감지)
        }
    }

    float Gauss(float sigma)
    {
        if (sigma <= 0f) return 0f;
        double u1 = 1.0 - _rng.NextDouble(), u2 = _rng.NextDouble();
        return (float)(Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Sin(2.0 * Math.PI * u2)) * sigma;
    }

    /// <summary>미끄러운 바닥 구역: sim2d make_slip_zones와 같은 크기(3~6 m)와 밀도, 시작 위치 3 m 안에는 두지 않음.</summary>
    void BuildSlipZones()
    {
        if (!trackSlip) return;
        Vector2 min = _robot != null ? _robot.areaMin : new Vector2(-105f, -105f);
        Vector2 max = _robot != null ? _robot.areaMax : new Vector2(105f, 105f);
        int n = Mathf.RoundToInt((max.x - min.x) * (max.y - min.y) * slipZoneDensity);
        var rng = new System.Random(slipSeed);
        var start = new Vector2(_odom.x, _odom.y);
        var zones = new List<Rect>();
        for (int tries = 0; zones.Count < n && tries < n * 20; tries++)
        {
            float x = min.x + 3f + (float)rng.NextDouble() * (max.x - min.x - 11f);
            float y = min.y + 3f + (float)rng.NextDouble() * (max.y - min.y - 11f);
            float w = 3f + 3f * (float)rng.NextDouble(), d = 3f + 3f * (float)rng.NextDouble();
            var r = new Rect(x, y, w, d);
            var near = new Vector2(Mathf.Clamp(start.x, r.xMin, r.xMax), Mathf.Clamp(start.y, r.yMin, r.yMax));
            if ((near - start).magnitude < 3f) continue;
            zones.Add(r);
        }
        _slipZones = zones.ToArray();
    }

    bool OnSlipZone(Vector3 p)
    {
        foreach (var r in _slipZones) if (r.Contains(new Vector2(p.x, p.y))) return true;
        return false;
    }

    /// <summary>매 프레임 실제 이동량(로봇 기준 전진·옆·회전)에 노이즈를 더해 주행 기록 위치를 적분.
    /// 궤도 슬립을 켜면 실제 이동 대신 엔코더 값(실제 ÷ 슬립 계수, 막히면 명령만큼)에 노이즈를 더함.</summary>
    void IntegrateOdometry()
    {
        Vector3 gt = GtPose();
        float dx = gt.x - _prevGt.x, dy = gt.y - _prevGt.y;
        float dth = Mathf.DeltaAngle(_prevGt.z * Mathf.Rad2Deg, gt.z * Mathf.Rad2Deg) * Mathf.Deg2Rad;
        // 로봇 기준 이동량
        float c = Mathf.Cos(_prevGt.z), s = Mathf.Sin(_prevGt.z);
        float fwd = c * dx + s * dy, side = -s * dx + c * dy;
        _prevGt = gt;
        float dt = Time.deltaTime;
        if (imu && dt > 0f) SampleImu(fwd, dth, dt);
        if (trackSlip && dt > 0f) TrackEncoder(gt, ref fwd, ref dth, dt);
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

    /// <summary>궤도 슬립: 실제 이동 (fwd, dth) → 엔코더 값. sim2d TrackSlip.step의 역 (sim2d는 명령 → 실제, 엔코더 = 명령).</summary>
    void TrackEncoder(Vector3 gt, ref float fwd, ref float dth, float dt)
    {
        float a = Mathf.Exp(-dt / slipTau), k = Mathf.Sqrt(1f - a * a);
        _zs = a * _zs + k * Gauss(_slipRng);
        _ze = a * _ze + k * Gauss(_slipRng);
        bool ext = _robot != null && _robot.externalControl;
        float lin = ext ? _robot.CmdLin : fwd / dt, ang = ext ? _robot.CmdAng : dth / dt;
        bool slippery = OnSlipZone(gt);
        if (slippery && (Mathf.Abs(lin) > 0.01f || Mathf.Abs(ang) > 0.01f)) SlipTime += dt;
        float[] cf = slippery ? SurfSlip : SurfNormal;
        float rot = Mathf.Abs(ang) * trackWidth / 2f;
        float p = Mathf.Abs(lin) + rot > 1e-6f ? rot / (Mathf.Abs(lin) + rot) : 0f;
        float sl = Mathf.Clamp(cf[0] + cf[1] * _zs, -0.05f, 0.6f);
        float eta = Mathf.Clamp(cf[2] + (cf[3] + cf[4] * p) * _ze, 0.3f, 1.2f);
        // 막힘: 외부 명령으로 전진 중인데 차체가 명령의 10 %도 못 감이 0.3초 넘게 이어지면 궤도가 헛돈다고 봄 (범퍼 비상 정지는 모터를 끄므로 제외)
        bool stalled = ext && !_robot.EStop && Mathf.Abs(lin) > 0.1f && Mathf.Abs(fwd) < 0.1f * Mathf.Abs(lin) * dt;
        _spinTime = stalled ? _spinTime + dt : 0f;
        if (_spinTime > 0.3f)
        {
            fwd = lin * dt;
            if (Mathf.Abs(dth) < 0.1f * Mathf.Abs(ang) * dt) dth = ang * dt;
            return;
        }
        fwd /= 1f - sl;
        dth /= eta;
    }

    /// <summary>IMU: 1/imuRate초마다 정답 회전 속도 + 바이어스(랜덤 워크) + 노이즈, 앞 방향 가속도 + 노이즈.</summary>
    void SampleImu(float fwd, float dth, float dt)
    {
        _imuAcc += dt; _imuDth += dth; _imuDist += fwd;
        float T = 1f / imuRate;
        if (_imuAcc < T) return;
        _gyroBias += gyroBiasWalk * Mathf.Sqrt(_imuAcc) * Gauss(_imuRng);
        float v = _imuDist / _imuAcc;
        float g = _imuDth / _imuAcc + _gyroBias + gyroNoise * Gauss(_imuRng);
        float acc = (v - _imuVPrev) / _imuAcc + accNoise * Gauss(_imuRng);
        _imuVPrev = v;
        if (_imuBuf.Count < 200) _imuBuf.Add(new Vector3(_imuAcc, g, acc));      // 접속 전에는 오래된 것부터 버림 (아래 Pack이 비움)
        else { _imuBuf.RemoveAt(0); _imuBuf.Add(new Vector3(_imuAcc, g, acc)); }
        _imuAcc = _imuDth = _imuDist = 0f;
    }

    static float Gauss(System.Random rng)
    {
        double u1 = 1.0 - rng.NextDouble(), u2 = rng.NextDouble();
        return (float)(Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Sin(2.0 * Math.PI * u2));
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
            foreach (var v in RescueVehicle.All)                // 구급차는 충돌체가 없어 따로 (RescueVehicle.RayHit)
            {
                if (v == null || !v.isActiveAndEnabled) continue;
                float t = v.RayHit(origin, dir, rangeMax);
                if (t > 0f && (best == 0f || t < best)) best = t;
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
            w.Write((ushort)_imuBuf.Count);
            foreach (var smp in _imuBuf) { w.Write(smp.x); w.Write(smp.y); w.Write(smp.z); }
            _imuBuf.Clear();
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
