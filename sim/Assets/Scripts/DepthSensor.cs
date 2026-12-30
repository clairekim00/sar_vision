// 깊이 카메라 시뮬레이션 (2026-12-05): 2D 라이다(높이 0.8 m)가 못 보는 낮은 잔해를 Python이 보게 한다.
// 로봇 앞쪽에 아래로 숙인 깊이 카메라를 달고, 화소마다 레이캐스트로 광축 방향 거리(z-depth)를 재서 Python(src/autonomy/depth.py)으로 보낸다.
// LidarSensor가 라이다 패킷을 보낸 직후 Capture(seq)를 불러서, 같은 시각·같은 위치(같은 seq)의 데이터가 된다. 씬 수정 불필요 (Play 때 자동 부착).
//
// 이벤트 JSON (FrameStreamer.SendEvent, 스캔 패킷 바로 뒤):
//   {"type":"depth","seq":스캔 seq,"t":Time.time,"w":48,"h":24,"hfov":87,"vfov":58,"pitch":20,"fwd":0.7,"left":0,"height":0.45,
//    "rmax":4,"d":"base64 uint16 little-endian, mm, 행 우선, 첫 행이 위, 0 = 반사 없음"}
//   (후방 카메라는 "yaw":180 이 붙음: 광축이 로봇 정면에서 왼쪽으로 돌아간 각. RearCamera.cs가 두 번째 DepthSensor를 단다)
//   fwd/left/height: 카메라의 로봇 기준 앞·왼쪽 위치(m)와 바닥 위 높이, pitch: 아래로 숙인 각(도)
// 정답 (평가용, 접속할 때마다 한 번):
//   {"type":"gt_low","min":[x,y],"cell":0.5,"w":W,"h":H,"occ":"base64, 1바이트/칸"}
//   = 라이다 높이에는 없지만 차체(바닥에서 blockHeight 위)가 걸리는 높이(blockHeight ~ lidarHeight - 0.05)에 장애물이 있는 칸

using System;
using UnityEngine;

public class DepthSensor : MonoBehaviour
{
    [Header("깊이 카메라 (Intel RealSense D435급)")]
    public int width = 48;
    public int height = 24;
    public float hfov = 87f;                 // 가로 시야각 (도)
    public float vfov = 58f;                 // 세로 시야각 (도)
    public float pitch = 20f;                // 아래로 숙인 각 (도)
    public float yaw = 0f;                   // 광축이 정면에서 돌아간 각 (도). 180 = 후방
    public float mountForward = 0.7f;        // 로봇 원점에서 앞으로 (m, 차체 앞 끝 0.72 m)
    public float mountHeight = 0.45f;        // 바닥 위 높이 (m)
    public float rangeMax = 4f;              // m
    public float noiseBase = 0.002f;         // 거리 노이즈 표준편차 = noiseBase + noiseQuad * z²
    public float noiseQuad = 0.0015f;
    public float dropout = 0.01f;

    [Header("정답 낮은 장애물 (평가용)")]
    public float blockHeight = 0.5f;         // 차체 검사 상자가 바닥에서 0.55 m부터 (RobotController.BodyHalf) — 이 높이 이상이면 걸림
    public float gtCell = 0.5f;

    public static DepthSensor Instance { get; private set; }     // 앞쪽
    bool Rear => yaw != 0f;

    LidarSensor _lidar;
    RobotController _robot;
    FrameStreamer _streamer;
    int _mask;
    readonly RaycastHit[] _hits = new RaycastHit[8];
    System.Random _rng = new System.Random(4321);
    Vector3[] _rays;                          // (h*w) 로봇 기준 광선 (x 앞, y 왼쪽, z 위), 광축 성분 1
    float[] _rayLen;                          // 광선 길이 (z-depth → 거리 변환)
    byte[] _gtLow;
    int _gtW, _gtH;
    Vector2 _gtMin;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Attach()
    {
        var robot = FindAnyObjectByType<RobotController>();
        if (robot != null && robot.GetComponent<DepthSensor>() == null) robot.gameObject.AddComponent<DepthSensor>();
    }

    void Start()
    {
        if (!Rear) Instance = this;
        _lidar = GetComponent<LidarSensor>();
        _robot = GetComponent<RobotController>();
        _streamer = FindAnyObjectByType<FrameStreamer>();
        _mask = ~(1 << 2);                    // Ignore Raycast 제외 (라이다와 같음)
        BuildRays();
        if (!Rear) BuildGtLow();
        Debug.Log($"[SAR] {(Rear ? "후방 " : "")}깊이 카메라: {width}x{height}, {hfov:0}°x{vfov:0}°, 숙임 {pitch:0}°, 앞 {mountForward:0.00} m 높이 {mountHeight:0.00} m, 최대 {rangeMax:0} m");
    }

    // 광선 방향: 광축 = (cos p, 0, -sin p), 이미지 오른쪽 = (0, -1, 0), 이미지 아래 = (-sin p, 0, -cos p)  (python depth.camera_rays와 같음)
    void BuildRays()
    {
        _rays = new Vector3[width * height];
        _rayLen = new float[width * height];
        float fx = (width / 2f) / Mathf.Tan(hfov * 0.5f * Mathf.Deg2Rad);
        float fy = (height / 2f) / Mathf.Tan(vfov * 0.5f * Mathf.Deg2Rad);
        float p = pitch * Mathf.Deg2Rad;
        var axis = new Vector3(Mathf.Cos(p), 0f, -Mathf.Sin(p));
        var right = new Vector3(0f, -1f, 0f);
        var down = new Vector3(-Mathf.Sin(p), 0f, -Mathf.Cos(p));
        for (int v = 0; v < height; v++)
        for (int u = 0; u < width; u++)
        {
            float xn = (u + 0.5f - width / 2f) / fx, yn = (v + 0.5f - height / 2f) / fy;
            var r = axis + xn * right + yn * down;
            _rays[v * width + u] = r;
            _rayLen[v * width + u] = r.magnitude;
        }
    }

    float Gauss(float sigma)
    {
        double u1 = 1.0 - _rng.NextDouble(), u2 = _rng.NextDouble();
        return (float)(Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Sin(2.0 * Math.PI * u2)) * sigma;
    }

    /// <summary>LidarSensor가 패킷(seq)을 보낸 직후 호출: 같은 위치에서 깊이 이미지를 찍어 보낸다.</summary>
    public void Capture(uint seq)
    {
        if (_streamer == null || !_streamer.Connected || _rays == null) return;
        // 라이다와 같은 기준: 로봇 방향은 수평(yaw만), 바닥은 로봇 아래 바닥 높이
        Vector3 f = transform.forward; f.y = 0f; f.Normalize();
        Vector3 left = new Vector3(-f.z, 0f, f.x);                          // 지도 좌표의 왼쪽 (Unity z = 지도 y)
        Vector3 body = f;
        if (Rear) { var q = Quaternion.Euler(0f, -yaw, 0f); f = q * f; left = q * left; }        // 광선만 돌림 (설치 위치는 몸체 기준)
        float ground = _lidar != null ? _lidar.Ground() : transform.position.y;
        Vector3 cam = new Vector3(transform.position.x, ground + mountHeight, transform.position.z) + body * mountForward;

        var mm = new byte[width * height * 2];
        for (int i = 0; i < _rays.Length; i++)
        {
            Vector3 r = _rays[i];
            Vector3 dir = (f * r.x + left * r.y + Vector3.up * r.z) / _rayLen[i];   // 단위 방향 (월드)
            // z-depth 최대 거리 rangeMax → 광선 거리 rangeMax * |r|
            float maxDist = rangeMax * _rayLen[i];
            int n = Physics.RaycastNonAlloc(cam, dir, _hits, maxDist, _mask, QueryTriggerInteraction.Ignore);
            float best = 0f;
            for (int k = 0; k < n; k++)
            {
                if (_hits[k].collider.transform.IsChildOf(transform)) continue;     // 로봇 자기 몸
                if (best == 0f || _hits[k].distance < best) best = _hits[k].distance;
            }
            if (Rear)                                                                // 구급차는 충돌체가 없어 따로 (LidarSensor와 같음)
                foreach (var v in RescueVehicle.All)
                {
                    if (v == null || !v.isActiveAndEnabled) continue;
                    float t = v.RayHit(cam, dir, maxDist);
                    float hy = cam.y + dir.y * t - ground;
                    if (t > 0f && hy > 0.2f && hy < 2.4f && (best == 0f || t < best)) best = t;
                }
            float z = best / _rayLen[i];                                             // 광축 방향 거리 (깊이 카메라 출력)
            if (best > 0f && _rng.NextDouble() >= dropout)
                z = Mathf.Clamp(z + Gauss(noiseBase + noiseQuad * z * z), 0.1f, rangeMax);
            else
                z = 0f;
            ushort v16 = (ushort)Mathf.Clamp(Mathf.RoundToInt(z * 1000f), 0, 65535);
            mm[i * 2] = (byte)(v16 & 0xFF);
            mm[i * 2 + 1] = (byte)(v16 >> 8);                                        // little-endian
        }
        string json = "{\"type\":\"depth\",\"seq\":" + seq + ",\"t\":" + F(Time.time) + ",\"w\":" + width + ",\"h\":" + height +
                      ",\"hfov\":" + F(hfov) + ",\"vfov\":" + F(vfov) + ",\"pitch\":" + F(pitch) + ",\"fwd\":" + F(mountForward) +
                      ",\"left\":0,\"height\":" + F(mountHeight) + ",\"rmax\":" + F(rangeMax) + (Rear ? ",\"yaw\":" + F(yaw) : "") +
                      ",\"d\":\"" + Convert.ToBase64String(mm) + "\"}";
        _streamer.SendEvent(json);
    }

    /// <summary>평가용 정답: 라이다 높이에는 없고 차체가 걸리는 높이에는 있는 칸.</summary>
    void BuildGtLow()
    {
        float t0 = Time.realtimeSinceStartup;
        Vector2 min = _robot != null ? _robot.areaMin : new Vector2(-105f, -105f);
        Vector2 max = _robot != null ? _robot.areaMax : new Vector2(105f, 105f);
        float lidarH = _lidar != null ? _lidar.height : 0.8f;
        _gtMin = min;
        _gtW = Mathf.CeilToInt((max.x - min.x) / gtCell);
        _gtH = Mathf.CeilToInt((max.y - min.y) / gtCell);
        _gtLow = new byte[_gtW * _gtH];
        float g0 = transform.position.y;                         // 지형이 거의 평평하다고 봄 (LidarSensor.GroundAt과 같음)
        float topLow = lidarH - 0.05f;                           // 라이다 정답 격자 검사 상자가 lidarH ± 0.05
        var lowHalf = new Vector3(gtCell * 0.5f, (topLow - blockHeight) * 0.5f, gtCell * 0.5f);
        var lidarHalf = new Vector3(gtCell * 0.5f, 0.05f, gtCell * 0.5f);
        var buf = new Collider[8];
        for (int z = 0; z < _gtH; z++)
        for (int x = 0; x < _gtW; x++)
        {
            float cx = min.x + (x + 0.5f) * gtCell, cz = min.y + (z + 0.5f) * gtCell;
            if (!Overlaps(new Vector3(cx, g0 + (blockHeight + topLow) * 0.5f, cz), lowHalf, buf)) continue;
            if (Overlaps(new Vector3(cx, g0 + lidarH, cz), lidarHalf, buf)) continue;      // 라이다에 보이는 벽·기둥은 제외
            _gtLow[x + z * _gtW] = 1;
        }
        Debug.Log($"[SAR] 정답 낮은 장애물 격자 생성 ({(Time.realtimeSinceStartup - t0) * 1000:0} ms)");
    }

    bool Overlaps(Vector3 center, Vector3 half, Collider[] buf)
    {
        int n = Physics.OverlapBoxNonAlloc(center, half, buf, Quaternion.identity, _mask, QueryTriggerInteraction.Ignore);
        for (int k = 0; k < n; k++)
            if (!buf[k].transform.IsChildOf(transform)) return true;
        return false;
    }

    /// <summary>접속할 때마다 한 번 (LidarSensor.SendGtGrid가 정답 격자 바로 뒤에 부름).</summary>
    public void SendGtLow()
    {
        if (_gtLow == null || _streamer == null) return;
        string json = "{\"type\":\"gt_low\",\"min\":[" + F(_gtMin.x) + "," + F(_gtMin.y) + "],\"cell\":" + F(gtCell) +
                      ",\"w\":" + _gtW + ",\"h\":" + _gtH + ",\"occ\":\"" + Convert.ToBase64String(_gtLow) + "\"}";
        _streamer.SendEvent(json);
    }

    static string F(float v) => v.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture);
}
