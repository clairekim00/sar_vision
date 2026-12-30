// 카메라 화면을 Python(sar_vision)으로 보내고, Python의 탐지 결과·메시지를 받는다.
//
// 프로토콜 (TCP, Python = 서버 / Unity = 클라이언트, 기본 localhost:5005)
//   Unity → Python : [4바이트 big-endian 길이 N][N바이트 payload]
//       payload[0] = 0 : 프레임  → [uint32 big-endian frameId][JPEG]
//       payload[0] = 1 : 이벤트  → UTF-8 JSON (예: survivor_confirmed)
//       payload[0] = 2 : 센서    → 라이다·주행 기록 (little-endian, 형식은 LidarSensor.cs)
//   Python → Unity : [4바이트 big-endian 길이 N][N바이트 UTF-8 JSON]
//       {"type":"detections","id":frameId,"w":1280,"h":720,"dets":[{"x1":..,"y1":..,"x2":..,"y2":..,"conf":..}]}
//       {"type":"alert_ack","survivor_id":1,"snapshot":"..."}
//
// frameId별로 촬영 당시 카메라 자세를 기억해 두어, 탐지 박스를 월드 좌표로 바꿀 수 있게 한다(TryGetPose).

using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

[Serializable]
public class SarDet
{
    public float x1, y1, x2, y2, conf;
}

[Serializable]
public class SarMsg
{
    public string type;
    public int id;
    public int w, h;
    public SarDet[] dets;
    public int survivor_id;
    public string snapshot;
    // 자율주행 (Python src/autonomy): {"type":"cmd_vel","lin":m/s,"ang":rad/s(반시계 +)} / {"type":"drive","on":false} = 제어 반납
    public float lin, ang;
    public bool on;
    // {"type":"look","x":지도 x(= 월드 x),"y":지도 y(= 월드 z),"sec":초} = 센서 헤드를 그 위치로 sec초 돌림 (Python 생존자 확인)
    // {"type":"collision","sec":충돌까지 초,"x":방위(도, 왼쪽 +),"y":거리 m} = Python 충돌 예측 경고 (RearCamera가 화면에 표시)
    public float x, y, sec;
}

public struct CamPose
{
    public Vector3 position;
    public Quaternion rotation;
    public float fov;
}

[RequireComponent(typeof(Camera))]
public class FrameStreamer : MonoBehaviour
{
    [Header("Python 접속")]
    public string host = "127.0.0.1";
    public int port = 5005;

    [Header("영상")]
    public int width = 1280;
    public int height = 720;
    [Range(1, 60)] public int targetFps = 20;
    [Range(10, 100)] public int jpegQuality = 85;

    [Header("표시")]
    public bool showStatus = true;
    public bool showPreview = true;        // 화면 오른쪽 위에 전송 중인 영상 미리보기
    public float overlayHold = 0.4f;       // 탐지 박스 표시 유지 시간

    /// <summary>Python에서 탐지 결과가 오면 메인 스레드에서 호출.</summary>
    public event Action<SarMsg> MessageReceived;

    public bool Connected => _connected;

    /// <summary>화면 연출용(빛줄기·위치 마커) 레이어. 로봇 카메라(전송 영상)에는 안 보인다.</summary>
    public const int OverlayLayer = 2;   // 기본 레이어 Ignore Raycast

    Camera _mainCam;
    Camera _captureCam;
    RenderTexture _rt;
    float _nextCapture;
    bool _readbackPending;

    Thread _sender, _receiver;
    volatile bool _running;
    volatile bool _connected;
    volatile string _status = "시작 전";
    NetworkStream _stream;
    int _sentFrames;
    float _fps, _fpsTimer;

    readonly object _rawLock = new object();
    byte[] _latestRaw;
    int _latestRawId;
    readonly AutoResetEvent _wake = new AutoResetEvent(false);
    readonly ConcurrentQueue<string> _outEvents = new ConcurrentQueue<string>();
    readonly ConcurrentQueue<byte[]> _outSensors = new ConcurrentQueue<byte[]>();   // 라이다·주행 기록 (payload[0] = 2)
    readonly ConcurrentQueue<SarMsg> _inMessages = new ConcurrentQueue<SarMsg>();

    // 프레임별 카메라 자세
    int _captureId;
    CamPose _renderedPose;
    readonly Dictionary<int, CamPose> _poses = new Dictionary<int, CamPose>();
    readonly Queue<int> _poseOrder = new Queue<int>();

    // 미리보기 위 탐지 박스
    SarMsg _overlay;
    float _overlayTime = -10f;
    static Texture2D _white;

    void Start()
    {
        Application.runInBackground = true;

        var main = _mainCam = GetComponent<Camera>();
        _rt = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
        _rt.Create();

        var go = new GameObject("StreamCamera");
        go.transform.SetParent(transform, false);
        _captureCam = go.AddComponent<Camera>();
        _captureCam.CopyFrom(main);
        _captureCam.targetTexture = _rt;
        _captureCam.cullingMask &= ~(1 << OverlayLayer);
        // 로봇 카메라에는 영화식 후처리(비네팅·필름 그레인 등)를 넣지 않는다 — 탐지 정확도를 떨어뜨림
        _captureCam.GetUniversalAdditionalCameraData().renderPostProcessing = false;
        _captureCam.depth = main.depth - 1;
        _captureCam.enabled = false;
        _renderedPose = CurrentPose();

        _running = true;
        _sender = new Thread(SendLoop) { IsBackground = true, Name = "FrameStreamer-send" };
        _sender.Start();
    }

    CamPose CurrentPose() => new CamPose
    {
        position = _captureCam.transform.position,
        rotation = _captureCam.transform.rotation,
        fov = _captureCam.fieldOfView,
    };

    // Python이 탐지 박스를 지도 좌표로 바꿀 수 있게, 프레임마다 카메라 자세를 로봇 기준으로 보낸다 (이벤트 JSON, Python은 id로 짝지음).
    //   t: 라이다 패킷과 같은 시계(Time.time), fov: 세로 시야각(도), w/h: 영상 크기,
    //   fwd/left: 카메라의 로봇 기준 위치(앞·왼쪽 m), cy: 카메라 월드 높이, ry: 로봇 원점 월드 높이,
    //   pitch: 아래로 숙인 각(도), yaw: 로봇 정면에서 왼쪽(반시계)으로 돌아간 각(도)
    void SendFrameMeta(int id, CamPose pose)
    {
        if (_robotTf == null) _robotTf = GetComponentInParent<RobotController>()?.transform;
        if (_robotTf == null) return;
        Vector3 rel = pose.position - _robotTf.position;
        Vector3 f = pose.rotation * Vector3.forward;
        Vector3 rf = _robotTf.forward, rr = _robotTf.right;
        float fx = Vector3.Dot(f, rf), fy = -Vector3.Dot(f, rr);           // 로봇 기준 앞·왼쪽 성분
        float yaw = Mathf.Atan2(fy, fx) * Mathf.Rad2Deg;
        float pitch = -Mathf.Asin(Mathf.Clamp(f.y, -1f, 1f)) * Mathf.Rad2Deg;
        string json = "{\"type\":\"frame_meta\",\"id\":" + id + ",\"t\":" + Time.time.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture) +
                      ",\"fov\":" + F(pose.fov) + ",\"w\":" + width + ",\"h\":" + height +
                      ",\"fwd\":" + F(Vector3.Dot(rel, rf)) + ",\"left\":" + F(-Vector3.Dot(rel, rr)) +
                      ",\"cy\":" + F(pose.position.y) + ",\"ry\":" + F(_robotTf.position.y) +
                      ",\"pitch\":" + F(pitch) + ",\"yaw\":" + F(yaw) + "}";
        SendEvent(json);
    }

    static string F(float v) => v.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture);
    Transform _robotTf;

    /// <summary>frameId로 촬영 당시 카메라 자세를 찾는다.</summary>
    public bool TryGetPose(int frameId, out CamPose pose) => _poses.TryGetValue(frameId, out pose);

    /// <summary>화면 좌표(픽셀, 좌상단 원점)를 지나는 월드 광선.</summary>
    public static Ray PixelRay(CamPose pose, float px, float py, float w, float h)
    {
        float t = Mathf.Tan(pose.fov * 0.5f * Mathf.Deg2Rad);
        float x = (px / w * 2f - 1f) * t * (w / h);
        float y = (1f - py / h * 2f) * t;
        return new Ray(pose.position, pose.rotation * new Vector3(x, y, 1f).normalized);
    }

    /// <summary>Python으로 JSON 이벤트 전송 (접속 중일 때만).</summary>
    public void SendEvent(string json)
    {
        if (!_connected) return;
        _outEvents.Enqueue(json);
        _wake.Set();
    }

    /// <summary>Python으로 센서 패킷(라이다·주행 기록, LidarSensor.cs 형식) 전송. 밀리면 오래된 것부터 버림.</summary>
    public void SendSensor(byte[] body)
    {
        if (!_connected) return;
        _outSensors.Enqueue(body);
        while (_outSensors.Count > 20 && _outSensors.TryDequeue(out _)) { }
        _wake.Set();
    }

    void LateUpdate()
    {
        _captureCam.enabled = _connected || showPreview;
        _captureCam.fieldOfView = _mainCam.fieldOfView;

        // 이번 LateUpdate에서 요청한 readback은 '지난 프레임'에 렌더링된 RT를 읽는다
        if (_connected && !_readbackPending && Time.unscaledTime >= _nextCapture)
        {
            _nextCapture = Time.unscaledTime + 1f / targetFps;
            _readbackPending = true;
            int id = ++_captureId;
            _poses[id] = _renderedPose;
            SendFrameMeta(id, _renderedPose);
            _poseOrder.Enqueue(id);
            while (_poseOrder.Count > 300) _poses.Remove(_poseOrder.Dequeue());
            AsyncGPUReadback.Request(_rt, 0, TextureFormat.RGBA32, req => OnReadback(req, id));
        }
        _renderedPose = CurrentPose();   // 이번 프레임에 렌더링될 자세
    }

    void OnReadback(AsyncGPUReadbackRequest req, int id)
    {
        _readbackPending = false;
        if (req.hasError || !_running) return;
        // 크기가 다른 버퍼는 버림 — JPG 인코더가 버퍼 끝을 넘어 읽으면 에디터가 통째로 죽음 (2026-11-29 시작 직후 크래시)
        if (req.width != width || req.height != height || req.layerCount != 1) return;
        var data = req.GetData<byte>().ToArray();
        if (data.Length != width * height * 4) return;
        lock (_rawLock) { _latestRaw = data; _latestRawId = id; }
        _wake.Set();
    }

    void Update()
    {
        while (_inMessages.TryDequeue(out var msg))
        {
            if (msg.type == "detections") { _overlay = msg; _overlayTime = Time.unscaledTime; }
            try { MessageReceived?.Invoke(msg); }
            catch (Exception e) { Debug.LogException(e); }
        }

        _fpsTimer += Time.unscaledDeltaTime;
        if (_fpsTimer >= 1f)
        {
            int sent = Interlocked.Exchange(ref _sentFrames, 0);
            _fps = sent / _fpsTimer;
            _fpsTimer = 0f;
        }
    }

    // ── 네트워크 ──
    void SendLoop()
    {
        var header = new byte[4];
        while (_running)
        {
            try
            {
                using (var client = new TcpClient())
                {
                    _status = $"Python 접속 시도 중 ({host}:{port})";
                    Task connect = client.ConnectAsync(host, port);
                    if (!connect.Wait(1000) || !client.Connected)
                        throw new TimeoutException();

                    client.NoDelay = true;
                    _stream = client.GetStream();
                    while (_outEvents.TryDequeue(out _)) { }
                    while (_outSensors.TryDequeue(out _)) { }
                    _connected = true;
                    _status = "연결됨";
                    _receiver = new Thread(() => ReceiveLoop(_stream)) { IsBackground = true, Name = "FrameStreamer-recv" };
                    _receiver.Start();

                    while (_running && client.Connected)
                    {
                        _wake.WaitOne(500);

                        while (_outEvents.TryDequeue(out var json))
                        {
                            var body = Encoding.UTF8.GetBytes(json);
                            WritePacket(header, 1, null, body);
                        }
                        while (_outSensors.TryDequeue(out var sensor))
                            WritePacket(header, 2, null, sensor);

                        byte[] raw; int id;
                        lock (_rawLock) { raw = _latestRaw; id = _latestRawId; _latestRaw = null; }
                        if (raw == null || raw.Length != width * height * 4) continue;

                        // 백그라운드 스레드에서 인코딩 (EncodeArrayToJPG는 스레드 안전)
                        byte[] jpg = ImageConversion.EncodeArrayToJPG(
                            raw, GraphicsFormat.R8G8B8A8_UNorm, (uint)width, (uint)height, 0, jpegQuality);
                        WritePacket(header, 0, BigEndian(id), jpg);
                        Interlocked.Increment(ref _sentFrames);
                    }
                }
            }
            catch (Exception)
            {
                if (_connected) Debug.Log("[FrameStreamer] Python 연결이 끊겼습니다. 다시 접속을 시도합니다.");
                _connected = false;
                _status = $"Python 대기 중 ({host}:{port}) - python -m src.pipeline";
                if (_running) Thread.Sleep(1000);
            }
            finally
            {
                _connected = false;
                _stream = null;
            }
        }
    }

    void WritePacket(byte[] header, byte type, byte[] prefix, byte[] body)
    {
        int n = 1 + (prefix?.Length ?? 0) + body.Length;
        header[0] = (byte)(n >> 24); header[1] = (byte)(n >> 16); header[2] = (byte)(n >> 8); header[3] = (byte)n;
        _stream.Write(header, 0, 4);
        _stream.WriteByte(type);
        if (prefix != null) _stream.Write(prefix, 0, prefix.Length);
        _stream.Write(body, 0, body.Length);
    }

    static byte[] BigEndian(int v) => new[] { (byte)(v >> 24), (byte)(v >> 16), (byte)(v >> 8), (byte)v };

    void ReceiveLoop(NetworkStream stream)
    {
        var header = new byte[4];
        try
        {
            while (_running && _connected)
            {
                ReadExact(stream, header, 4);
                int n = (header[0] << 24) | (header[1] << 16) | (header[2] << 8) | header[3];
                if (n <= 0 || n > 1 << 20) throw new Exception($"잘못된 메시지 길이 {n}");
                var buf = new byte[n];
                ReadExact(stream, buf, n);
                var msg = JsonUtility.FromJson<SarMsg>(Encoding.UTF8.GetString(buf));
                if (msg != null) _inMessages.Enqueue(msg);
            }
        }
        catch (Exception) { /* 연결 종료 → SendLoop가 재접속 처리 */ }
    }

    static void ReadExact(NetworkStream s, byte[] buf, int n)
    {
        int off = 0;
        while (off < n)
        {
            int r = s.Read(buf, off, n - off);
            if (r <= 0) throw new Exception("closed");
            off += r;
        }
    }

    // ── 화면 표시 ──
    void OnGUI()
    {
        if (!showStatus) return;
        string text = _connected ? $"Stream: 연결됨  {width}x{height}  {_fps:0.0} fps" : $"Stream: {_status}";
        Hud.Label(new Rect(10, 10, 800, 24), text);

        if (!showPreview || _rt == null) return;
        const float w = 384f, h = 216f;
        var r = new Rect(Screen.width - w - 10, 10, w, h);
        GUI.DrawTexture(r, _rt, ScaleMode.StretchToFill, false);

        bool fresh = _overlay != null && Time.unscaledTime - _overlayTime < overlayHold && _overlay.dets != null;
        int count = 0;
        if (fresh)
        {
            float sx = w / Mathf.Max(1, _overlay.w), sy = h / Mathf.Max(1, _overlay.h);
            foreach (var d in _overlay.dets)
            {
                var b = new Rect(r.x + d.x1 * sx, r.y + d.y1 * sy, (d.x2 - d.x1) * sx, (d.y2 - d.y1) * sy);
                DrawFrame(b, new Color(1f, 0.15f, 0.1f), 2f);
                Hud.Label(new Rect(b.x, b.y - 16, 120, 18), $"person {d.conf:0.00}");
                count++;
            }
        }
        var bar = new Rect(r.x, r.yMax + 2, w, 20);
        if (count > 0)
        {
            DrawRect(bar, new Color(0.75f, 0.05f, 0.05f, 0.9f));
            Hud.Label(new Rect(bar.x + 6, bar.y + 1, w, 20), $"HUMAN DETECTED  ({count})");
        }
        else
        {
            Hud.Label(bar, "로봇 카메라 (Python으로 전송 중)");
        }
    }

    public static void DrawRect(Rect r, Color c)
    {
        if (_white == null) { _white = new Texture2D(1, 1); _white.SetPixel(0, 0, Color.white); _white.Apply(); }
        var old = GUI.color;
        GUI.color = c;
        GUI.DrawTexture(r, _white);
        GUI.color = old;
    }

    public static void DrawFrame(Rect r, Color c, float t)
    {
        DrawRect(new Rect(r.x, r.y, r.width, t), c);
        DrawRect(new Rect(r.x, r.yMax - t, r.width, t), c);
        DrawRect(new Rect(r.x, r.y, t, r.height), c);
        DrawRect(new Rect(r.xMax - t, r.y, t, r.height), c);
    }

    void OnDestroy()
    {
        _running = false;
        _wake.Set();
        try { _stream?.Close(); } catch { }
        _sender?.Join(1500);
        if (_rt != null) _rt.Release();
    }
}
