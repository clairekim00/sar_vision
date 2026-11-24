// 카메라 화면을 JPEG로 인코딩해서 Python(sar_vision, src/video_source.py의 UnitySource)으로 보낸다.
//
// 프로토콜 (프레임마다): [4바이트 big-endian uint32: JPEG 길이 N][N바이트 JPEG]
// Python이 서버(WSL, 포트 5005), Unity가 클라이언트. Python이 꺼져 있으면 1초마다 다시 접속을 시도한다.
//
// 사용법: Main Camera에 붙인다. 별도의 StreamCamera(자식)가 고정 해상도로 렌더링하므로
//         Game 뷰 크기와 상관없이 width x height 로 전송된다.

using System;
using System.Net.Sockets;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;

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

    Camera _mainCam;
    Camera _captureCam;
    RenderTexture _rt;
    float _nextCapture;
    bool _readbackPending;

    Thread _sender;
    volatile bool _running;
    volatile bool _connected;
    volatile string _status = "시작 전";
    int _sentFrames;
    float _fps, _fpsTimer;
    int _fpsCount;

    readonly object _rawLock = new object();
    byte[] _latestRaw;
    readonly AutoResetEvent _frameReady = new AutoResetEvent(false);

    void Start()
    {
        // Unity 창이 포커스를 잃어도(터미널을 보고 있어도) 계속 렌더링·전송
        Application.runInBackground = true;

        var main = _mainCam = GetComponent<Camera>();

        _rt = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
        _rt.Create();

        var go = new GameObject("StreamCamera");
        go.transform.SetParent(transform, false);
        _captureCam = go.AddComponent<Camera>();
        _captureCam.CopyFrom(main);
        _captureCam.targetTexture = _rt;
        _captureCam.depth = main.depth - 1;
        _captureCam.enabled = false;

        _running = true;
        _sender = new Thread(SendLoop) { IsBackground = true, Name = "FrameStreamer" };
        _sender.Start();
    }

    void LateUpdate()
    {
        // 접속돼 있을 때만 추가 렌더링 (GPU 낭비 방지)
        _captureCam.enabled = _connected || showPreview;
        _captureCam.fieldOfView = _mainCam.fieldOfView;

        if (!_connected || _readbackPending || Time.unscaledTime < _nextCapture)
            return;

        _nextCapture = Time.unscaledTime + 1f / targetFps;
        _readbackPending = true;
        AsyncGPUReadback.Request(_rt, 0, TextureFormat.RGBA32, OnReadback);
    }

    void OnReadback(AsyncGPUReadbackRequest req)
    {
        _readbackPending = false;
        if (req.hasError || !_running) return;

        var data = req.GetData<byte>().ToArray();
        lock (_rawLock) _latestRaw = data;
        _frameReady.Set();
    }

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
                    var stream = client.GetStream();
                    _connected = true;
                    _status = "연결됨";

                    while (_running)
                    {
                        if (!_frameReady.WaitOne(500)) continue;

                        byte[] raw;
                        lock (_rawLock) { raw = _latestRaw; _latestRaw = null; }
                        if (raw == null) continue;

                        // 백그라운드 스레드에서 인코딩 (EncodeArrayToJPG는 스레드 안전)
                        byte[] jpg = ImageConversion.EncodeArrayToJPG(
                            raw, GraphicsFormat.R8G8B8A8_UNorm, (uint)width, (uint)height, 0, jpegQuality);

                        int n = jpg.Length;
                        header[0] = (byte)(n >> 24);
                        header[1] = (byte)(n >> 16);
                        header[2] = (byte)(n >> 8);
                        header[3] = (byte)n;
                        stream.Write(header, 0, 4);
                        stream.Write(jpg, 0, n);
                        Interlocked.Increment(ref _sentFrames);
                    }
                }
            }
            catch (Exception)
            {
                if (_connected) Debug.Log("[FrameStreamer] Python 연결이 끊겼습니다. 다시 접속을 시도합니다.");
                _connected = false;
                _status = $"Python 대기 중 ({host}:{port}) - python -m src.video_source unity";
                if (_running) Thread.Sleep(1000);
            }
            finally
            {
                _connected = false;
            }
        }
    }

    void Update()
    {
        _fpsTimer += Time.unscaledDeltaTime;
        if (_fpsTimer >= 1f)
        {
            int sent = Interlocked.Exchange(ref _sentFrames, 0);
            _fps = sent / _fpsTimer;
            _fpsTimer = 0f;
        }
    }

    void OnGUI()
    {
        if (!showStatus) return;
        string text = _connected ? $"Stream: 연결됨  {width}x{height}  {_fps:0.0} fps" : $"Stream: {_status}";
        GUI.Label(new Rect(10, 10, 800, 24), text);

        if (showPreview && _rt != null)
        {
            const float w = 384f, h = 216f;
            var r = new Rect(Screen.width - w - 10, 10, w, h);
            GUI.DrawTexture(r, _rt, ScaleMode.ScaleToFit, false);
            GUI.Label(new Rect(r.x, r.yMax + 2, w, 20), "드론 카메라 (Python으로 전송되는 화면)");
        }
    }

    void OnDestroy()
    {
        _running = false;
        _frameReady.Set();
        _sender?.Join(1500);
        if (_rt != null) _rt.Release();
    }
}
