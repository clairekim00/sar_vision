// 후방 고정 카메라 (2026-12-30): 센서 헤드가 앞쪽 180°만 훑으므로 뒤쪽은 이 카메라가 계속 본다.
//   깊이: 두 번째 DepthSensor(yaw 180)가 Python으로 보냄 → 뒤쪽 잔해 + 라이다 높이(0.8 m) 아래로 다가오는 물체 (src/autonomy/tracker.py, dwa.guard)
//   영상: 화면 오른쪽 위 작은 창 (표시용, Python으로는 안 보냄 = 사람 탐지는 앞 카메라만)
// Python이 충돌을 예측하면(type "collision") 경고를 띄운다. 씬 수정 불필요 (Play 때 자동 부착).

using UnityEngine;
using UnityEngine.Rendering.Universal;

public class RearCamera : MonoBehaviour
{
    public Vector3 mount = new Vector3(0f, 0.6f, -0.8f);   // 차체 기준 (차체 뒤 끝 -0.75 m 바로 뒤)
    public float pitch = 12f;                              // 아래로 숙인 각 (도)
    public float fov = 58f;                                // 세로 시야각 (깊이 카메라와 같음)
    public int fps = 10;
    public bool showPreview = true;

    public static DepthSensor Depth { get; private set; }

    Camera _cam;
    RenderTexture _rt;
    FrameStreamer _streamer;
    SarMsg _warn;
    float _next, _warnTime = -10f;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Attach()
    {
        var robot = FindAnyObjectByType<RobotController>();
        if (robot != null && robot.GetComponent<RearCamera>() == null) robot.gameObject.AddComponent<RearCamera>();
    }

    void Start()
    {
        // 몸체 뒤에 카메라 상자 (충돌체 없음)
        Transform chassis = GetComponent<RobotController>().chassis;
        var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = "RearCamHousing";
        Destroy(box.GetComponent<Collider>());
        box.transform.SetParent(chassis != null ? chassis : transform, false);
        box.transform.localPosition = mount + new Vector3(0f, 0f, 0.05f);
        box.transform.localScale = new Vector3(0.12f, 0.07f, 0.08f);

        var go = new GameObject("RearCamera");
        go.transform.SetParent(box.transform.parent, false);
        go.transform.localPosition = mount;
        go.transform.localRotation = Quaternion.Euler(pitch, 180f, 0f);
        _rt = new RenderTexture(480, 270, 24);
        _cam = go.AddComponent<Camera>();
        _cam.fieldOfView = fov;
        _cam.nearClipPlane = 0.05f;
        _cam.farClipPlane = 100f;
        _cam.targetTexture = _rt;
        _cam.cullingMask &= ~(1 << FrameStreamer.OverlayLayer);
        _cam.GetUniversalAdditionalCameraData().renderPostProcessing = false;
        _cam.enabled = false;

        // 깊이: 값은 python sim2d.REAR와 같게
        Depth = gameObject.AddComponent<DepthSensor>();
        Depth.yaw = 180f;
        Depth.mountForward = -0.7f;
        Depth.pitch = pitch;
        Depth.rangeMax = 8f;

        _streamer = FindAnyObjectByType<FrameStreamer>();
        if (_streamer != null) _streamer.MessageReceived += OnMessage;
    }

    void OnMessage(SarMsg m)
    {
        if (m.type == "collision") { _warn = m; _warnTime = Time.time; }
    }

    void LateUpdate()
    {
        // fps만큼만 그림 (켜 둔 프레임에만 렌더링)
        _cam.enabled = showPreview && Time.unscaledTime >= _next;
        if (_cam.enabled) _next = Time.unscaledTime + 1f / Mathf.Max(1, fps);
    }

    void OnGUI()
    {
        const float w = 240f, h = 135f;
        var r = new Rect(Screen.width - w - 10, 254, w, h);           // 앞 카메라 창(216) + 상태 줄 아래
        if (showPreview && _rt != null)
        {
            GUI.DrawTexture(r, _rt, ScaleMode.StretchToFill, false);
            Hud.Label(new Rect(r.x + 6, r.y + 2, w, 20), "후방 카메라");
        }
        if (_warn == null || Time.time - _warnTime > 0.6f) return;
        bool rear = Mathf.Abs(_warn.x) > 90f;
        if (rear) FrameStreamer.DrawFrame(r, new Color(1f, 0.15f, 0.1f), 3f);
        var bar = new Rect(r.x, r.yMax + 2, w, 20);
        FrameStreamer.DrawRect(bar, new Color(0.75f, 0.05f, 0.05f, 0.9f));
        Hud.Label(new Rect(bar.x + 6, bar.y + 1, w, 20), $"충돌 예측 {(rear ? "뒤" : "앞")} {_warn.y:0.0} m, {_warn.sec:0.0}초 뒤");
    }

    void OnDestroy()
    {
        if (_streamer != null) _streamer.MessageReceived -= OnMessage;
        if (_rt != null) _rt.Release();
        Depth = null;
    }
}
