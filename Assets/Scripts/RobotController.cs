// 궤도형 수색 로봇: 지면(잔해 포함)을 따라 주행하고, 센서 헤드를 좌우로 훑으며 수색한다.
//
// 자동(기본): waypoints를 따라 도로 순찰 + 헤드 좌우 스캔
// 조작:
//   P 자동/수동 전환   W/S 전진/후진   A/D 회전   Shift 빠르게
//   C 헤드 자동 스캔 켜기/끄기   마우스 오른쪽 드래그: 헤드 팬·틸트   F 탐조등   V 시점 전환

using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;

public class RobotController : MonoBehaviour
{
    [Header("주행")]
    public bool autopilot = true;
    public float speed = 2.2f;              // m/s
    public float fastMultiplier = 2.5f;
    public float turnSpeed = 70f;           // 도/초
    public Vector3[] waypoints;

    [Header("센서 헤드")]
    public Transform pan;
    public Transform tilt;
    public bool scan = true;
    public float scanAmplitude = 70f;       // 좌우 ±도
    public float scanPeriod = 7f;           // 초
    [Range(-30f, 60f)] public float tiltAngle = 4f;    // 아래로 숙인 각도
    public float lookSensitivity = 0.2f;
    public Light spotlight;

    [Header("표시")]
    public Transform chassis;
    public bool showHud = true;
    public double baseLat = 37.5665;        // HUD 좌표 기준점
    public double baseLon = 126.9780;

    public float PanAngle => _panAngle;

    float _yaw, _panAngle, _speedNow, _scanT;
    int _wp;
    readonly List<Transform> _wheels = new List<Transform>();

    void Start()
    {
        Application.runInBackground = true;
        _yaw = transform.eulerAngles.y;
        foreach (var t in GetComponentsInChildren<Transform>())
            if (t.name.StartsWith("Wheel") || t.name == "Sprocket") _wheels.Add(t);
        if (waypoints != null && waypoints.Length > 0) _wp = Nearest();
    }

    int Nearest()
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

    void Update()
    {
        var kb = Keyboard.current;
        var mouse = Mouse.current;
        float dt = Time.deltaTime;

        if (kb != null)
        {
            if (kb.pKey.wasPressedThisFrame) autopilot = !autopilot;
            if (kb.cKey.wasPressedThisFrame) scan = !scan;
            if (kb.fKey.wasPressedThisFrame && spotlight != null) spotlight.enabled = !spotlight.enabled;
        }

        // ── 주행 ──
        float targetSpeed = 0f;
        float spd = speed * (kb != null && kb.leftShiftKey.isPressed ? fastMultiplier : 1f);

        if (autopilot && waypoints != null && waypoints.Length > 0)
        {
            Vector3 to = Flat(waypoints[_wp]) - Flat(transform.position);
            if (to.magnitude < 1.5f)
            {
                _wp = (_wp + 1) % waypoints.Length;
                to = Flat(waypoints[_wp]) - Flat(transform.position);
            }
            float targetYaw = Mathf.Atan2(to.x, to.z) * Mathf.Rad2Deg;
            _yaw = Mathf.MoveTowardsAngle(_yaw, targetYaw, turnSpeed * dt);
            float align = Mathf.Clamp01(1f - Mathf.Abs(Mathf.DeltaAngle(_yaw, targetYaw)) / 45f);
            targetSpeed = spd * align;
        }
        else if (kb != null)
        {
            if (kb.wKey.isPressed) targetSpeed += spd;
            if (kb.sKey.isPressed) targetSpeed -= spd * 0.6f;
            if (kb.aKey.isPressed) _yaw -= turnSpeed * dt;
            if (kb.dKey.isPressed) _yaw += turnSpeed * dt;
        }
        _speedNow = Mathf.MoveTowards(_speedNow, targetSpeed, 3f * dt);

        Vector3 fwd = Quaternion.Euler(0, _yaw, 0) * Vector3.forward;
        Vector3 pos = transform.position + fwd * _speedNow * dt;

        // ── 지면 따라가기: 앞뒤좌우 4점 레이캐스트로 높이·기울기 ──
        Vector3 right = Vector3.Cross(Vector3.up, fwd);
        float hF = Ground(pos + fwd * 0.65f), hB = Ground(pos - fwd * 0.65f);
        float hR = Ground(pos + right * 0.5f), hL = Ground(pos - right * 0.5f);
        float targetY = Mathf.Max((hF + hB + hR + hL) / 4f, Ground(pos));
        pos.y = Mathf.Lerp(transform.position.y, targetY, 1f - Mathf.Exp(-10f * dt));

        float pitch = Mathf.Atan2(hB - hF, 1.3f) * Mathf.Rad2Deg;
        float roll = Mathf.Atan2(hL - hR, 1.0f) * Mathf.Rad2Deg;
        var targetRot = Quaternion.Euler(Mathf.Clamp(pitch, -30, 30), _yaw, Mathf.Clamp(roll, -25, 25));
        transform.SetPositionAndRotation(pos, Quaternion.Slerp(transform.rotation, targetRot, 1f - Mathf.Exp(-8f * dt)));

        // ── 센서 헤드 ──
        if (mouse != null && mouse.rightButton.isPressed)
        {
            Vector2 d = mouse.delta.ReadValue();
            scan = false;
            _panAngle = Mathf.Clamp(_panAngle + d.x * lookSensitivity, -170f, 170f);
            tiltAngle = Mathf.Clamp(tiltAngle - d.y * lookSensitivity, -30f, 60f);
        }
        else if (scan)
        {
            _scanT += dt;
            _panAngle = Mathf.Sin(_scanT * Mathf.PI * 2f / scanPeriod) * scanAmplitude;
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
        if (Physics.Raycast(new Vector3(p.x, transform.position.y + 1.5f, p.z), Vector3.down, out var hit, 6f))
            return hit.point.y;
        return transform.position.y;
    }

    void OnGUI()
    {
        if (!showHud) return;
        double lat = baseLat + transform.position.z / 111320.0;
        double lon = baseLon + transform.position.x / (111320.0 * System.Math.Cos(baseLat * System.Math.PI / 180.0));
        float heading = (transform.eulerAngles.y + 360f) % 360f;

        var box = new Rect(10, 30, 430, 110);
        GUI.Box(box, GUIContent.none);
        GUI.Label(new Rect(18, 34, 420, 22), $"SEARCH MODE  [{(autopilot ? "자동 순찰" : "수동")}]  헤드 스캔 {(scan ? "ON" : "OFF")}  조명 {(spotlight != null && spotlight.enabled ? "ON" : "OFF")}");
        GUI.Label(new Rect(18, 54, 420, 22), $"Location : {lat:0.00000}, {lon:0.00000}   방향 {heading:000}°");
        GUI.Label(new Rect(18, 74, 420, 22), $"속도 {_speedNow:0.0} m/s   헤드 팬 {_panAngle:0}° 틸트 {tiltAngle:0}°");
        GUI.Label(new Rect(18, 98, 420, 40), "P 자동/수동  WASD 주행  C 스캔  F 조명  V 시점\n우클릭 드래그: 헤드 조작");
    }
}
