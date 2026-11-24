// 수색 드론: 지형 위 일정 고도(AGL)를 유지하며 비행.
//
// 자동 비행(기본): 수색 구역을 지그재그(잔디깎이 패턴)로 훑는다.
// 수동 비행: P 로 전환
//   W/A/S/D 이동   E/Q 고도 올리기/내리기   Shift 빠르게   마우스 휠 속도
//   마우스 오른쪽 드래그: 좌우 = 방향 전환, 위아래 = 카메라 짐벌 각도

using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;

public class DroneController : MonoBehaviour
{
    [Header("비행")]
    public bool autopilot = true;
    public float altitudeAGL = 15f;        // 지면 위 고도 (m)
    public float speed = 6f;               // m/s
    public float fastMultiplier = 3f;
    public float turnSpeed = 90f;          // 도/초

    [Header("카메라 짐벌")]
    public Transform gimbal;
    [Range(0f, 90f)] public float gimbalPitch = 45f;   // 0 = 정면, 90 = 바로 아래
    public float lookSensitivity = 0.15f;

    [Header("수색 구역 (월드 좌표)")]
    public Vector2 areaMin = new Vector2(-170f, -170f);
    public Vector2 areaMax = new Vector2(170f, 170f);
    public float laneSpacing = 25f;

    [Header("표시")]
    public Transform body;                 // 기울기 연출용
    public bool showHud = true;

    readonly List<Vector3> _waypoints = new List<Vector3>();
    int _wp;
    float _yaw;
    Vector3 _velocity;
    Terrain _terrain;
    readonly List<Transform> _rotors = new List<Transform>();

    void Start()
    {
        Application.runInBackground = true;
        _terrain = Terrain.activeTerrain;
        _yaw = transform.eulerAngles.y;
        foreach (var t in GetComponentsInChildren<Transform>())
            if (t.name.StartsWith("Rotor")) _rotors.Add(t);
        BuildLawnmower();
        _wp = NearestWaypoint();
    }

    void BuildLawnmower()
    {
        _waypoints.Clear();
        bool forward = true;
        for (float x = areaMin.x; x <= areaMax.x + 0.01f; x += laneSpacing)
        {
            _waypoints.Add(new Vector3(x, 0, forward ? areaMin.y : areaMax.y));
            _waypoints.Add(new Vector3(x, 0, forward ? areaMax.y : areaMin.y));
            forward = !forward;
        }
    }

    int NearestWaypoint()
    {
        int best = 0;
        float bestD = float.MaxValue;
        for (int i = 0; i < _waypoints.Count; i++)
        {
            float d = Vector3.Distance(Flat(transform.position), _waypoints[i]);
            if (d < bestD) { bestD = d; best = i; }
        }
        return best;
    }

    static Vector3 Flat(Vector3 v) => new Vector3(v.x, 0, v.z);

    float GroundHeight(Vector3 p)
    {
        if (_terrain == null) return 0f;
        return _terrain.SampleHeight(p) + _terrain.transform.position.y;
    }

    void Update()
    {
        var kb = Keyboard.current;
        var mouse = Mouse.current;
        float dt = Time.deltaTime;

        if (kb != null && kb.pKey.wasPressedThisFrame) autopilot = !autopilot;

        // 마우스: 짐벌 각도 (자동/수동 공통), 수동일 때 방향 전환
        if (mouse != null)
        {
            if (mouse.rightButton.isPressed)
            {
                Vector2 d = mouse.delta.ReadValue();
                gimbalPitch = Mathf.Clamp(gimbalPitch + d.y * -lookSensitivity, 0f, 90f);
                if (!autopilot) _yaw += d.x * lookSensitivity;
            }
            float scroll = mouse.scroll.ReadValue().y;
            if (scroll != 0f) speed = Mathf.Clamp(speed * (scroll > 0 ? 1.2f : 1f / 1.2f), 1f, 60f);
        }

        Vector3 desiredVel;
        float spd = speed * (kb != null && kb.leftShiftKey.isPressed ? fastMultiplier : 1f);

        if (autopilot && _waypoints.Count > 0)
        {
            Vector3 to = _waypoints[_wp] - Flat(transform.position);
            if (to.magnitude < 3f)
            {
                _wp = (_wp + 1) % _waypoints.Count;
                to = _waypoints[_wp] - Flat(transform.position);
            }
            float targetYaw = Mathf.Atan2(to.x, to.z) * Mathf.Rad2Deg;
            _yaw = Mathf.MoveTowardsAngle(_yaw, targetYaw, turnSpeed * dt);
            float align = Mathf.Clamp01(1f - Mathf.Abs(Mathf.DeltaAngle(_yaw, targetYaw)) / 90f);
            desiredVel = Quaternion.Euler(0, _yaw, 0) * Vector3.forward * spd * align;
        }
        else
        {
            Vector3 input = Vector3.zero;
            if (kb != null)
            {
                if (kb.wKey.isPressed) input.z += 1;
                if (kb.sKey.isPressed) input.z -= 1;
                if (kb.dKey.isPressed) input.x += 1;
                if (kb.aKey.isPressed) input.x -= 1;
            }
            desiredVel = Quaternion.Euler(0, _yaw, 0) * input.normalized * spd;
        }

        if (kb != null)
        {
            if (kb.eKey.isPressed) altitudeAGL += 5f * dt;
            if (kb.qKey.isPressed) altitudeAGL -= 5f * dt;
        }
        altitudeAGL = Mathf.Clamp(altitudeAGL, 2f, 120f);

        // 부드러운 가감속
        _velocity = Vector3.Lerp(_velocity, desiredVel, 1f - Mathf.Exp(-3f * dt));
        Vector3 pos = transform.position + _velocity * dt;

        // 고도 유지: 현재 위치와 10 m 앞 지형 중 높은 쪽 기준
        Vector3 ahead = pos + (_velocity.sqrMagnitude > 0.01f ? _velocity.normalized * 10f : Vector3.zero);
        float ground = Mathf.Max(GroundHeight(pos), GroundHeight(ahead));
        float targetY = ground + altitudeAGL;
        pos.y = Mathf.Lerp(transform.position.y, targetY, 1f - Mathf.Exp(-2f * dt));
        pos.y = Mathf.Max(pos.y, GroundHeight(pos) + 1.5f);

        transform.SetPositionAndRotation(pos, Quaternion.Euler(0, _yaw, 0));

        // 연출: 진행 방향으로 기울기, 로터 회전
        if (body != null)
        {
            Vector3 localVel = Quaternion.Inverse(transform.rotation) * _velocity;
            body.localRotation = Quaternion.Euler(localVel.z * 1.5f, 0, -localVel.x * 1.5f);
        }
        foreach (var r in _rotors) r.Rotate(0, 1800f * dt, 0, Space.Self);

        if (gimbal != null) gimbal.localRotation = Quaternion.Euler(gimbalPitch, 0, 0);
    }

    void OnGUI()
    {
        if (!showHud) return;
        float agl = transform.position.y - GroundHeight(transform.position);
        GUI.Label(new Rect(10, 30, 900, 24),
            $"드론 [{(autopilot ? "자동 수색" : "수동")}]  고도 {agl:0.0} m (목표 {altitudeAGL:0})  " +
            $"속도 {_velocity.magnitude:0.0} m/s  짐벌 {gimbalPitch:0}°");
        GUI.Label(new Rect(10, 50, 900, 24),
            "P 자동/수동   WASD 이동   E/Q 고도   우클릭 드래그 방향·짐벌   휠 속도   V 시점 전환");
    }
}
