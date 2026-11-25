// 구급차: 경로 주행, 경광등 점멸, 도착 시 구조대원 하차

using System;
using System.Collections.Generic;
using UnityEngine;

public class RescueVehicle : MonoBehaviour
{
    public static readonly List<RescueVehicle> All = new List<RescueVehicle>();
    /// <summary>현장에 내린 구조대원 (위치를 알고 있으므로 생존자 탐지에서 제외).</summary>
    public static readonly List<Transform> Rescuers = new List<Transform>();

    public float speed = 9f;
    public float lane = 2.4f;               // 도로 중심선에서 오른쪽으로 비켜 주행 (로봇은 중심선)
    public float safeDistance = 8f;         // 앞에 로봇이 있으면 멈추는 거리
    public bool Waiting { get; private set; }
    public List<Vector3> path = new List<Vector3>();
    public Vector3 victim;
    public Action onArrived;                // 현장 도착 (구조대원 하차)
    public Action<bool> onLoaded;           // 구조대원 탑승 완료 (true = 조난자 태움)
    public Action onReturned;               // 기지 복귀

    public bool Arrived { get; private set; }
    public bool Returning { get; private set; }
    public RescueCrew Crew { get; private set; }
    /// <summary>카메라가 따라갈 대상: 구조대원이 걸어 다니는 동안은 대열, 아니면 구급차.</summary>
    public Transform ViewTarget => Crew != null && Crew.OnFoot ? Crew.Focus : transform;
    public string StatusText => Returning ? "기지로 복귀 중" : Crew != null ? Crew.Status : Arrived ? "현장 도착" : "출동 중";
    public float RemainingDistance
    {
        get
        {
            if (Arrived || path.Count == 0) return 0f;
            float d = Vector3.Distance(transform.position, path[_i]);
            for (int k = _i; k < path.Count - 1; k++) d += Vector3.Distance(path[k], path[k + 1]);
            return d;
        }
    }

    public Light[] lights;
    public Renderer[] beacons;

    int _i;
    float _speedNow;
    Vector3 _start, _base;
    MaterialPropertyBlock _mpb;
    RobotController _robot;

    void OnEnable() => All.Add(this);
    void OnDisable() => All.Remove(this);

    void Start()
    {
        _mpb = new MaterialPropertyBlock();
        _start = _base = transform.position;
        _robot = FindFirstObjectByType<RobotController>();
    }

    Vector3 LaneTarget(int i)
    {
        if (i == path.Count - 1) return path[i];                 // 정차 지점은 그대로
        Vector3 from = i > 0 ? path[i - 1] : _start;
        Vector3 dir = Vector3.ProjectOnPlane(path[i] - from, Vector3.up);
        if (dir.sqrMagnitude < 0.01f) return path[i];
        return path[i] + Vector3.Cross(Vector3.up, dir.normalized) * lane;
    }

    bool RobotAhead()
    {
        if (_robot == null) return false;
        Vector3 to = _robot.transform.position - transform.position;
        to.y = 0;
        if (to.magnitude > safeDistance) return false;
        float ahead = Vector3.Dot(transform.forward, to);
        float side = Mathf.Abs(Vector3.Dot(transform.right, to));
        return ahead > 0f && side < 2.2f;                        // 진행 방향 앞, 차폭+여유 안쪽
    }

    void Update()
    {
        if (_mpb == null) _mpb = new MaterialPropertyBlock();
        // 경광등 점멸 (빨강/파랑 교대)
        bool phase = Mathf.Repeat(Time.time * 3f, 1f) < 0.5f;
        for (int k = 0; k < 2 && lights != null; k++)
        {
            bool on = (k == 0) == phase;
            if (lights[k] != null) lights[k].enabled = on;
            if (beacons != null && beacons[k] != null)
            {
                beacons[k].GetPropertyBlock(_mpb);
                var c = k == 0 ? new Color(2.5f, 0.1f, 0.1f) : new Color(0.1f, 0.4f, 2.5f);
                _mpb.SetColor("_EmissionColor", on ? c * 2f : c * 0.05f);
                beacons[k].SetPropertyBlock(_mpb);
            }
        }

        if (Arrived || path.Count == 0) return;

        Vector3 target = LaneTarget(_i);
        Vector3 to = target - transform.position;
        to.y = 0;
        bool last = _i == path.Count - 1;
        float brake = last ? Mathf.Clamp01(to.magnitude / 8f) : 1f;
        bool wasWaiting = Waiting;
        Waiting = RobotAhead();
        if (Waiting && !wasWaiting) Debug.Log($"[SAR] {name}: 앞에 로봇이 있어 정지");
        float wantSpeed = Waiting ? 0f : speed * Mathf.Max(brake, 0.15f);
        _speedNow = Mathf.MoveTowards(_speedNow, wantSpeed, (Waiting ? 14f : 6f) * Time.deltaTime);
        if (Waiting && _speedNow < 0.05f) return;

        if (to.magnitude < (last ? 0.6f : 1.5f))
        {
            if (last) { Arrive(); return; }
            _i++;
            return;
        }
        var want = Quaternion.LookRotation(to.normalized, Vector3.up);
        transform.rotation = Quaternion.RotateTowards(transform.rotation, want, 140f * Time.deltaTime);
        float align = Mathf.Clamp01(1f - Quaternion.Angle(transform.rotation, want) / 60f);
        transform.position += transform.forward * _speedNow * Mathf.Max(align, 0.2f) * Time.deltaTime;
    }

    void Arrive()
    {
        Arrived = true;
        if (Returning)
        {
            Debug.Log($"[SAR] {name}: 기지 도착");
            onReturned?.Invoke();
            Destroy(gameObject, 2f);
            return;
        }
        // 구조대원 2명이 들것을 들고 하차 → 조난자 구조 → 탑승하면 기지로 복귀
        var go = new GameObject($"RescueCrew_{name}");
        Crew = go.AddComponent<RescueCrew>();
        Crew.Begin(this, victim, found =>
        {
            onLoaded?.Invoke(found);
            ReturnToBase();
        });
        onArrived?.Invoke();
    }

    /// <summary>왔던 길을 거꾸로 따라 기지로 돌아간다.</summary>
    public void ReturnToBase()
    {
        var back = new List<Vector3>();
        for (int k = path.Count - 2; k >= 0; k--) back.Add(path[k]);
        back.Add(_base);
        _start = transform.position;
        path = back;
        _i = 0;
        _speedNow = 0f;
        Returning = true;
        Arrived = false;
        Debug.Log($"[SAR] {name}: 기지로 복귀 출발");
    }
}
