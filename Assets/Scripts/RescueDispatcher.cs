// 구조대 출동: 생존자 위치 → 도로망 경로 계산 → 구급차 생성

using System;
using System.Collections.Generic;
using UnityEngine;

public class RescueDispatcher : MonoBehaviour
{
    [Tooltip("도로 중심선 좌표 (가로·세로 공통)")]
    public float[] streetLines = { -87f, -29f, 29f, 87f };
    public Transform baseSpot;               // 구조 기지 출발점
    public float speed = 9f;

    public readonly List<RescueVehicle> Vehicles = new List<RescueVehicle>();

    public RescueVehicle Dispatch(Vector3 victim, int survivorId, Action onArrived,
                                  Action<bool> onLoaded = null, Action onReturned = null)
    {
        var path = Route(victim);
        var amb = AmbulanceFactory.Ambulance(null, out var lights, out var beacons);
        amb.name = $"Ambulance_{survivorId}";
        Vector3 start = baseSpot != null ? baseSpot.position : new Vector3(streetLines[0], 0, streetLines[0] - 45f);
        amb.transform.position = start;
        if (path.Count > 0)
            amb.transform.rotation = Quaternion.LookRotation(Vector3.ProjectOnPlane(path[0] - start, Vector3.up).normalized + Vector3.forward * 1e-4f);

        var v = amb.AddComponent<RescueVehicle>();
        v.speed = speed;
        v.path = path;
        v.victim = victim;
        v.lights = lights;
        v.beacons = beacons;
        v.onArrived = onArrived;
        v.onLoaded = onLoaded;
        v.onReturned = onReturned;
        Vehicles.Add(v);
        return v;
    }

    float Nearest(float v)
    {
        float best = streetLines[0];
        foreach (var c in streetLines) if (Mathf.Abs(c - v) < Mathf.Abs(best - v)) best = c;
        return best;
    }

    /// <summary>기지 → 도시 진입 교차로 → (도로망 따라) → 생존자와 가장 가까운 도로 지점.</summary>
    public List<Vector3> Route(Vector3 victim)
    {
        var pts = new List<Vector3>();
        float c0 = streetLines[0];
        Vector3 entry = new Vector3(c0, 0, c0);
        pts.Add(entry);

        // 생존자에 가장 가까운 도로 중심선 위의 정차 지점 (중심선에서 생존자 쪽으로 3 m)
        float nx = Nearest(victim.x), nz = Nearest(victim.z);
        bool onVertical = Mathf.Abs(victim.x - nx) <= Mathf.Abs(victim.z - nz);
        Vector3 stop, junction;
        if (onVertical)
        {
            float lane = Mathf.Clamp(victim.x - nx, -3f, 3f);
            stop = new Vector3(nx + lane, 0, victim.z);
            junction = new Vector3(nx, 0, Nearest(victim.z));
        }
        else
        {
            float lane = Mathf.Clamp(victim.z - nz, -3f, 3f);
            stop = new Vector3(victim.x, 0, nz + lane);
            junction = new Vector3(Nearest(victim.x), 0, nz);
        }

        // 진입 교차로 → junction : 가로(z = entry.z) 먼저, 그다음 세로(x = junction.x)
        if (!Mathf.Approximately(entry.x, junction.x)) pts.Add(new Vector3(junction.x, 0, entry.z));
        if (!Mathf.Approximately(entry.z, junction.z)) pts.Add(new Vector3(junction.x, 0, junction.z));
        // junction → 정차 지점 (같은 도로 위)
        pts.Add(onVertical ? new Vector3(junction.x, 0, stop.z) : new Vector3(stop.x, 0, junction.z));
        pts.Add(stop);
        return pts;
    }
}
