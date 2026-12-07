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
        // 출발 자리에 다른 구급차가 있으면(동시 출동·막 복귀한 차) 그 뒤에 줄을 선다
        Vector3 back = path.Count > 0 ? -Vector3.ProjectOnPlane(path[0] - start, Vector3.up).normalized : Vector3.back;
        for (int k = 0; k < 8 && Occupied(start, CarSpacing - 0.5f); k++) start += back * CarSpacing;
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

    // 현장 정차: 조난자 쪽 갓길 (도로 중심에서 5.5 m, 폭 14 m 도로 → 차 바깥면 6.6 m, 지나가는 차선 중심과 3.1 m).
    // 예전에는 중심에서 3 m 안이라 오가는 차선 하나를 막아, 뒤에 온 구급차가 추월하다 멈춤 (2026-11-29)
    const float ParkOffset = 5.5f;
    static float Side(float d) => d >= 0f ? 1f : -1f;
    const float PreStop = 12f;              // 갓길로 비스듬히 들어가기 시작하는 거리 (정차 지점 앞)
    const float JunctionClear = 10.5f;      // 교차로 중심선에서 이만큼은 세우지 않음 (도로 반폭 7 + 차 반길이 2.45 + 1)
    const float CarSpacing = 8f;            // 구급차끼리 앞뒤 간격 (차 길이 4.9 m + 사람이 지나갈 틈 3 m)

    static Vector3 Flat(Vector3 v) => new Vector3(v.x, 0, v.z);

    /// <summary>p에서 r m 안에 다른 구급차(현재 위치)가 있는지.</summary>
    static bool Occupied(Vector3 p, float r)
    {
        foreach (var v in RescueVehicle.All)
            if (v != null && Vector3.Distance(Flat(v.transform.position), Flat(p)) < r) return true;
        return false;
    }

    /// <summary>
    /// 현장 정차 위치: 다른 구급차가 세웠거나 세우러 가는 자리와 CarSpacing 이상 떨어지게,
    /// 도로를 따라 앞뒤로 7 m씩 옮겨 본다 (가까운 조난자 두 명에게 출동하면 같은 자리에 겹쳐 서던 문제).
    /// </summary>
    Vector3 FreeStop(Vector3 stop, Vector3 along)
    {
        float lo = streetLines[0] - 4f, hi = streetLines[streetLines.Length - 1] + 4f;
        foreach (float o in new[] { 0f, 1f, -1f, 2f, -2f, 3f, -3f, 4f, -4f })
        {
            Vector3 c = stop + along * (o * CarSpacing);
            float a = Vector3.Dot(c, along);
            if (a < lo || a > hi) continue;
            // 교차로와 그 주변은 피함: 모퉁이에 세우면 다른 방향 도로로 지나가는 차의 길을 막음 (2026-11-29)
            bool nearJunction = false;
            foreach (float l in streetLines) if (Mathf.Abs(a - l) < JunctionClear) nearJunction = true;
            if (nearJunction) continue;
            bool free = true;
            foreach (var v in RescueVehicle.All)
                if (v != null && !v.Returning && Vector3.Distance(Flat(v.ParkSpot), Flat(c)) < CarSpacing - 0.5f) { free = false; break; }
            // 갓길에 불탄 차·큰 잔해·쓰러진 사람이 있으면 다른 자리 (바닥에서 0.6 m 위만 검사: 낮은 잔해는 밟고 섬)
            if (free && Physics.CheckBox(c + Vector3.up * 1.2f, new Vector3(RescueVehicle.HalfWidth + 0.3f, 0.6f, RescueVehicle.HalfLength + 0.3f),
                                         Quaternion.LookRotation(along), ~0, QueryTriggerInteraction.Ignore)) free = false;
            // 누워 있는 사람(조난자·구조대원)은 낮으므로 사람 레이어만 바닥부터 따로 (주변 1 m 여유)
            if (free && Physics.CheckBox(c + Vector3.up * 0.6f, new Vector3(RescueVehicle.HalfWidth + 1f, 0.6f, RescueVehicle.HalfLength + 1f),
                                         Quaternion.LookRotation(along), 1 << SurvivorTracker.VictimLayer, QueryTriggerInteraction.Ignore)) free = false;
            if (free) return c;
        }
        return stop;
    }

    /// <summary>
    /// 막혔다고 그 자리에 세우면 안 되는 곳: 교차로 주변과 기지 진입로(기지 → 진입 교차로, 모든 구급차가 오가는 유일한 길).
    /// 2026-12-07 Unity: 로봇 출발점이 진입 교차로라 구급차 1이 "로봇이 길을 막아" 교차로에 정차, 3도 교차로에 정차 →
    /// 뒤차들이 반대 차선으로 추월하다 복귀 차와 마주 막혀 11대가 진입로에서 500초 넘게 교착.
    /// </summary>
    public bool NoParkZone(Vector3 p)
    {
        float lo = streetLines[0];
        if (Mathf.Abs(p.x - lo) < 7f + RescueVehicle.HalfWidth && p.z < lo) return true;    // 진입로 (도로 반폭 7 m)
        foreach (float a in streetLines)
            foreach (float b in streetLines)
                if (Mathf.Abs(p.x - a) < JunctionClear && Mathf.Abs(p.z - b) < JunctionClear) return true;
        return false;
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
            stop = new Vector3(nx + Side(victim.x - nx) * ParkOffset, 0, victim.z);
            junction = new Vector3(nx, 0, Nearest(victim.z));
        }
        else
        {
            stop = new Vector3(victim.x, 0, nz + Side(victim.z - nz) * ParkOffset);
            junction = new Vector3(Nearest(victim.x), 0, nz);
        }

        stop = FreeStop(stop, onVertical ? Vector3.forward : Vector3.right);

        // 진입 교차로 → junction : 가로(z = entry.z) 먼저, 그다음 세로(x = junction.x)
        if (!Mathf.Approximately(entry.x, junction.x)) pts.Add(new Vector3(junction.x, 0, entry.z));
        if (!Mathf.Approximately(entry.z, junction.z)) pts.Add(new Vector3(junction.x, 0, junction.z));
        // junction → 정차 지점: 차선을 따라 정차 지점 12 m 앞까지 간 뒤 비스듬히(약 15°) 갓길로 들어가 도로와 나란히 선다.
        // (예전: 정차 지점 옆에서 90° 꺾어 들어가 도로와 직각으로 서서 차체가 차선까지 튀어나옴, 2026-11-29)
        Vector3 along = onVertical ? Vector3.forward : Vector3.right;
        Vector3 onRoad = onVertical ? new Vector3(junction.x, 0, stop.z) : new Vector3(stop.x, 0, junction.z);
        float dirSign = Vector3.Dot(onRoad - junction, along) >= 0f ? 1f : -1f;
        Vector3 pre = onRoad - along * dirSign * PreStop;
        if (Vector3.Dot(pre - junction, along) * dirSign < 1f) pre = junction + along * dirSign * 1f;   // 교차로 뒤로 넘어가지 않게
        pts.Add(pre);
        pts.Add(stop);
        return pts;
    }
}
