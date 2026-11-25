// 구조대: 생존자 위치를 받으면 구조 기지에서 구급차를 출동시켜 도로를 따라 이동한다.
//
//   RescueDispatcher : 출동 명령 → 도로망 경로 계산 → 구급차 생성 (RescueDispatcher.cs)
//   RescueVehicle    : 경로 주행, 경광등 점멸, 도착 시 구조대원 하차 (RescueVehicle.cs)
//   MonoBehaviour는 파일 이름과 클래스 이름이 같아야 씬에 저장되므로 파일을 나눈다.
//   AmbulanceFactory : 구급차·구조대원 모델 생성 (에디터/런타임 공용)

using System;
using System.Collections.Generic;
using UnityEngine;

public static class AmbulanceFactory
{
    static readonly Dictionary<string, Material> Cache = new Dictionary<string, Material>();

    public static Material Mat(Color c, float smooth = 0.4f, Color? emission = null)
    {
        string key = $"{c}{smooth}{emission}";
        if (Cache.TryGetValue(key, out var m) && m != null) return m;
        m = new Material(Shader.Find("Universal Render Pipeline/Lit"));
        m.SetColor("_BaseColor", c);
        m.SetFloat("_Smoothness", smooth);
        if (emission.HasValue)
        {
            m.EnableKeyword("_EMISSION");
            m.SetColor("_EmissionColor", emission.Value);
        }
        Cache[key] = m;
        return m;
    }

    static GameObject Box(Transform p, Vector3 pos, Vector3 size, Material m, string name)
    {
        var g = GameObject.CreatePrimitive(PrimitiveType.Cube);
        g.name = name;
        UnityEngine.Object.DestroyImmediate(g.GetComponent<Collider>());
        g.transform.SetParent(p, false);
        g.transform.localPosition = pos;
        g.transform.localScale = size;
        g.GetComponent<Renderer>().sharedMaterial = m;
        return g;
    }

    /// <summary>구급차. 원점 = 바닥 중앙, 정면 = +z. lights[0]=빨강, lights[1]=파랑 경광등.</summary>
    public static GameObject Ambulance(Transform parent, out Light[] lights, out Renderer[] beacons)
    {
        var white = Mat(new Color(0.92f, 0.92f, 0.9f), 0.6f);
        var red = Mat(new Color(0.8f, 0.05f, 0.05f), 0.5f);
        var dark = Mat(new Color(0.08f, 0.08f, 0.09f), 0.3f);
        var glass = Mat(new Color(0.15f, 0.2f, 0.25f), 0.9f);
        var redLamp = Mat(new Color(1f, 0.1f, 0.1f), 0.8f, new Color(2.5f, 0.1f, 0.1f));
        var blueLamp = Mat(new Color(0.1f, 0.3f, 1f), 0.8f, new Color(0.1f, 0.4f, 2.5f));

        var root = new GameObject("Ambulance");
        if (parent != null) root.transform.SetParent(parent, false);
        var t = root.transform;

        Box(t, new Vector3(0, 1.45f, -0.6f), new Vector3(2.1f, 2.1f, 3.6f), white, "Box");
        Box(t, new Vector3(0, 1.05f, 1.75f), new Vector3(2.0f, 1.3f, 1.3f), white, "Cab");
        Box(t, new Vector3(0, 1.4f, 2.41f), new Vector3(1.8f, 0.55f, 0.02f), glass, "Windshield");
        Box(t, new Vector3(0, 0.55f, 2.45f), new Vector3(2.0f, 0.35f, 0.1f), dark, "Bumper");
        // 빨간 줄무늬 + 적십자
        Box(t, new Vector3(0, 1.0f, 0.4f), new Vector3(2.12f, 0.18f, 5.6f), red, "Stripe");
        for (int s = -1; s <= 1; s += 2)
        {
            Box(t, new Vector3(s * 1.06f, 1.75f, -0.6f), new Vector3(0.02f, 0.8f, 0.25f), red, "CrossV");
            Box(t, new Vector3(s * 1.06f, 1.75f, -0.6f), new Vector3(0.02f, 0.25f, 0.8f), red, "CrossH");
        }
        Box(t, new Vector3(0, 1.75f, -2.41f), new Vector3(0.7f, 0.22f, 0.02f), red, "BackCrossH");
        Box(t, new Vector3(0, 1.75f, -2.41f), new Vector3(0.22f, 0.7f, 0.02f), red, "BackCrossV");
        // 바퀴
        for (int i = 0; i < 4; i++)
        {
            var w = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            UnityEngine.Object.DestroyImmediate(w.GetComponent<Collider>());
            w.name = "Wheel";
            w.transform.SetParent(t, false);
            w.transform.localPosition = new Vector3(i % 2 == 0 ? 0.95f : -0.95f, 0.42f, i < 2 ? 1.7f : -1.5f);
            w.transform.localRotation = Quaternion.Euler(0, 0, 90);
            w.transform.localScale = new Vector3(0.84f, 0.15f, 0.84f);
            w.GetComponent<Renderer>().sharedMaterial = dark;
        }
        // 경광등
        var r = Box(t, new Vector3(0.45f, 1.82f, 1.75f), new Vector3(0.6f, 0.16f, 0.3f), redLamp, "BeaconRed");
        var b = Box(t, new Vector3(-0.45f, 1.82f, 1.75f), new Vector3(0.6f, 0.16f, 0.3f), blueLamp, "BeaconBlue");
        beacons = new[] { r.GetComponent<Renderer>(), b.GetComponent<Renderer>() };
        lights = new Light[2];
        for (int i = 0; i < 2; i++)
        {
            var lg = new GameObject(i == 0 ? "RedLight" : "BlueLight");
            lg.transform.SetParent(t, false);
            lg.transform.localPosition = new Vector3(i == 0 ? 0.45f : -0.45f, 2.2f, 1.75f);
            var l = lg.AddComponent<Light>();
            l.type = LightType.Point;
            l.range = 14f;
            l.intensity = 5f;
            l.color = i == 0 ? new Color(1f, 0.1f, 0.1f) : new Color(0.15f, 0.35f, 1f);
            lights[i] = l;
        }
        return root;
    }

    /// <summary>
    /// 주황 구조복 구조대원 (서 있는 자세, 원점 = 발, 정면 = +z).
    /// 걷기 애니메이션용 관절: HipL/HipR(엉덩이), ShoulderL/ShoulderR(어깨) — 조난자 모델과 같은 이름.
    /// </summary>
    public static GameObject Rescuer(Transform parent)
    {
        var suit = Mat(new Color(0.95f, 0.45f, 0.05f), 0.3f);
        var reflect = Mat(new Color(0.9f, 0.9f, 0.6f), 0.8f, new Color(0.4f, 0.4f, 0.25f));
        var helmet = Mat(new Color(0.95f, 0.95f, 0.95f), 0.7f);
        var skin = Mat(new Color(0.85f, 0.65f, 0.5f), 0.3f);
        var dark = Mat(new Color(0.1f, 0.1f, 0.1f), 0.3f);

        var root = new GameObject("Rescuer");
        if (parent != null) root.transform.SetParent(parent, false);
        var t = root.transform;

        for (int s = -1; s <= 1; s += 2)
        {
            var hip = Joint(s > 0 ? "HipR" : "HipL", t, new Vector3(0.1f * s, 0.9f, 0));
            Prim(PrimitiveType.Capsule, hip, new Vector3(0, -0.45f, 0), new Vector3(0.16f, 0.45f, 0.16f), suit);
            Prim(PrimitiveType.Cube, hip, new Vector3(0, -0.86f, 0.04f), new Vector3(0.13f, 0.08f, 0.26f), dark);
            var sh = Joint(s > 0 ? "ShoulderR" : "ShoulderL", t, new Vector3(0.26f * s, 1.45f, 0));
            Prim(PrimitiveType.Capsule, sh, new Vector3(0, -0.3f, 0), new Vector3(0.11f, 0.32f, 0.11f), suit);
            Prim(PrimitiveType.Sphere, sh, new Vector3(0, -0.6f, 0), new Vector3(0.09f, 0.1f, 0.09f), dark);   // 장갑
        }
        Prim(PrimitiveType.Capsule, t, new Vector3(0, 1.22f, 0), new Vector3(0.4f, 0.35f, 0.25f), suit);
        Prim(PrimitiveType.Cube, t, new Vector3(0, 1.2f, 0.0f), new Vector3(0.41f, 0.06f, 0.26f), reflect);
        Prim(PrimitiveType.Sphere, t, new Vector3(0, 1.68f, 0), new Vector3(0.2f, 0.23f, 0.21f), skin);
        Prim(PrimitiveType.Sphere, t, new Vector3(0, 1.75f, 0), new Vector3(0.25f, 0.18f, 0.27f), helmet);
        return root;
    }

    /// <summary>
    /// 들것. 원점 = 들것 바닥 판 중앙 (높이는 들고 있는 쪽이 정함), 길이 방향 = z.
    /// patient: 담요를 덮은 환자 (처음에는 꺼 두고 조난자를 옮길 때 켠다).
    /// </summary>
    public static GameObject Stretcher(Transform parent, out GameObject patient)
    {
        var frame = Mat(new Color(0.75f, 0.75f, 0.78f), 0.7f);
        var bed = Mat(new Color(0.95f, 0.45f, 0.05f), 0.3f);
        var blanket = Mat(new Color(0.2f, 0.35f, 0.7f), 0.2f);
        var skin = Mat(new Color(0.85f, 0.65f, 0.5f), 0.3f);
        var hair = Mat(new Color(0.12f, 0.09f, 0.06f), 0.3f);

        var root = new GameObject("Stretcher");
        if (parent != null) root.transform.SetParent(parent, false);
        var t = root.transform;
        for (int s = -1; s <= 1; s += 2)
        {
            var pole = Prim(PrimitiveType.Cylinder, t, new Vector3(0.27f * s, 0, 0), new Vector3(0.05f, 1.25f, 0.05f), frame);
            pole.transform.localRotation = Quaternion.Euler(90, 0, 0);
        }
        Prim(PrimitiveType.Cube, t, new Vector3(0, 0, 0), new Vector3(0.54f, 0.03f, 1.9f), bed);

        patient = new GameObject("Patient");
        var pt = patient.transform;
        pt.SetParent(t, false);
        Prim(PrimitiveType.Cube, pt, new Vector3(0, 0.1f, -0.2f), new Vector3(0.48f, 0.17f, 1.45f), blanket);
        Prim(PrimitiveType.Sphere, pt, new Vector3(0, 0.12f, 0.75f), new Vector3(0.2f, 0.2f, 0.24f), skin);
        Prim(PrimitiveType.Sphere, pt, new Vector3(0, 0.12f, 0.79f), new Vector3(0.21f, 0.21f, 0.2f), hair);
        var col = patient.AddComponent<BoxCollider>();
        col.center = new Vector3(0, 0.12f, 0);
        col.size = new Vector3(0.5f, 0.25f, 1.9f);
        patient.layer = SurvivorTracker.VictimLayer;
        patient.SetActive(false);
        return root;
    }

    static Transform Joint(string name, Transform parent, Vector3 pos)
    {
        var j = new GameObject(name).transform;
        j.SetParent(parent, false);
        j.localPosition = pos;
        return j;
    }

    static GameObject Prim(PrimitiveType type, Transform parent, Vector3 pos, Vector3 scale, Material m)
    {
        var g = GameObject.CreatePrimitive(type);
        UnityEngine.Object.DestroyImmediate(g.GetComponent<Collider>());
        g.transform.SetParent(parent, false);
        g.transform.localPosition = pos;
        g.transform.localScale = scale;
        g.GetComponent<Renderer>().sharedMaterial = m;
        return g;
    }
}
