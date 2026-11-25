// 메뉴 SAR > Capture Victim Views : 조난자마다 로봇 눈높이(1.4 m)에서 사진을 찍어
// SARBridge/views/ 에 PNG로 저장한다. Python에서 YOLO 인식률을 확인하는 용도.

using System.IO;
using UnityEditor;
using UnityEngine;

public static class SarVictimViews
{
    [MenuItem("SAR/Capture Victim Views")]
    public static void Capture()
    {
        var people = GameObject.Find("People");
        if (people == null) { Debug.LogError("[SAR] People 오브젝트가 없습니다. 먼저 월드를 만드세요."); return; }

        string dir = Path.Combine(Directory.GetParent(Application.dataPath).FullName, "SARBridge", "views");
        Directory.CreateDirectory(dir);
        foreach (var f in Directory.GetFiles(dir, "*.png")) File.Delete(f);

        const int w = 1280, h = 720;
        var rt = new RenderTexture(w, h, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
        var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
        var camGo = new GameObject("_ViewCam") { hideFlags = HideFlags.HideAndDontSave };
        var cam = camGo.AddComponent<Camera>();
        cam.fieldOfView = 70f;
        cam.nearClipPlane = 0.05f;
        cam.farClipPlane = 400f;
        cam.targetTexture = rt;

        int n = 0;
        float[] dists = { 6f, 12f };
        foreach (Transform p in people.transform)
        {
            // 사람 중심 (자세에 따라 다름)
            var bounds = new Bounds(p.position, Vector3.zero);
            foreach (var r in p.GetComponentsInChildren<Renderer>()) bounds.Encapsulate(r.bounds);

            foreach (float dist in dists)
            {
                // 길 쪽(사람이 바라보는 방향)에서 바라봄
                Vector3 facing = p.forward;
                var eye = bounds.center + facing * dist;
                eye.y = Mathf.Max(GroundAt(eye), 0f) + 1.4f;
                cam.transform.position = eye;
                cam.transform.LookAt(bounds.center);
                cam.Render();

                RenderTexture.active = rt;
                tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
                tex.Apply();
                RenderTexture.active = null;
                File.WriteAllBytes(Path.Combine(dir, $"{p.name}_{dist:0}m.png"), tex.EncodeToPNG());
                n++;
            }
        }

        Object.DestroyImmediate(camGo);
        Object.DestroyImmediate(tex);
        rt.Release();
        Debug.Log($"[SAR] 조난자 시점 이미지 {n}장 저장: {dir}");
    }

    // 메뉴 SAR > Capture Victim Views (RGB + Thermal) : 같은 시점을 일반 카메라와 열화상(가상)으로 찍어
    // SARBridge/views_thermal/{rgb,thermal}/ 에 저장. 열화상: 사람 = 뜨거움(흰색), 나머지 = 차가움(어두운 회색 음영), 하늘 = 검정.
    // 실제 열화상보다 대비가 이상적인 조건(체온과 주변 온도 차가 큼)이라 '최대로 기대할 수 있는 효과'를 보는 실험이다.
    [MenuItem("SAR/Capture Victim Views (RGB + Thermal)")]
    public static void CaptureThermal()
    {
        var people = GameObject.Find("People");
        if (people == null) { Debug.LogError("[SAR] People 오브젝트가 없습니다. 먼저 월드를 만드세요."); return; }

        string root = Path.Combine(Directory.GetParent(Application.dataPath).FullName, "SARBridge", "views_thermal");
        string rgbDir = Path.Combine(root, "rgb"), thDir = Path.Combine(root, "thermal");
        foreach (var d in new[] { rgbDir, thDir })
        {
            Directory.CreateDirectory(d);
            foreach (var f in Directory.GetFiles(d, "*.png")) File.Delete(f);
        }

        const int w = 1280, h = 720;
        var rt = new RenderTexture(w, h, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
        var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
        var camGo = new GameObject("_ViewCam") { hideFlags = HideFlags.HideAndDontSave };
        var cam = camGo.AddComponent<Camera>();
        cam.fieldOfView = 70f;
        cam.nearClipPlane = 0.05f;
        cam.farClipPlane = 400f;
        cam.targetTexture = rt;

        // 열화상용 재질
        var hot = new Material(Shader.Find("Universal Render Pipeline/Unlit"));
        hot.SetColor("_BaseColor", new Color(0.93f, 0.93f, 0.93f));
        var cool = new Material(Shader.Find("Universal Render Pipeline/Lit"));
        cool.SetColor("_BaseColor", new Color(0.22f, 0.22f, 0.22f));
        cool.SetFloat("_Smoothness", 0f);

        var renderers = Object.FindObjectsByType<Renderer>(FindObjectsInactive.Exclude, FindObjectsSortMode.None);
        var saved = new Material[renderers.Length][];
        var enabled = new bool[renderers.Length];

        void Shoot(string path)
        {
            cam.Render();
            RenderTexture.active = rt;
            tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
            tex.Apply();
            RenderTexture.active = null;
            File.WriteAllBytes(path, tex.EncodeToPNG());
        }

        void Thermal(bool on)
        {
            for (int i = 0; i < renderers.Length; i++)
            {
                var r = renderers[i];
                if (r == null) continue;
                if (on)
                {
                    saved[i] = r.sharedMaterials;
                    enabled[i] = r.enabled;
                    if (r is ParticleSystemRenderer) { r.enabled = false; continue; }   // 연기·불꽃은 제외
                    var m = r.gameObject.layer == SurvivorTracker.VictimLayer ? hot : cool;
                    var arr = new Material[saved[i].Length];
                    for (int k = 0; k < arr.Length; k++) arr[k] = m;
                    r.sharedMaterials = arr;
                }
                else
                {
                    r.sharedMaterials = saved[i];
                    r.enabled = enabled[i];
                }
            }
            cam.clearFlags = on ? CameraClearFlags.SolidColor : CameraClearFlags.Skybox;
            cam.backgroundColor = Color.black;
        }

        bool fog = RenderSettings.fog;
        int n = 0;
        try
        {
            foreach (Transform p in people.transform)
            {
                var bounds = new Bounds(p.position, Vector3.zero);
                foreach (var r in p.GetComponentsInChildren<Renderer>()) bounds.Encapsulate(r.bounds);
                foreach (float dist in new[] { 6f, 12f })
                {
                    var eye = bounds.center + p.forward * dist;
                    eye.y = Mathf.Max(GroundAt(eye), 0f) + 1.4f;
                    cam.transform.position = eye;
                    cam.transform.LookAt(bounds.center);
                    string file = $"{p.name}_{dist:0}m.png";

                    Shoot(Path.Combine(rgbDir, file));
                    Thermal(true);
                    RenderSettings.fog = false;
                    Shoot(Path.Combine(thDir, file));
                    RenderSettings.fog = fog;
                    Thermal(false);
                    n++;
                }
            }
        }
        finally
        {
            RenderSettings.fog = fog;
            Object.DestroyImmediate(camGo);
            Object.DestroyImmediate(tex);
            Object.DestroyImmediate(hot);
            Object.DestroyImmediate(cool);
            rt.Release();
        }
        Debug.Log($"[SAR] 조난자 시점 RGB·열화상 이미지 {n}쌍 저장: {root}");
    }

    // 메뉴 SAR > Capture Showcase : 로봇 클로즈업·도시 전경을 SARBridge/views/showcase_*.png 로 저장
    [MenuItem("SAR/Capture Showcase")]
    public static void Showcase()
    {
        var robot = GameObject.Find("Robot");
        if (robot == null) { Debug.LogError("[SAR] Robot이 없습니다."); return; }
        string dir = Path.Combine(Directory.GetParent(Application.dataPath).FullName, "SARBridge", "views");
        Directory.CreateDirectory(dir);

        var r = robot.transform;
        var head = r.Find("Chassis/Pan/Tilt");
        Vector3 headPos = head != null ? head.position : r.position + Vector3.up * 1.4f;
        var shots = new (string name, Vector3 pos, Vector3 look, float fov)[]
        {
            ("robot_front", r.position + r.forward * 2.2f + r.right * 0.9f + Vector3.up * 1.3f, headPos - Vector3.up * 0.35f, 50f),
            ("robot_face", headPos + r.forward * 0.9f + Vector3.up * 0.05f, headPos, 45f),
            ("robot_side", r.position - r.right * 3f + r.forward * 0.5f + Vector3.up * 1.6f, r.position + Vector3.up * 0.7f, 50f),
            ("city_overview", new Vector3(-120f, 60f, -120f), new Vector3(0, 0, 0), 60f),
        };

        const int w = 1280, h = 720;
        var rt = new RenderTexture(w, h, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
        var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
        var camGo = new GameObject("_ShowcaseCam") { hideFlags = HideFlags.HideAndDontSave };
        var cam = camGo.AddComponent<Camera>();
        cam.nearClipPlane = 0.02f;
        cam.farClipPlane = 800f;
        cam.targetTexture = rt;
        foreach (var (name, pos, look, fov) in shots)
        {
            cam.fieldOfView = fov;
            cam.transform.position = pos;
            cam.transform.LookAt(look);
            cam.Render();
            RenderTexture.active = rt;
            tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
            tex.Apply();
            RenderTexture.active = null;
            File.WriteAllBytes(Path.Combine(dir, $"showcase_{name}.png"), tex.EncodeToPNG());
        }
        Object.DestroyImmediate(camGo);
        Object.DestroyImmediate(tex);
        rt.Release();
        Debug.Log($"[SAR] 쇼케이스 이미지 {shots.Length}장 저장");
    }

    static float GroundAt(Vector3 p)
    {
        if (Physics.Raycast(p + Vector3.up * 30f, Vector3.down, out var hit, 60f, ~(1 << SurvivorTracker.VictimLayer))) return hit.point.y;
        return 0f;
    }
}
