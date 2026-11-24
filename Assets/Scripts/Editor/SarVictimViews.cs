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
