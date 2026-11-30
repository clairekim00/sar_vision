// 탐조등 빛줄기: 먼지 낀 공기 속에 보이는 원뿔 모양 빛 (안쪽 밝은 원뿔 + 바깥 옅은 원뿔).
// Spotlight 오브젝트에 붙인다. 로봇 카메라(Python 전송 영상)에는 보이지 않도록 Overlay 레이어에 둔다.

using UnityEngine;
using UnityEngine.Rendering;

[RequireComponent(typeof(Light))]
public class SearchBeam : MonoBehaviour
{
    public float length = 16f;
    public Color color = new Color(0.75f, 0.88f, 1f);
    public float outerAlpha = 0.045f;
    public float innerAlpha = 0.10f;
    public bool flicker = true;

    // 2026-11-30: "너무 게임처럼 보임" → 빛줄기를 약 1/3로 옅게, 깜빡임 없앰 (LED 탐조등은 깜빡이지 않음).
    // 씬에 저장된 outerAlpha·innerAlpha·flicker 값과 상관없이 적용되도록 코드에서 곱함.
    const float Subtle = 0.35f;

    Light _light;
    Renderer[] _beams;
    float _baseIntensity;

    void Start()
    {
        _light = GetComponent<Light>();
        _baseIntensity = _light.intensity;
        var mat = MakeMaterial();
        float half = _light.spotAngle * 0.5f;
        _beams = new[]
        {
            MakeCone("BeamOuter", half * 0.95f, outerAlpha * Subtle, mat),
            MakeCone("BeamInner", half * 0.45f, innerAlpha * Subtle, mat),
        };
    }

    void Update()
    {
        bool on = _light.enabled;
        foreach (var b in _beams) if (b != null) b.enabled = on;
        _light.intensity = _baseIntensity;
    }

    Renderer MakeCone(string name, float halfAngle, float alpha, Material mat)
    {
        const int seg = 24, rings = 6;
        float radius = Mathf.Tan(halfAngle * Mathf.Deg2Rad) * length;
        var verts = new Vector3[seg * (rings + 1)];
        var cols = new Color[verts.Length];
        var tris = new int[seg * rings * 6];
        for (int r = 0; r <= rings; r++)
        {
            float t = r / (float)rings;
            float z = t * length, rad = Mathf.Lerp(0.04f, radius, t);
            float a = alpha * Mathf.Pow(1f - t, 1.6f);          // 멀어질수록 옅게
            for (int i = 0; i < seg; i++)
            {
                float ang = i / (float)seg * Mathf.PI * 2f;
                int k = r * seg + i;
                verts[k] = new Vector3(Mathf.Cos(ang) * rad, Mathf.Sin(ang) * rad, z);
                cols[k] = new Color(color.r, color.g, color.b, a);
            }
        }
        int ti = 0;
        for (int r = 0; r < rings; r++)
        for (int i = 0; i < seg; i++)
        {
            int a0 = r * seg + i, a1 = r * seg + (i + 1) % seg, b0 = a0 + seg, b1 = a1 + seg;
            tris[ti++] = a0; tris[ti++] = b0; tris[ti++] = a1;
            tris[ti++] = a1; tris[ti++] = b0; tris[ti++] = b1;
        }
        var mesh = new Mesh { name = name, vertices = verts, colors = cols, triangles = tris };
        mesh.RecalculateBounds();

        var go = new GameObject(name) { layer = FrameStreamer.OverlayLayer };
        go.transform.SetParent(transform, false);
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        var mr = go.AddComponent<MeshRenderer>();
        mr.sharedMaterial = mat;
        mr.shadowCastingMode = ShadowCastingMode.Off;
        mr.receiveShadows = false;
        return mr;
    }

    static Material MakeMaterial()
    {
        var m = new Material(Shader.Find("Universal Render Pipeline/Particles/Unlit"));
        m.SetColor("_BaseColor", Color.white);
        m.SetFloat("_Surface", 1f);
        m.SetFloat("_Blend", 2f);                               // Additive
        m.SetFloat("_Cull", 0f);                                // 양면
        m.SetOverrideTag("RenderType", "Transparent");
        m.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
        m.SetFloat("_DstBlend", (float)BlendMode.One);
        m.SetFloat("_ZWrite", 0f);
        m.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
        m.renderQueue = (int)RenderQueue.Transparent;
        return m;
    }
}
