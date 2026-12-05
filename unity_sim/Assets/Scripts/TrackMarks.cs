// 궤도 자국: 로봇이 지나간 자리에 양쪽 궤도 무늬 자국을 남기고 천천히 사라지게 한다 (TrailRenderer 2개).

using UnityEngine;
using UnityEngine.Rendering;

public class TrackMarks : MonoBehaviour
{
    public float trackOffset = 0.57f;      // 차체 중심에서 궤도까지 (좌우)
    public float rearOffset = -0.55f;      // 자국이 생기는 위치 (뒤쪽)
    public float width = 0.26f;
    public float lifetime = 120f;          // 초
    public float lugsPerMeter = 3.5f;      // 궤도 돌기 간격
    public Color color = new Color(0.04f, 0.035f, 0.03f, 0.85f);

    void Start()
    {
        var mat = MakeMaterial();
        for (int s = -1; s <= 1; s += 2)
        {
            var go = new GameObject(s > 0 ? "TrackMarkR" : "TrackMarkL");
            go.transform.SetParent(transform, false);
            go.transform.localPosition = new Vector3(s * trackOffset, 0.035f, rearOffset);
            go.transform.localRotation = Quaternion.Euler(-90f, 0f, 0f);   // Z축이 위 → 띠가 바닥에 눕는다

            var tr = go.AddComponent<TrailRenderer>();
            tr.alignment = LineAlignment.TransformZ;
            tr.time = lifetime;
            tr.minVertexDistance = 0.12f;
            tr.widthMultiplier = width;
            tr.numCapVertices = 0;
            tr.textureMode = LineTextureMode.Tile;
            tr.textureScale = new Vector2(lugsPerMeter, 1f);
            tr.shadowCastingMode = ShadowCastingMode.Off;
            tr.receiveShadows = false;
            tr.material = mat;

            var g = new Gradient();
            g.SetKeys(
                new[] { new GradientColorKey(Color.white, 0f), new GradientColorKey(Color.white, 1f) },
                new[] { new GradientAlphaKey(1f, 0f), new GradientAlphaKey(0.8f, 0.8f), new GradientAlphaKey(0f, 1f) });
            tr.colorGradient = g;
        }
    }

    Material MakeMaterial()
    {
        // 궤도 돌기 무늬: 길이 방향(u)으로 진한 칸/옅은 칸 반복, 가장자리는 옅게
        const int w = 32, h = 16;
        var tex = new Texture2D(w, h, TextureFormat.RGBA32, true) { wrapMode = TextureWrapMode.Repeat };
        for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
        {
            float u = x / (float)w, v = y / (float)(h - 1);
            float a = u < 0.5f ? 1f : 0.45f;
            if (v < 0.1f || v > 0.9f) a *= 0.5f;
            a *= 0.85f + 0.15f * Mathf.PerlinNoise(x * 0.4f, y * 0.4f);
            tex.SetPixel(x, y, new Color(1, 1, 1, a));
        }
        tex.Apply();

        var m = new Material(Shader.Find("Universal Render Pipeline/Particles/Unlit"));
        m.SetTexture("_BaseMap", tex);
        m.SetColor("_BaseColor", color);
        m.SetFloat("_Surface", 1f);
        m.SetFloat("_Blend", 0f);
        m.SetOverrideTag("RenderType", "Transparent");
        m.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
        m.SetFloat("_DstBlend", (float)BlendMode.OneMinusSrcAlpha);
        m.SetFloat("_ZWrite", 0f);
        m.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
        m.renderQueue = (int)RenderQueue.Transparent - 10;
        return m;
    }
}
