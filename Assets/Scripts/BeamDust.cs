// 탐조등 빛줄기 속 떠다니는 먼지 입자 (화면 연출용, 로봇 카메라에는 안 보임).
using UnityEngine;
using UnityEngine.Rendering;

[RequireComponent(typeof(Light))]
public class BeamDust : MonoBehaviour
{
    public float length = 12f;
    public int maxParticles = 250;

    Light _light;
    ParticleSystem _ps;

    void Start()
    {
        _light = GetComponent<Light>();
        var go = new GameObject("BeamDust") { layer = FrameStreamer.OverlayLayer };
        go.transform.SetParent(transform, false);
        _ps = go.AddComponent<ParticleSystem>();
        _ps.Stop(true, ParticleSystemStopBehavior.StopEmittingAndClear);

        var main = _ps.main;
        main.loop = true;
        main.startLifetime = new ParticleSystem.MinMaxCurve(2f, 4f);
        main.startSpeed = new ParticleSystem.MinMaxCurve(0.02f, 0.15f);
        main.startSize = new ParticleSystem.MinMaxCurve(0.015f, 0.04f);
        main.startColor = new Color(1f, 0.97f, 0.9f, 0.2f);   // 2026-11-30: 0.5 → 0.2 (덜 게임 같게)
        main.maxParticles = maxParticles;
        main.simulationSpace = ParticleSystemSimulationSpace.World;

        var em = _ps.emission;
        em.rateOverTime = maxParticles / 3f;

        var sh = _ps.shape;
        sh.shapeType = ParticleSystemShapeType.Cone;
        sh.angle = _light.spotAngle * 0.4f;
        sh.radius = 0.05f;
        sh.length = length;
        sh.shapeType = ParticleSystemShapeType.ConeVolume;   // 원뿔 안 전체에서 생성

        var noise = _ps.noise;
        noise.enabled = true;
        noise.strength = 0.08f;
        noise.frequency = 0.4f;

        var col = _ps.colorOverLifetime;
        col.enabled = true;
        var g = new Gradient();
        g.SetKeys(new[] { new GradientColorKey(Color.white, 0f), new GradientColorKey(Color.white, 1f) },
                  new[] { new GradientAlphaKey(0f, 0f), new GradientAlphaKey(1f, 0.3f), new GradientAlphaKey(0f, 1f) });
        col.color = g;

        var r = go.GetComponent<ParticleSystemRenderer>();
        var m = new Material(Shader.Find("Universal Render Pipeline/Particles/Unlit"));
        m.SetFloat("_Surface", 1f);
        m.SetFloat("_Blend", 2f);
        m.SetOverrideTag("RenderType", "Transparent");
        m.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
        m.SetFloat("_DstBlend", (float)BlendMode.One);
        m.SetFloat("_ZWrite", 0f);
        m.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
        m.renderQueue = (int)RenderQueue.Transparent;
        m.SetTexture("_BaseMap", Radial());
        r.sharedMaterial = m;
        r.shadowCastingMode = ShadowCastingMode.Off;
        _ps.Play();
    }

    static Texture2D Radial()
    {
        const int n = 16;
        var t = new Texture2D(n, n, TextureFormat.RGBA32, false);
        for (int y = 0; y < n; y++)
        for (int x = 0; x < n; x++)
        {
            float d = new Vector2(x - n / 2f + 0.5f, y - n / 2f + 0.5f).magnitude / (n / 2f);
            t.SetPixel(x, y, new Color(1, 1, 1, Mathf.Clamp01(1f - d) * Mathf.Clamp01(1f - d)));
        }
        t.Apply();
        return t;
    }

    void Update()
    {
        var em = _ps.emission;
        em.enabled = _light.enabled;
    }
}
