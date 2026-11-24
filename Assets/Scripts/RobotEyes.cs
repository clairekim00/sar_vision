// 로봇 눈 애니메이션: 수색 중 눈동자가 스캔 방향을 따라가고 이리저리 살피며, 가끔 깜빡인다.
// SetDetected(true)를 호출하면 눈이 빨갛게 바뀐다 (Python 탐지 결과 연동용).

using UnityEngine;

public class RobotEyes : MonoBehaviour
{
    public Transform[] eyes;        // 깜빡임 (세로로 눌림)
    public Transform[] pupils;      // 눈동자 이동
    public Renderer[] irises;       // 색 변경
    public RobotController robot;

    public Color searchColor = new Color(0.2f, 0.85f, 1f);
    public Color detectColor = new Color(1f, 0.12f, 0.08f);
    public float glow = 1.6f;
    public float pupilRange = 0.025f;

    public bool Detected { get; private set; }

    MaterialPropertyBlock _mpb;
    Vector3[] _pupilBase;
    Vector2 _look, _lookTarget;
    float _nextSaccade, _nextBlink, _blinkT = -1f, _lastPan, _detectTimer;

    void Start()
    {
        _mpb = new MaterialPropertyBlock();
        _pupilBase = new Vector3[pupils.Length];
        for (int i = 0; i < pupils.Length; i++) _pupilBase[i] = pupils[i].localPosition;
        _nextBlink = Time.time + Random.Range(2f, 5f);
        ApplyColor();
    }

    /// <summary>사람을 발견했을 때 호출. hold초 동안 빨간 눈 유지.</summary>
    public void SetDetected(bool detected, float hold = 1.5f)
    {
        if (detected) _detectTimer = hold;
        if (Detected == detected) return;
        Detected = detected;
        ApplyColor();
    }

    void ApplyColor()
    {
        if (irises == null) return;
        var c = Detected ? detectColor : searchColor;
        foreach (var r in irises)
        {
            if (r == null) continue;
            r.GetPropertyBlock(_mpb);
            _mpb.SetColor("_BaseColor", c);
            _mpb.SetColor("_EmissionColor", c * glow);
            r.SetPropertyBlock(_mpb);
        }
    }

    void Update()
    {
        float dt = Time.deltaTime;

        if (Detected)
        {
            _detectTimer -= dt;
            if (_detectTimer <= 0f) SetDetected(false);
        }

        // 눈동자: 헤드가 도는 방향을 먼저 보고 + 가끔 다른 곳을 힐끗
        float pan = robot != null ? robot.PanAngle : 0f;
        float panVel = dt > 0 ? (pan - _lastPan) / dt : 0f;
        _lastPan = pan;

        if (Time.time > _nextSaccade)
        {
            _lookTarget = new Vector2(Random.Range(-0.6f, 0.6f), Random.Range(-0.5f, 0.4f));
            _nextSaccade = Time.time + Random.Range(0.4f, 1.6f);
        }
        Vector2 target = Detected ? Vector2.zero : _lookTarget + new Vector2(Mathf.Clamp(panVel / 40f, -0.8f, 0.8f), 0);
        target = Vector2.ClampMagnitude(target, 1f);
        _look = Vector2.Lerp(_look, target, 1f - Mathf.Exp(-12f * dt));
        for (int i = 0; i < pupils.Length; i++)
            pupils[i].localPosition = _pupilBase[i] + new Vector3(_look.x, _look.y, 0) * pupilRange;

        // 깜빡임
        if (_blinkT < 0f && Time.time > _nextBlink)
        {
            _blinkT = 0f;
            _nextBlink = Time.time + Random.Range(2.5f, 6f);
        }
        float open = 1f;
        if (_blinkT >= 0f)
        {
            _blinkT += dt;
            const float dur = 0.16f;
            open = Mathf.Abs(_blinkT / dur * 2f - 1f);
            if (_blinkT >= dur) { _blinkT = -1f; open = 1f; }
        }
        foreach (var e in eyes)
        {
            var s = e.localScale;
            e.localScale = new Vector3(s.x, Mathf.Max(0.08f, open), s.z);
        }
    }
}
