// 불빛 깜빡임: 화재 조명의 밝기를 불규칙하게 바꾼다.

using UnityEngine;

[RequireComponent(typeof(Light))]
public class FireFlicker : MonoBehaviour
{
    public float amount = 0.45f;
    public float speed = 9f;

    Light _light;
    float _base, _seed;

    void Start()
    {
        _light = GetComponent<Light>();
        _base = _light.intensity;
        _seed = Random.value * 100f;
    }

    void Update()
    {
        float n = Mathf.PerlinNoise(Time.time * speed, _seed);
        _light.intensity = _base * (1f - amount + n * amount * 2f);
    }
}
