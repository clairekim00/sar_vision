// 단순 회전 (라이다 등 연출용).
using UnityEngine;

public class Spinner : MonoBehaviour
{
    public Vector3 axis = Vector3.up;
    public float degPerSec = 360f;

    void Update() => transform.Rotate(axis, degPerSec * Time.deltaTime, Space.Self);
}
