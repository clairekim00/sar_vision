// 화면용 메인 카메라: 로봇을 뒤에서 따라가는 3인칭 시점 / 로봇 센서 카메라 시점 (V로 전환).

using UnityEngine;
using UnityEngine.InputSystem;

[RequireComponent(typeof(Camera))]
public class FollowCamera : MonoBehaviour
{
    public Transform target;          // 로봇
    public Camera povCamera;          // 로봇 센서 카메라
    public bool povView = false;

    public float distance = 5f;
    public float height = 2.2f;
    public float smooth = 4f;

    Camera _cam;
    float _defaultFov;

    void Start()
    {
        _cam = GetComponent<Camera>();
        _defaultFov = _cam.fieldOfView;
    }

    void LateUpdate()
    {
        if (target == null) return;
        var kb = Keyboard.current;
        if (kb != null && kb.vKey.wasPressedThisFrame) povView = !povView;

        if (povView && povCamera != null)
        {
            transform.SetPositionAndRotation(povCamera.transform.position, povCamera.transform.rotation);
            _cam.fieldOfView = povCamera.fieldOfView;
            return;
        }

        _cam.fieldOfView = _defaultFov;
        Vector3 fwd = Vector3.ProjectOnPlane(target.forward, Vector3.up).normalized;
        Vector3 desired = target.position - fwd * distance + Vector3.up * height;
        float t = 1f - Mathf.Exp(-smooth * Time.deltaTime);
        transform.position = Vector3.Lerp(transform.position, desired, t);
        Quaternion look = Quaternion.LookRotation(target.position + fwd * 3f + Vector3.up * 0.6f - transform.position);
        transform.rotation = Quaternion.Slerp(transform.rotation, look, t);
    }
}
