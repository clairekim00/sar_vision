// 화면용 메인 카메라: 드론을 뒤에서 따라가는 3인칭 시점 / 드론 카메라 시점 (V로 전환).

using UnityEngine;
using UnityEngine.InputSystem;

[RequireComponent(typeof(Camera))]
public class FollowCamera : MonoBehaviour
{
    public Transform target;          // 드론
    public Camera droneCamera;        // 드론 짐벌 카메라
    public bool droneView = false;

    public float distance = 9f;
    public float height = 4f;
    public float smooth = 4f;

    Camera _cam;
    float _defaultFov;

    void Start()
    {
        _cam = GetComponent<Camera>();
        _defaultFov = _cam.fieldOfView;
        if (target != null) SnapBehind();
    }

    void SnapBehind()
    {
        transform.position = target.position - target.forward * distance + Vector3.up * height;
        transform.LookAt(target.position + target.forward * 4f);
    }

    void LateUpdate()
    {
        if (target == null) return;
        var kb = Keyboard.current;
        if (kb != null && kb.vKey.wasPressedThisFrame) droneView = !droneView;

        if (droneView && droneCamera != null)
        {
            transform.SetPositionAndRotation(droneCamera.transform.position, droneCamera.transform.rotation);
            _cam.fieldOfView = droneCamera.fieldOfView;
            return;
        }

        _cam.fieldOfView = _defaultFov;
        Vector3 fwd = Vector3.ProjectOnPlane(target.forward, Vector3.up).normalized;
        Vector3 desired = target.position - fwd * distance + Vector3.up * height;
        float t = 1f - Mathf.Exp(-smooth * Time.deltaTime);
        transform.position = Vector3.Lerp(transform.position, desired, t);
        Quaternion look = Quaternion.LookRotation(target.position + fwd * 4f - transform.position);
        transform.rotation = Quaternion.Slerp(transform.rotation, look, t);
    }
}
