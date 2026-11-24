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
    Transform _follow;

    /// <summary>Tab: 로봇 → 출동한 구급차들 → 로봇 순서로 따라갈 대상 변경.</summary>
    void CycleTarget()
    {
        var list = new System.Collections.Generic.List<Transform> { target };
        foreach (var v in FindObjectsByType<RescueVehicle>(FindObjectsSortMode.None)) list.Add(v.transform);
        int i = list.IndexOf(_follow);
        _follow = list[(i + 1) % list.Count];
    }

    void OnGUI()
    {
        if (_follow != null && _follow != target)
            GUI.Label(new Rect(Screen.width / 2f - 150, 10, 300, 22), $"[Tab] 구조대 시점: {_follow.name}");
    }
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
        if (kb != null && kb.tabKey.wasPressedThisFrame) CycleTarget();
        if (_follow == null) _follow = target;
        var tgt = _follow;

        if (povView && povCamera != null && tgt == target)
        {
            transform.SetPositionAndRotation(povCamera.transform.position, povCamera.transform.rotation);
            _cam.fieldOfView = povCamera.fieldOfView;
            return;
        }

        _cam.fieldOfView = _defaultFov;
        bool big = tgt != target;                       // 구급차는 더 멀리서
        Vector3 fwd = Vector3.ProjectOnPlane(tgt.forward, Vector3.up).normalized;
        Vector3 desired = tgt.position - fwd * (big ? distance * 2.4f : distance) + Vector3.up * (big ? height * 2.5f : height);
        float t = 1f - Mathf.Exp(-smooth * Time.deltaTime);
        transform.position = Vector3.Lerp(transform.position, desired, t);
        Quaternion look = Quaternion.LookRotation(tgt.position + fwd * 3f + Vector3.up * (big ? 1.5f : 0.6f) - transform.position);
        transform.rotation = Quaternion.Slerp(transform.rotation, look, t);
    }
}
