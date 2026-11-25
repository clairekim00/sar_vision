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
    public void CycleTarget()
    {
        var list = new System.Collections.Generic.List<Transform> { target };
        foreach (var v in FindObjectsByType<RescueVehicle>(FindObjectsSortMode.None)) list.Add(v.transform);
        int i = list.IndexOf(_follow);
        _follow = list[(i + 1) % list.Count];
    }

    void OnGUI()
    {
        if (_follow != null && _follow != target)
        {
            var v = _follow.GetComponent<RescueVehicle>();
            GUI.Label(new Rect(Screen.width / 2f - 200, 10, 400, 22), $"[Tab] 구조대 시점: {_follow.name} — {(v != null ? v.StatusText : "")}");
        }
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
        // 구급차를 따라갈 때: 구조대원이 걸어 다니는 동안은 대열을, 아니면 구급차를 (더 멀리서) 본다
        var veh = tgt != target ? tgt.GetComponent<RescueVehicle>() : null;
        if (veh != null) tgt = veh.ViewTarget;
        bool big = veh != null && tgt == veh.transform;
        bool crew = veh != null && !big;
        Vector3 fwd = Vector3.ProjectOnPlane(tgt.forward, Vector3.up).normalized;
        float back = big ? distance * 2.4f : crew ? distance * 1.3f : distance;
        float up = big ? height * 2.5f : crew ? height * 1.8f : height;
        if (crew) fwd = Quaternion.Euler(0, 35f, 0) * fwd;          // 대열을 비스듬히 옆에서
        Vector3 desired = tgt.position - fwd * back + Vector3.up * up;
        if (crew)
        {
            // 건물 안에서는 천장·벽에 카메라가 묻히지 않게: 대상에서 카메라 쪽으로 구를 쏴서 막히면 그 앞에 둔다
            Vector3 eye = tgt.position + Vector3.up * 1.4f;
            Vector3 d = desired - eye;
            if (Physics.SphereCast(eye, 0.3f, d.normalized, out var hit, d.magnitude, ~(1 << SurvivorTracker.VictimLayer), QueryTriggerInteraction.Ignore))
                desired = eye + d.normalized * Mathf.Max(hit.distance - 0.2f, 0.8f);
        }
        float t = 1f - Mathf.Exp(-smooth * Time.deltaTime);
        transform.position = Vector3.Lerp(transform.position, desired, t);
        Quaternion look = Quaternion.LookRotation(tgt.position + fwd * (crew ? 0.5f : 3f) + Vector3.up * (big ? 1.5f : crew ? 0.8f : 0.6f) - transform.position);
        transform.rotation = Quaternion.Slerp(transform.rotation, look, t);
    }
}
