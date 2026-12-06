// Play 중에 쓰는 메뉴 (SarBridge의 menu 명령으로도 실행 가능)
using UnityEditor;
using UnityEngine;

public static class SarPlayMenu
{
    [MenuItem("SAR/Camera: Next Target (Tab)")]
    static void NextTarget()
    {
        var cam = Object.FindFirstObjectByType<FollowCamera>();
        if (cam != null) cam.CycleTarget();
    }
}
