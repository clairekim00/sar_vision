// 화면 글씨: 흰 글씨 + 검은 그림자 (기본 GUI 글씨는 연회색이라 지도·밝은 하늘 위에서 안 보임, 2026-11-30)

using UnityEngine;

public static class Hud
{
    static GUIStyle _style;
    static readonly Color Shadow = new Color(0f, 0f, 0f, 0.85f);

    static GUIStyle White()
    {
        if (_style == null)
        {
            _style = new GUIStyle(GUI.skin.label);
            _style.normal.textColor = Color.white;
        }
        return _style;
    }

    public static void Label(Rect r, string text) => Label(r, text, White());

    public static void Label(Rect r, string text, GUIStyle style)
    {
        var old = style.normal.textColor;
        style.normal.textColor = Shadow;
        GUI.Label(new Rect(r.x + 1, r.y + 1, r.width, r.height), text, style);
        style.normal.textColor = Color.white;
        GUI.Label(r, text, style);
        style.normal.textColor = old;
    }
}
