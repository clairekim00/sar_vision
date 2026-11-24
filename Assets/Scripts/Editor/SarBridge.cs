// WSL(Python/Claude)에서 Unity 에디터를 원격으로 조작하기 위한 파일 브리지.
//
// 프로젝트 폴더의 SARBridge/cmd.txt 에 명령을 한 줄씩 쓰면 0.5초 안에 실행하고 파일을 지운다.
//   refresh            AssetDatabase.Refresh (새 스크립트 컴파일)
//   menu <메뉴 경로>    예) menu SAR/Build World
//   play / stop        Play 모드 시작 / 종료
//   open <씬 경로>      예) open Assets/Scenes/SARWorld.unity
//   save               열린 씬 저장
//   screenshot <파일>   Play 중 Game 뷰 캡처 → SARBridge/<파일>
// 결과:  SARBridge/bridge.log   (명령 실행 기록)
//        SARBridge/console.log  (Unity 콘솔 로그, 컴파일 에러 포함)
//        SARBridge/state.txt    (현재 상태: compiling / playing / idle)

using System;
using System.IO;
using UnityEditor;
using UnityEditor.Compilation;
using UnityEditor.SceneManagement;
using UnityEngine;

[InitializeOnLoad]
public static class SarBridge
{
    static readonly string Dir = Path.Combine(Directory.GetParent(Application.dataPath).FullName, "SARBridge");
    static readonly object FileLock = new object();
    static double _next;
    static string _lastState;

    static SarBridge()
    {
        Directory.CreateDirectory(Dir);
        EditorApplication.update += Poll;
        Application.logMessageReceivedThreaded -= OnLog;
        Application.logMessageReceivedThreaded += OnLog;
        CompilationPipeline.assemblyCompilationFinished -= OnCompiled;
        CompilationPipeline.assemblyCompilationFinished += OnCompiled;
        Log("bridge", "loaded");
    }

    static void Poll()
    {
        WriteState();
        if (EditorApplication.timeSinceStartup < _next) return;
        _next = EditorApplication.timeSinceStartup + 0.5;

        string cmdFile = Path.Combine(Dir, "cmd.txt");
        if (!File.Exists(cmdFile)) return;

        string[] lines;
        try
        {
            lines = File.ReadAllLines(cmdFile);
            File.Delete(cmdFile);
        }
        catch (IOException) { return; } // 아직 쓰는 중

        foreach (var raw in lines)
        {
            var line = raw.Trim();
            if (line.Length == 0) continue;
            try { Exec(line); }
            catch (Exception e) { Log("error", $"{line} -> {e.GetType().Name}: {e.Message}"); }
        }
    }

    static void Exec(string line)
    {
        int sp = line.IndexOf(' ');
        string cmd = sp < 0 ? line : line.Substring(0, sp);
        string arg = sp < 0 ? "" : line.Substring(sp + 1).Trim();

        switch (cmd)
        {
            case "refresh":
                AssetDatabase.Refresh();
                Log("ok", "refresh");
                break;
            case "menu":
                bool ok = EditorApplication.ExecuteMenuItem(arg);
                Log(ok ? "ok" : "error", $"menu {arg}" + (ok ? "" : " (메뉴 없음)"));
                break;
            case "play":
                EditorApplication.isPlaying = true;
                Log("ok", "play");
                break;
            case "stop":
                EditorApplication.isPlaying = false;
                Log("ok", "stop");
                break;
            case "open":
                EditorSceneManager.OpenScene(arg);
                Log("ok", $"open {arg}");
                break;
            case "screenshot":   // Play 중 Game 뷰(HUD 포함)를 저장. 인자: 파일 이름
                string shot = Path.Combine(Dir, string.IsNullOrEmpty(arg) ? "screenshot.png" : arg);
                ScreenCapture.CaptureScreenshot(shot);
                Log("ok", $"screenshot {shot}");
                break;
            case "save":
                EditorSceneManager.SaveOpenScenes();
                Log("ok", "save");
                break;
            default:
                Log("error", $"알 수 없는 명령: {line}");
                break;
        }
    }

    static void WriteState()
    {
        string state = EditorApplication.isCompiling ? "compiling"
                     : EditorApplication.isPlaying ? "playing"
                     : "idle";
        if (state == _lastState) return;
        _lastState = state;
        try { File.WriteAllText(Path.Combine(Dir, "state.txt"), $"{state} {DateTime.Now:HH:mm:ss}\n"); }
        catch (IOException) { }
    }

    static void OnCompiled(string assembly, CompilerMessage[] messages)
    {
        foreach (var m in messages)
            if (m.type == CompilerMessageType.Error)
                Append("console.log", $"{DateTime.Now:HH:mm:ss} [CompileError] {m.file}({m.line}): {m.message}");
    }

    static void OnLog(string message, string stack, LogType type)
    {
        string line = $"{DateTime.Now:HH:mm:ss} [{type}] {message}";
        if (type == LogType.Error || type == LogType.Exception || type == LogType.Assert)
        {
            var first = stack.Split('\n');
            for (int i = 0; i < Math.Min(3, first.Length); i++)
                if (first[i].Trim().Length > 0) line += "\n    " + first[i].Trim();
        }
        Append("console.log", line);
    }

    static void Log(string kind, string msg) => Append("bridge.log", $"{DateTime.Now:HH:mm:ss} [{kind}] {msg}");

    static void Append(string file, string line)
    {
        lock (FileLock)
        {
            try { File.AppendAllText(Path.Combine(Dir, file), line + "\n"); }
            catch (IOException) { }
        }
    }
}
