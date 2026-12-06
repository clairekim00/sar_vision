// Play를 누르면 WSL의 Python 탐지 파이프라인(python main.py)을 자동으로 시작하고, Play를 끝내면 종료한다.
//
// - 이미 포트 5005를 쓰는 파이프라인이 떠 있으면(터미널에서 직접 실행한 경우 등) 새로 띄우지 않는다.
// - 출력은 WSL ~/sar_vision/logs/pipeline_unity.log 에 쌓인다.
// - 끄려면 메뉴 SAR > Auto-start Python on Play 체크를 해제한다.
// - WSL 경로/배포판이 다르면 아래 PROJECT_DIR(WSL 경로)을 고친다.

using System;
using System.Diagnostics;
using UnityEditor;
using Debug = UnityEngine.Debug;

[InitializeOnLoad]
public static class SarPythonLauncher
{
    const string MenuPath = "SAR/Auto-start Python on Play";
    const string PrefKey = "SarPythonLauncher.Enabled";
    const string PROJECT_DIR = "~/sar_vision";          // WSL 안의 저장소 경로
    const string PID_FILE = "/tmp/sar_pipeline_unity.pid";
    const int PORT = 5005;

    static Process _proc;

    static bool Enabled
    {
        get => EditorPrefs.GetBool(PrefKey, true);
        set => EditorPrefs.SetBool(PrefKey, value);
    }

    static SarPythonLauncher()
    {
        EditorApplication.playModeStateChanged -= OnPlayMode;
        EditorApplication.playModeStateChanged += OnPlayMode;
    }

    [MenuItem(MenuPath)]
    static void Toggle() => Enabled = !Enabled;

    [MenuItem(MenuPath, true)]
    static bool ToggleValidate()
    {
        Menu.SetChecked(MenuPath, Enabled);
        return true;
    }

    static void OnPlayMode(PlayModeStateChange state)
    {
        if (!Enabled) return;
        if (state == PlayModeStateChange.EnteredPlayMode) Start();
        else if (state == PlayModeStateChange.ExitingPlayMode) Stop();
    }

    // WSL에서 bash 명령 한 줄을 실행하는 프로세스 설정
    static ProcessStartInfo Wsl(string bashCommand)
    {
        var psi = new ProcessStartInfo("wsl.exe")
        {
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
        };
        psi.ArgumentList.Add("-e");
        psi.ArgumentList.Add("bash");
        psi.ArgumentList.Add("-lc");
        psi.ArgumentList.Add(bashCommand);
        return psi;
    }

    static void Start()
    {
        try
        {
            // 이미 5005 포트를 듣고 있는 파이프라인이 있으면 건너뜀
            using (var check = Process.Start(Wsl($"ss -ltn | grep -q ':{PORT} '")))
            {
                check.WaitForExit(10000);
                if (check.ExitCode == 0)
                {
                    Debug.Log($"[SAR] 포트 {PORT}에 파이프라인이 이미 실행 중 — 자동 시작 건너뜀");
                    return;
                }
            }

            // wsl.exe 프로세스를 Play 동안 계속 살려 둔다 (끝나면 WSL이 파이썬을 같이 정리하지 않도록).
            _proc = Process.Start(Wsl(
                $"cd {PROJECT_DIR} && echo $$ > {PID_FILE} && exec .venv/bin/python -u main.py >> logs/pipeline_unity.log 2>&1"));
            Debug.Log($"[SAR] Python 파이프라인 시작 (WSL {PROJECT_DIR}, 로그 logs/pipeline_unity.log)");
        }
        catch (Exception e)
        {
            Debug.LogWarning("[SAR] Python 자동 시작 실패 (터미널에서 python main.py 를 직접 실행하세요): " + e.Message);
        }
    }

    static void Stop()
    {
        if (_proc == null) return;               // 우리가 띄운 것만 종료
        try
        {
            // SIGINT = Ctrl+C: 파이프라인이 요약/녹화를 저장하며 정상 종료
            using (var kill = Process.Start(Wsl($"kill -INT $(cat {PID_FILE}) 2>/dev/null; rm -f {PID_FILE}")))
                kill.WaitForExit(5000);
            if (!_proc.WaitForExit(8000)) _proc.Kill();
            Debug.Log("[SAR] Python 파이프라인 종료");
        }
        catch (Exception e)
        {
            Debug.LogWarning("[SAR] Python 종료 중 오류: " + e.Message);
        }
        finally
        {
            _proc = null;
        }
    }
}
