# usage: keys.ps1 <pid> <keys>   Unity 창이 맨 앞일 때만 키를 보냄
param([int]$TargetPid, [string]$Keys)
Add-Type -AssemblyName Microsoft.VisualBasic, System.Windows.Forms
Add-Type -Name W -Namespace U -MemberDefinition @'
[DllImport("user32.dll")] public static extern System.IntPtr GetForegroundWindow();
[DllImport("user32.dll")] public static extern int GetWindowThreadProcessId(System.IntPtr h, out int p);
'@
[Microsoft.VisualBasic.Interaction]::AppActivate($TargetPid)
Start-Sleep -Milliseconds 700
$fp = 0; [void][U.W]::GetWindowThreadProcessId([U.W]::GetForegroundWindow(), [ref]$fp)
if ($fp -eq $TargetPid) { [System.Windows.Forms.SendKeys]::SendWait($Keys); "sent $Keys" } else { "skip: front pid $fp" }
