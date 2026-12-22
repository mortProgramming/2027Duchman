# Waits for the simulator, then presses Ctrl+Shift+K (Connect to Simulator) in AdvantageScope.
# Does nothing if AdvantageScope is already connected or can't be brought to the front.
Add-Type @'
using System;
using System.Runtime.InteropServices;
public static class Win {
  [DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
  [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
  [DllImport("user32.dll")] public static extern void keybd_event(byte k, byte s, uint f, IntPtr e);
  [DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, out uint id);
}
'@
$shell = New-Object -ComObject WScript.Shell
for ($i = 0; $i -lt 60; $i++) {
  $sim = Get-NetTCPConnection -LocalPort 5810 -State Listen -ErrorAction SilentlyContinue
  $scope = Get-Process | Where-Object { $_.ProcessName -like 'AdvantageScope*' -and $_.MainWindowTitle } | Select-Object -First 1
  if ($sim -and $scope) {
    if ($scope.MainWindowTitle -ne 'AdvantageScope') { Write-Output "Already connected: $($scope.MainWindowTitle)"; exit 0 }
    # Windows only lets a program change the front window right after a key press, so tap Alt.
    [Win]::keybd_event(0x12, 0, 0, [IntPtr]::Zero)
    [void][Win]::SetForegroundWindow($scope.MainWindowHandle)
    [Win]::keybd_event(0x12, 0, 2, [IntPtr]::Zero)
    Start-Sleep -Milliseconds 700
    $front = [uint32]0
    [void][Win]::GetWindowThreadProcessId([Win]::GetForegroundWindow(), [ref]$front)
    if ($front -eq $scope.Id) {
      $shell.SendKeys('^+k')
      Start-Sleep -Seconds 2
      $scope.Refresh()
      if ($scope.MainWindowTitle -ne 'AdvantageScope') { Write-Output "Connected: $($scope.MainWindowTitle)"; exit 0 }
    }
  }
  Start-Sleep -Seconds 1
}
Write-Output 'Could not connect. Click AdvantageScope and press Ctrl+Shift+K.'
exit 1
