param([string]$PythonW)
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
if (-not $PythonW) {
    $workspaceRoot = Split-Path -Parent (Split-Path -Parent $repoRoot)
    $PythonW = Join-Path $workspaceRoot 'tmp\bearpi-vision-cpu\.venv\Scripts\pythonw.exe'
}
$PythonW = (Resolve-Path -LiteralPath $PythonW).Path
$launcher = Join-Path $repoRoot 'tools\navigation_launcher.py'
$icon = Join-Path $repoRoot 'dashboard\navigation.ico'
if (-not (Test-Path -LiteralPath $launcher) -or -not (Test-Path -LiteralPath $icon)) {
    throw 'Navigation launcher or icon is missing.'
}
$shortcutPath = Join-Path ([Environment]::GetFolderPath('Desktop')) 'BearPi 导航台.lnk'
$shell = New-Object -ComObject WScript.Shell
$shortcut = $shell.CreateShortcut($shortcutPath)
if ((Test-Path -LiteralPath $shortcutPath) -and $shortcut.Arguments -ne ('"' + $launcher + '"')) {
    throw 'A different desktop shortcut already uses this name. It has not been replaced.'
}
$shortcut.TargetPath = $PythonW
$shortcut.Arguments = '"' + $launcher + '"'
$shortcut.WorkingDirectory = $repoRoot
$shortcut.IconLocation = $icon + ',0'
$shortcut.Description = '启动 BearPi 导航台：自动启动后端并打开独立窗口'
$shortcut.WindowStyle = 1
$shortcut.Save()
Write-Output $shortcutPath
