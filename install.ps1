<#
.SYNOPSIS
  Install the robot-infra v2 plugin/skills.
.EXAMPLE
  powershell -ExecutionPolicy Bypass -File install.ps1 -Target antigravity -DryRun
#>
param(
  [ValidateSet('antigravity', 'claude', 'codex', 'all')][string]$Target = 'antigravity',
  [switch]$DryRun
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$pluginSrc = Join-Path $root 'plugins\robot-infra'
if (-not (Test-Path (Join-Path $pluginSrc 'plugin.json'))) { throw "plugin not found: $pluginSrc" }
$home_ = [Environment]::GetFolderPath('UserProfile')

function Copy-Dir([string]$src, [string]$dst) {
  Write-Output "  $src -> $dst"
  if ($DryRun) { return }
  if (Test-Path $dst) { Remove-Item -Recurse -Force $dst }
  New-Item -ItemType Directory -Force -Path (Split-Path -Parent $dst) | Out-Null
  Copy-Item -Recurse -Force $src $dst
}
function Install-Skills([string]$skillsRoot) {
  $skills = @(
    'robot-infra-orchestrator',
    'blender-mcp-usd',
    'isaac-sim-scene-sim',
    'isaac-sim-autonomy-sdg',
    'ros2-isaac-bridge-ops',
    'robot-infra-troubleshooting'
  )
  foreach ($s in $skills) {
    Copy-Dir (Join-Path $pluginSrc "skills\$s") (Join-Path $skillsRoot $s)
  }
}

if ($DryRun) { Write-Output '[dry-run] nothing will be written' }
if ($Target -in 'antigravity', 'all') {
  Write-Output 'Antigravity plugin:'
  Copy-Dir $pluginSrc (Join-Path $home_ '.gemini\config\plugins\robot-infra')
  $legacyPlugin = Join-Path $home_ '.gemini\config\plugins\robot-infra-ros-isaac'
  if (Test-Path $legacyPlugin) {
    Write-Output "NOTE: Legacy plugin found at $legacyPlugin"
    Write-Output "      You may remove it to avoid duplicate/stale skill definitions:"
    Write-Output "      Remove-Item -Recurse -Force `"$legacyPlugin`""
  }
}
if ($Target -in 'claude', 'all') {
  Write-Output 'Claude Code skills:'
  Install-Skills (Join-Path $home_ '.claude\skills')
}
if ($Target -in 'codex', 'all') {
  Write-Output 'Codex skills:'
  Install-Skills (Join-Path $home_ '.codex\skills')
}
Write-Output 'done'
