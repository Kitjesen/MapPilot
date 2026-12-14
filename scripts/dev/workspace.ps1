#requires -Version 7.0
[CmdletBinding()]
param(
    [string]$Source,
    [int]$Port = 5050
)

$ErrorActionPreference = 'Stop'
$root = git -C $PSScriptRoot rev-parse --show-toplevel
$head = git -C $root rev-parse --short HEAD
$branch = git -C $root branch --show-current
Write-Output "联调目录  $root"
Write-Output "当前提交  $branch @ $head"

$python = Join-Path $root '.venv/Scripts/python.exe'
if (Test-Path -LiteralPath $python) {
    $module = & $python -B -c 'import importlib.util; print(getattr(importlib.util.find_spec("lingtu"), "origin", None))'
    Write-Output "Python    $module"
}

$cli = Get-Command lingtu -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
if ($cli) { Write-Output "PATH 命令 $($cli.Source)" }

$owners = Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue |
    Select-Object -ExpandProperty OwningProcess -Unique
if (-not $owners) { Write-Output "本机端口  $Port 未监听" }
foreach ($owner in $owners) {
    $server = Get-CimInstance Win32_Process -Filter "ProcessId = $owner"
    Write-Output "本机端口  $Port / PID $owner"
    Write-Output "进程路径  $($server.ExecutablePath)"
    if ($server.CommandLine -match '(?:^|\s)--web-dist(?:\s+|=)(?:"([^"]+)"|(\S+))') {
        $web = $Matches[1] ?? $Matches[2]
        Write-Output "网页目录  $web"
        if ([IO.Path]::IsPathFullyQualified($web) -and
            [IO.Path]::GetFullPath($web).TrimEnd('\') -ne [IO.Path]::GetFullPath("$root/web/dist")) {
            Write-Output "目录不同  此端口正在提供另一份网页。"
        }
    }
}

if ($Source) {
    $selected = Join-Path $root $Source
    Write-Output ""
    Write-Output "文件对照  $Source"
    $trees = git -C $root -c core.quotepath=false worktree list --porcelain
    foreach ($line in $trees) {
        if ($line.StartsWith('worktree ')) { $folder = $line.Substring(9) }
        if ($line.StartsWith('HEAD ')) { $revision = $line.Substring(5, 8) }
        if (-not $line.StartsWith('branch refs/heads/')) { continue }
        $name = $line.Substring('branch refs/heads/'.Length)
        $file = Join-Path $folder $Source
        $present = Test-Path -LiteralPath $file -PathType Leaf
        $untracked = if ($present) { 'all' } else { 'no' }
        $change = git -C $folder --no-optional-locks --literal-pathspecs status --porcelain --untracked-files=$untracked -- $Source
        if (-not $present) {
            $result = '无此文件'
        } elseif (-not (Test-Path -LiteralPath $selected -PathType Leaf)) {
            $result = '仅对方有'
        } elseif ($folder -eq $root) {
            $result = '当前目录'
        } else {
            git -c core.autocrlf=false diff --no-index --quiet --ignore-cr-at-eol -- $selected $file
            $result = switch ($LASTEXITCODE) { 0 { '内容相同' } 1 { '内容不同' } default { '比较失败' } }
        }
        $state = if ($change) { '未提交' } else { '      ' }
        Write-Output "$result  $state  $name @ $revision  $folder"
    }
}
