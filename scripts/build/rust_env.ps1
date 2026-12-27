# Shared Windows Rust fast-linker (lld-link) and sccache setup.
# Dot-source this file from build/test entrypoints so every Cargo invocation
# shares identical linker/wrapper settings and avoids target cache busts.
param(
    [switch]$PrintEnv
)

if ($env:LINGTU_FAST_LINKER -ne "0" -and [string]::IsNullOrWhiteSpace($env:CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_LINKER)) {
    $LldLink = Get-Command "lld-link.exe" -ErrorAction SilentlyContinue
    if ($LldLink) {
        $env:CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_LINKER = "lld-link.exe"
    }
}

if ($env:LINGTU_USE_SCCACHE -ne "0" -and [string]::IsNullOrWhiteSpace($env:RUSTC_WRAPPER)) {
    $Sccache = Get-Command "sccache.exe" -ErrorAction SilentlyContinue
    if ($Sccache) {
        $env:RUSTC_WRAPPER = "sccache"
    }
}

if ($PrintEnv) {
    Write-Output "CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_LINKER=$($env:CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_LINKER)"
    Write-Output "RUSTC_WRAPPER=$($env:RUSTC_WRAPPER)"
}
