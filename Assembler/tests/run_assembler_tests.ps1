<#
.SYNOPSIS
    Check gpu_assembler against the GNU RISC-V assembler.
.DESCRIPTION
    Builds the assembler with g++, then
      1. assembles rv32_subset.asm and compares every word with rv32_subset.mem,
         which riscv64-unknown-elf-as produced (make_golden.sh regenerates it)
      2. assembles scalar_subset.asm and compares it with the GNU words after the
         scalar transform: opcode bit 6 set, scalar stores use opcode 0x7B

    Run with:
        powershell -NoProfile -ExecutionPolicy Bypass -File Assembler\tests\run_assembler_tests.ps1
.PARAMETER GxxDir
    Directory containing g++.exe. Default C:\mingw64\bin.
#>
[CmdletBinding(PositionalBinding = $false)]
param([string]$GxxDir = 'C:\mingw64\bin')
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$src  = Join-Path (Split-Path $here -Parent) 'gpu_assembler.cpp'
$work = Join-Path $env:TEMP 'littlegpu_asm_test'
$exe  = Join-Path $work 'gpu_asm.exe'
New-Item -ItemType Directory -Force $work | Out-Null

if (-not (Test-Path (Join-Path $GxxDir 'g++.exe'))) { throw "g++.exe not found in $GxxDir (use -GxxDir)" }
$env:PATH = "$GxxDir;$env:PATH"
& g++ -std=c++17 -O1 -static $src -o $exe
if ($LASTEXITCODE -ne 0) { throw 'assembler build failed' }

function Read-Words([string]$path) {
    @(Get-Content $path | ForEach-Object { $_.Trim() } | Where-Object { $_ } | ForEach-Object { [Convert]::ToUInt32($_, 16) })
}

$fail = 0
function Compare-Words([string]$name, [uint32[]]$got, [uint32[]]$want, [string[]]$lines) {
    if ($got.Count -ne $want.Count) {
        Write-Host ("[FAIL] {0}: {1} words, expected {2}" -f $name, $got.Count, $want.Count) -ForegroundColor Red
        $script:fail++
        return
    }
    for ($i = 0; $i -lt $want.Count; $i++) {
        if ($got[$i] -ne $want[$i]) {
            Write-Host ("[FAIL] {0} word {1} ({2}): got {3:X8}, expected {4:X8}" -f $name, $i, $lines[$i], $got[$i], $want[$i]) -ForegroundColor Red
            $script:fail++
        }
    }
}

function Get-InstrLines([string]$path) {
    @(Get-Content $path | ForEach-Object { ($_ -replace '#.*$', '').Trim() } |
      Where-Object { $_ -and $_ -notmatch '^\.' -and $_ -notmatch ':$' })
}

# 1. vector subset against GNU
$out1 = Join-Path $work 'rv32_subset.mem'
& $exe (Join-Path $here 'rv32_subset.asm') $out1 | Out-Null
if ($LASTEXITCODE -ne 0) { throw 'rv32_subset.asm failed to assemble' }
$want = Read-Words (Join-Path $here 'rv32_subset.mem')
$vecLines = Get-InstrLines (Join-Path $here 'rv32_subset.asm')
Compare-Words 'rv32_subset' (Read-Words $out1) $want $vecLines
$vecOk = $fail

# 2. scalar subset, derived from the GNU words
$out2 = Join-Path $work 'scalar_subset.mem'
& $exe (Join-Path $here 'scalar_subset.asm') $out2 | Out-Null
if ($LASTEXITCODE -ne 0) { throw 'scalar_subset.asm failed to assemble' }
$scalLines = Get-InstrLines (Join-Path $here 'scalar_subset.asm')
$scalWant = @()
for ($i = 0; $i -lt $scalLines.Count; $i++) {
    $w = $want[$i]
    if (($w -band 0x7F) -eq 0x23) { $scalWant += [uint32](($w -band 0xFFFFFF80) -bor 0x7B) }
    else                          { $scalWant += [uint32]($w -bor 0x40) }
}
Compare-Words 'scalar_subset' (Read-Words $out2) $scalWant $scalLines

$total = $want.Count + $scalWant.Count
if ($fail -eq 0) { Write-Host "ALL ASSEMBLER TESTS PASSED ($total words)" -ForegroundColor Green; exit 0 }
Write-Host "$fail ASSEMBLER WORDS FAILED" -ForegroundColor Red
exit 1
