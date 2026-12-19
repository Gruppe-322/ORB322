# copy_to_board.ps1 - copies everything the board needs for ORB + HDMI to ~/orb on the ZedBoard.
#
# Run from PowerShell on the PC (any folder):
#   powershell -ExecutionPolicy Bypass -File C:\Users\jeppe\AAU_Local\ORB322\copy_to_board.ps1
# Other board address:
#   powershell -ExecutionPolicy Bypass -File copy_to_board.ps1 -Board root@192.168.1.50
#
# What is copied (all into the same folder on the board):
#   orb_system.bit.bin          the ORB + HDMI bitstream. The newest of
#                                 hw\build\orb_fpga.runs\impl_1\orb_system_wrapper.bit.bin (your own build)
#                                 hw\export\orb_system_1080p.bit.bin (prebuilt 1080p)
#                               is used, or the one given with -Bitstream <file>
#   sw\orb_run\*                the ORB program (sources + Makefile), run make on the board
#   show_png, hdmi_init,        the programs that put a picture on the HDMI output
#   adv_input, hdmi_show.sh
# Not copied on purpose: hdmi_system_wrapper.bit.bin, hdmi_start.sh and
# hdmi_overlay.dtbo. They load the HDMI-only design, which removes the ORB part.

param(
    [string]$Board = "root@192.168.0.100",
    [string]$Dest  = "~/orb/",
    [string]$Bitstream = "",
    [switch]$Force
)

$root = Split-Path -Parent $MyInvocation.MyCommand.Path

# ---- Which bitstream ------------------------------------------------------
if ($Bitstream -eq "") {
    $candidates = @(
        "hw\build\orb_fpga.runs\impl_1\orb_system_wrapper.bit.bin",
        "hw\export\orb_system_1080p.bit.bin"
    ) | ForEach-Object { Join-Path $root $_ } | Where-Object { Test-Path $_ }
    if (-not $candidates) {
        Write-Host "No bitstream found, nothing copied. After Generate Bitstream, run in Vivado's Tcl Console:"
        Write-Host '  cd [get_property DIRECTORY [get_runs impl_1]]'
        Write-Host '  set f [open bit.bif w]; puts $f "all:\n{\n  orb_system_wrapper.bit\n}"; close $f'
        Write-Host '  exec bootgen -image bit.bif -arch zynq -process_bitstream bin -w'
        exit 1
    }
    $Bitstream = ($candidates | Get-Item | Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName
}
if (-not (Test-Path $Bitstream)) { Write-Host "Bitstream not found: $Bitstream"; exit 1 }
$bit = Get-Item $Bitstream

# The bitstream must be built from the current HDMI files (720p vs 1080p must
# match hdmi_show.sh). Stop if any of them changed after the bitstream was made.
$hw_files = @(
    "hw\hdmi\hdmi_out.tcl",
    "hw\hdmi\sources\video_stream_out.vhd",
    "hw\hdmi\sources\video_timing.vhd",
    "hw\hdmi\sources\rgb_to_ycbcr422.vhd",
    "hw\hdmi\constraints\hdmi.xdc"
) | ForEach-Object { Get-Item (Join-Path $root $_) }
$newer = $hw_files | Where-Object { $_.LastWriteTime -gt $bit.LastWriteTime }
if ($newer -and -not $Force) {
    Write-Host "The bitstream $($bit.FullName) ($($bit.LastWriteTime)) is older than:"
    $newer | ForEach-Object { Write-Host "  $($_.Name)  ($($_.LastWriteTime))" }
    Write-Host "Build it again (and run bootgen), or add -Force to copy it anyway."
    exit 1
}

# ---- The other files ------------------------------------------------------
$files = @(
    "sw\orb_run\Makefile",
    "sw\orb_run\main.cpp",
    "sw\orb_run\config.h",
    "sw\orb_run\templates.h", "sw\orb_run\templates.cpp",
    "sw\orb_run\fpga.h", "sw\orb_run\fpga.cpp",
    "sw\orb_run\keypoints.h", "sw\orb_run\keypoints.cpp",
    "sw\orb_run\landmarks.h", "sw\orb_run\landmarks.cpp",
    "sw\orb_run\draw.h", "sw\orb_run\draw.cpp",
    "sw\orb_run\vec3.h",
    "sw\orb_run\attitude.h", "sw\orb_run\attitude.cpp",
    "sw\orb_run\test_attitude.cpp",
    "sw\hdmi\prebuilt\show_png",
    "sw\hdmi\prebuilt\hdmi_init",
    "sw\hdmi\prebuilt\adv_input",
    "sw\hdmi\tools\hdmi_show.sh"
) | ForEach-Object { Join-Path $root $_ }

$missing = $files | Where-Object { -not (Test-Path $_) }
if ($missing) {
    Write-Host "Missing files, nothing copied:"
    $missing | ForEach-Object { Write-Host "  $_" }
    exit 1
}

# ---- Copy -----------------------------------------------------------------
# The bitstream always gets the same name on the board: orb_system.bit.bin
Write-Host "Copying to ${Board}:$Dest"
Write-Host "  $($bit.FullName)  ->  orb_system.bit.bin"
$files | ForEach-Object { Write-Host "  $(Split-Path -Leaf $_)" }

scp $bit.FullName "${Board}:${Dest}orb_system.bit.bin"
if ($LASTEXITCODE -ne 0) { Write-Host "scp failed (exit $LASTEXITCODE)"; exit $LASTEXITCODE }
scp @files "${Board}:$Dest"
if ($LASTEXITCODE -ne 0) { Write-Host "scp failed (exit $LASTEXITCODE)"; exit $LASTEXITCODE }

Write-Host ""
Write-Host "Done. On the board (ssh $Board), in ${Dest}:"
Write-Host "  1. make            (builds orb_run; 'make test' runs the attitude test)"
Write-Host "  2. sh hdmi_show.sh load orb_system.bit.bin   (stops the VDMA first; not fpgautil directly)"
Write-Host "  3. ./orb_run <picture> <lat> <lon> && sh hdmi_show.sh output.png"
