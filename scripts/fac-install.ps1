# Install an application image on a F.A.C. V2 through its USB CDC bootloader, the same way the
# FAC Tool does it: ERASE, WRITE, VERIFY (which writes the "app valid" record), BOOT.
#
#   powershell -ExecutionPolicy Bypass -File scripts\fac-install.ps1 [-Image build\Release\FAC_Firmware_V2.bin]
#
# The board can be running the application (it is asked to enter the bootloader with USB command 8)
# or already sit in the bootloader. Only the application region is written: the bootloader at
# 0x08000000 is never touched, the image is the raw .bin linked at 0x08004000.
# Windows PowerShell 5.1 compatible, nothing to install. Protocol: FAC-V2-Bootloader, fac_bl_proto.h.
param(
	[string]$Image = "build\Release\FAC_Firmware_V2.bin",
	[int]$WaitSeconds = 15
)

$ErrorActionPreference = "Stop"

Add-Type -TypeDefinition @"
using System;
using System.IO.Ports;
using System.Threading;

public static class FacBl {
	static uint[] table;
	static FacBl() {
		table = new uint[256];
		for (uint i = 0; i < 256; i++) {
			uint c = i;
			for (int k = 0; k < 8; k++) c = (c & 1) != 0 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
			table[i] = c;
		}
	}
	// zlib CRC-32, the one the bootloader computes (fac_bl_crc.c)
	public static uint Crc32(byte[] data, int offset, int count) {
		uint c = 0xFFFFFFFFu;
		for (int i = offset; i < offset + count; i++) c = table[(c ^ data[i]) & 0xFF] ^ (c >> 8);
		return c ^ 0xFFFFFFFFu;
	}
	static byte seq = 0;
	// one request frame, one reply frame: SOF 0xA5, cmd, seq, len (u16 LE), payload, CRC-32 LE of cmd..payload
	public static byte[] Ask(SerialPort port, byte cmd, byte[] payload, int timeoutMs) {
		if (payload == null) payload = new byte[0];
		byte s = seq++;
		byte[] f = new byte[9 + payload.Length];
		f[0] = 0xA5; f[1] = cmd; f[2] = s;
		f[3] = (byte) (payload.Length & 0xFF); f[4] = (byte) (payload.Length >> 8);
		Array.Copy(payload, 0, f, 5, payload.Length);
		uint crc = Crc32(f, 1, 4 + payload.Length);
		for (int i = 0; i < 4; i++) f[5 + payload.Length + i] = (byte) (crc >> (8 * i));
		port.DiscardInBuffer();
		port.Write(f, 0, f.Length);	// one write: a gap inside a frame makes the bootloader drop it

		byte[] buf = new byte[2048];
		int n = 0;
		DateTime end = DateTime.Now.AddMilliseconds(timeoutMs);
		while (DateTime.Now < end) {
			int avail = port.BytesToRead;
			if (avail > 0) n += port.Read(buf, n, Math.Min(avail, buf.Length - n));
			else Thread.Sleep(2);
			int start = Array.IndexOf(buf, (byte) 0xA5, 0, n);
			if (start < 0 || n - start < 5) continue;
			int len = buf[start + 3] | (buf[start + 4] << 8);
			if (n - start < 9 + len) continue;
			uint got = (uint) (buf[start + 5 + len] | (buf[start + 6 + len] << 8) | (buf[start + 7 + len] << 16) | (buf[start + 8 + len] << 24));
			if (got != Crc32(buf, start + 1, 4 + len)) throw new Exception("reply with a bad CRC");
			byte rcmd = buf[start + 1];
			if (rcmd == 0xFF) throw new Exception(String.Format("NAK, status 0x{0:X2}", buf[start + 5]));
			if (rcmd != (byte) (cmd | 0x80) || buf[start + 2] != s) throw new Exception("reply to another request");
			byte[] p = new byte[len];
			Array.Copy(buf, start + 5, p, 0, len);
			return p;
		}
		throw new Exception(String.Format("no reply to command 0x{0:X2}", cmd));
	}
	public static byte[] U32(uint v) { return new byte[] { (byte) v, (byte) (v >> 8), (byte) (v >> 16), (byte) (v >> 24) }; }
	public static uint GetU32(byte[] b, int o) { return (uint) (b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24)); }
}
"@

# The application and the bootloader share VID/PID and serial, so they share the COM port too:
# the USB product string is what tells them apart
function Find-Fac {
	foreach ($d in (Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | Where-Object { $_.InstanceId -like "USB\VID_0483&PID_5740*" })) {
		$desc = (Get-PnpDeviceProperty -InstanceId $d.InstanceId -KeyName DEVPKEY_Device_BusReportedDeviceDesc).Data
		if ($d.FriendlyName -match "\((COM\d+)\)") { return @{ Port = $Matches[1]; Desc = $desc } }
	}
	return $null
}
function Wait-Fac([string]$desc, [int]$seconds) {
	$end = (Get-Date).AddSeconds($seconds)
	while ((Get-Date) -lt $end) {
		$f = Find-Fac
		if ($f -and $f.Desc -eq $desc) { Start-Sleep -Milliseconds 500; return $f }	# let the port settle
		Start-Sleep -Milliseconds 200
	}
	return $null
}
function Open-Port([string]$name) {
	$p = New-Object System.IO.Ports.SerialPort $name, 115200
	$p.ReadTimeout = 200; $p.WriteTimeout = 2000; $p.DtrEnable = $true
	$p.Open()
	return $p
}

$imagePath = (Resolve-Path $Image).Path
$raw = [System.IO.File]::ReadAllBytes($imagePath)
$size = [int]([Math]::Ceiling($raw.Length / 4) * 4)		# the bootloader writes whole words
$img = New-Object byte[] $size
for ($i = 0; $i -lt $size; $i++) { $img[$i] = 0xFF }
[Array]::Copy($raw, $img, $raw.Length)
$crc = [FacBl]::Crc32($img, 0, $size)
Write-Host ("Image  {0}  {1} bytes  CRC {2:X8}" -f $imagePath, $size, $crc)

$fac = Find-Fac
if (-not $fac) { throw "no F.A.C. found on USB (VID 0483 PID 5740): is the USB cable connected?" }
if ($fac.Desc -ne "FAC_V2 Bootloader") {
	Write-Host ("Application on {0}: asking it to enter the bootloader" -f $fac.Port)
	$p = Open-Port $fac.Port
	try {
		# the application answers only once its main loop runs, ~1.5 s after the USB appears (and a
		# command sent before that is lost): wait for a PING ack (73) before asking for the bootloader
		$alive = $false
		$end = (Get-Date).AddSeconds(8)
		while (-not $alive -and (Get-Date) -lt $end) {
			$p.DiscardInBuffer(); $p.Write([byte[]](3, 0, 0, 0), 0, 4); Start-Sleep -Milliseconds 300
			while ($p.BytesToRead -gt 0) { if ($p.ReadByte() -eq 73) { $alive = $true } }
		}
		if (-not $alive) { throw "the application does not answer on USB (is the FAC Tool connected to it?)" }
		$p.Write([byte[]](8, 1, 0x42, 0x4C), 0, 4)	# the ack is usually lost: the port vanishes at once
	} finally { $p.Close() }
	$fac = Wait-Fac "FAC_V2 Bootloader" $WaitSeconds
	if (-not $fac) { throw "the board did not come back as FAC_V2 Bootloader" }
}
Write-Host ("Bootloader on {0}" -f $fac.Port)

$p = Open-Port $fac.Port
try {
	$info = [FacBl]::Ask($p, 0x01, $null, 1000)
	$appBase = [FacBl]::GetU32($info, 5); $appMax = [FacBl]::GetU32($info, 9)
	Write-Host ("INFO   protocol {0}, bootloader {1}, app base 0x{2:X8}, max {3} bytes, stay reason {4}" -f $info[1], ($info[3] + 256 * $info[4]), $appBase, $appMax, $info[17])
	if ($appBase -ne 0x08004000) { throw ("unexpected application base 0x{0:X8}" -f $appBase) }
	if ($size -gt $appMax) { throw "image larger than the application region" }

	$pages = [Math]::Ceiling($size / 2048)
	$r = [FacBl]::Ask($p, 0x02, [FacBl]::U32([uint32]$size), 2000 + 100 * $pages)
	if ($r[0] -ne 0) { throw ("ERASE status 0x{0:X2}" -f $r[0]) }
	Write-Host ("ERASE  {0} pages" -f $pages)

	for ($off = 0; $off -lt $size; $off += 1024) {
		$chunk = [Math]::Min(1024, $size - $off)
		$pl = New-Object byte[] (4 + $chunk)
		[Array]::Copy([FacBl]::U32([uint32]$off), 0, $pl, 0, 4)
		[Array]::Copy($img, $off, $pl, 4, $chunk)
		$r = [FacBl]::Ask($p, 0x03, $pl, 1000)
		if ($r[0] -ne 0) { throw ("WRITE at {0} status 0x{1:X2}" -f $off, $r[0]) }
		Write-Progress -Activity "Writing" -PercentComplete ([int](100 * ($off + $chunk) / $size))
	}
	Write-Progress -Activity "Writing" -Completed
	Write-Host ("WRITE  {0} bytes" -f $size)

	$r = [FacBl]::Ask($p, 0x04, ([FacBl]::U32([uint32]$size) + [FacBl]::U32($crc)), 3000)
	$boardCrc = [FacBl]::GetU32($r, 1)
	if ($r[0] -ne 0) { throw ("VERIFY status 0x{0:X2}, board CRC {1:X8}, expected {2:X8}" -f $r[0], $boardCrc, $crc) }
	Write-Host ("VERIFY CRC {0:X8} ok, app valid record written" -f $boardCrc)

	$r = [FacBl]::Ask($p, 0x05, $null, 1000)
	if ($r[0] -ne 0) { throw ("BOOT status 0x{0:X2}" -f $r[0]) }
	Write-Host "BOOT   ok"
} finally { $p.Close() }

$fac = Wait-Fac "FAC_V2" $WaitSeconds
if (-not $fac) { Write-Warning "the application did not show up on USB"; exit 1 }
Start-Sleep -Milliseconds 1500	# the application answers once its main loop runs
$p = Open-Port $fac.Port
try {
	$version = -1
	for ($i = 0; $i -lt 20 -and $version -lt 0; $i++) {
		$p.DiscardInBuffer(); $p.Write([byte[]](0, 62, 0, 0), 0, 4); Start-Sleep -Milliseconds 300
		if ($p.BytesToRead -ge 4) { $b = New-Object byte[] 4; [void]$p.Read($b, 0, 4); if ($b[1] -eq 62) { $version = [int]$b[2] * 256 + $b[3] } }
	}
} finally { $p.Close() }
if ($version -lt 0) { Write-Warning ("application on {0}, but it did not answer the version request" -f $fac.Port); exit 1 }
Write-Host ("Application on {0}, firmware {1}.{2}.{3}" -f $fac.Port, [Math]::Floor($version / 10000), [Math]::Floor(($version % 10000) / 100), ($version % 100))
