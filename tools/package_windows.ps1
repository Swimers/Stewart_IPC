param(
    [Parameter(Mandatory)][string]$BuildDir,
    [Parameter(Mandatory)][string]$QtBin,
    [Parameter(Mandatory)][string]$CrtDir,
    [Parameter(Mandatory)][string]$OutputZip,
    [string]$QtLicenses
)
$ErrorActionPreference = 'Stop'
$BuildDir = (Resolve-Path -LiteralPath $BuildDir).Path
$QtBin = (Resolve-Path -LiteralPath $QtBin).Path
$CrtDir = (Resolve-Path -LiteralPath $CrtDir).Path
$OutputZip = [IO.Path]::GetFullPath($OutputZip)
if (Test-Path -LiteralPath $OutputZip) { throw "Archive already exists: $OutputZip" }
$packageName = [IO.Path]::GetFileNameWithoutExtension($OutputZip)
$staging = Join-Path $BuildDir ("package-" + [guid]::NewGuid().ToString("N"))
$package = Join-Path $staging $packageName
cmake --install $BuildDir --config Release --prefix $package
if ($LASTEXITCODE) { throw "CMake install failed" }
$exe = Join-Path $package 'RWCONTROL_QtHost.exe'
$env:PATH = "$QtBin;$env:PATH"
& (Join-Path $QtBin 'windeployqt.exe') --release --no-compiler-runtime $exe
if ($LASTEXITCODE) { throw "Qt deployment failed" }
$runtime = @(Get-ChildItem -LiteralPath $CrtDir -Filter '*.dll' -File)
if (!$runtime.Count) { throw "No MSVC runtime DLLs in $CrtDir" }
foreach ($dll in $runtime) { Copy-Item -LiteralPath $dll.FullName -Destination $package }
if ($QtLicenses) {
    $destination = New-Item -ItemType Directory -Path (Join-Path $package 'licenses')
    Get-ChildItem -LiteralPath $QtLicenses -File | Copy-Item -Destination $destination.FullName
}
Set-Content -LiteralPath (Join-Path $package 'qt.conf') -Encoding ascii -Value @('[Paths]', 'Prefix=.', 'Plugins=.')
[void][IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($OutputZip))
Compress-Archive -LiteralPath $package -DestinationPath $OutputZip -CompressionLevel Optimal
Get-FileHash -Algorithm SHA256 -LiteralPath $OutputZip
