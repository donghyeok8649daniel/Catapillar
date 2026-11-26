param(
    [string]$Pi = "richard1of2@richard1of2.local",
    [string]$Python = "python",
    [ValidateSet("ssh","rtp")][string]$Transport = "ssh"
)
$ErrorActionPreference = "Stop"
$wifi = (& ssh -o BatchMode=yes -o ConnectTimeout=5 $Pi 'ip -4 -o addr show wlan0') -join ' '
if ($LASTEXITCODE -ne 0 -or $wifi -notmatch 'inet ([0-9.]+)/') { throw "Pi wlan0 IPv4 lookup failed" }
$piWifi = $Matches[1]
$socket = New-Object Net.Sockets.UdpClient
try {
    $socket.Connect($piWifi, 5004)
    $localWifi = $socket.Client.LocalEndPoint.Address.ToString()
} finally { $socket.Close() }
# Only the verified SSH client can change the receiver. Use its Wi-Fi source.
$login = $Pi.Split('@')[0]
$knownHost = $Pi.Split('@')[-1]
$register = 'set -eu; umask 077; mkdir -p ~/.config/catapillar; f=$(mktemp ~/.config/catapillar/ip.XXXXXX); echo "${SSH_CONNECTION%% *}" > "$f"; mv "$f" ~/.config/catapillar/receiver-ip'
& ssh -o BatchMode=yes -o StrictHostKeyChecking=yes -o "HostKeyAlias=$knownHost" "$login@$piWifi" $register
if ($LASTEXITCODE -ne 0) { throw "Could not register this laptop on the hotspot" }
Write-Host "Open http://127.0.0.1:8765"
& $Python (Join-Path $PSScriptRoot "status_ui.py") --bind $localWifi --ssh $Pi --transport $Transport
exit $LASTEXITCODE
