# Persistent Pi hotspot startup

The earlier `DTR-Drone-Bench` profile was stored in `/run` with autoconnect
disabled. Reboot removed it. A persistent profile belongs in
`/etc/NetworkManager/system-connections/`, owned by root with mode `0600`.
Keep the same SSID/password, WPA2/CCMP, `pmf=1`, AP mode, and shared IPv4
`192.168.50.1/24`. Set `autoconnect=true` and a higher autoconnect priority than
the Pi's station profiles. Never print or commit the profile's PSK.

Install `pi_hotspot_boot.py` and its existing `pi_ap_compat.py` dependency in
`/usr/local/libexec/dtr-hotspot/`. That directory and both files must be owned by
root and not writable by other users. Do not point a root service at scripts in
the user's checkout or home directory. The service invokes Python with `-B -E -s`
to avoid bytecode writes, environment path overrides, and user site packages.

Replace the UUID placeholder in
[`dtr-hotspot-boot.service.example`](../network/service/dtr-hotspot-boot.service.example)
with the persistent profile's canonical UUID and install the unit as
`/etc/systemd/system/dtr-hotspot-boot.service`. Load the exact profile with
`nmcli connection load /etc/NetworkManager/system-connections/PROFILE.nmconnection`,
then reload systemd and enable/start only `dtr-hotspot-boot.service`.
Preserve unrelated profiles and USB management; do not delete profiles by an
ambiguous display name.

The boot helper activates that exact UUID on `wlan0`, then validates the unique
current `DTR-Drone-Bench` AP. It leaves plain WPA-PSK unchanged. If NetworkManager
adds WPA-PSK-SHA256, it invokes the existing guarded compatibility rebuild once.
That helper discovers the current network ID, validates WPA2/CCMP with PMF
disabled, and checks identity before every change. It never assumes network 0.
Activation failure is fatal and sanitized; inspection retries are bounded. The
entire operation has an 80-second deadline inside the unit's 90-second timeout,
with 20 seconds reserved for guarded rollback after a failed compatibility update.
Rollback failure never becomes success.

The unit retries failed startup after five seconds. A successful boot bringup
remains active without a dispatcher callback or recursive link-flap trigger.
If NetworkManager or the profile is manually restarted later, explicitly restart
this unit to reapply compatibility. It does not monitor or repair every runtime
radio failure.

Verify after a real reboot: the profile remains under `/etc`, this unit succeeds,
the SSID is visible, a client receives DHCP, and authenticated bench traffic
passes. Configuration and mocked tests alone do not prove those outcomes.
The camera lab (`dtr-camera-lab.service`) and the command bridge
(`dtr-pi-link.service`) are separate units. This hotspot unit does not arm
motors or open the I2C bus.

References: [NetworkManager keyfiles](https://networkmanager.dev/docs/api/latest/nm-settings-keyfile.html),
[wireless security properties](https://networkmanager.dev/docs/api/latest/settings-802-11-wireless-security.html),
and [systemd service behavior](https://manpages.debian.org/trixie/systemd/systemd.service.5.en.html).
