# AX50 USB host and HiLink modem

The device tree already enables the board USB host. Select the DWC3/xHCI
stack and CDC Ethernet/modeswitch packages so a normal image can use it.
Do not install the old vendor/Nexelia custom modeswitch executable.

Hardware evidence from the combined Linux 6.12.112 test image on AX50 v1 EU:
Huawei E3372 enumerates as 12d1:1f01, switches with the standard usb-modeswitch
package to 12d1:14dc, binds cdc_ether, obtains DHCP and exposes its HiLink UI.
The initial test reported no SIM (SimState 255); see the later LTE validation below.
The USB package selections were tested together with other changes; this
standalone device-default change has not independently been flashed.

Use LuCI to add a DHCP interface for the actual modem netdev and assign it to
the WAN firewall zone. Pick an explicit metric if retaining another uplink.
Do not hardcode eth1, a modem IP, APN, PIN or firewall changes in board defaults.

Optional packages for other modem personalities: kmod-usb-net-huawei-cdc-ncm,
kmod-usb-net-qmi-wwan, kmod-usb-serial-option, uqmi, luci-proto-qmi,
comgt-ncm and luci-proto-ncm. These were compiled but NCM/QMI/serial modem
operation was not hardware validated on this HiLink unit.

Retest cold boot and hotplug, VID/PID transition, driver binding, DHCP and modem
UI, then registration/APN and HTTPS with an active SIM. Mass storage and USB3
throughput require separate devices/tests.

## 4 December: real cellular data verified

With an active SIM, the same E3372 now reports SimState257 and a connected
mobile session. Wired laptop HTTPS traversed the modem, independently of the
Wi-Fi uplink: 8 MiB download and 4 MiB upload returned HTTP200. Temporary
host routes selected the modem gateway; the NAT reply tuple and modem-netdev
byte counters confirmed that traffic used USB/HiLink. The test routes were
removed afterwards, preserving the primary Wi-Fi default route.

Measured Internet rates were16.42Mb/s down and26.94Mb/s up; these are a short
cellular test, not maximum USB/router throughput. NCM/QMI/serial personalities,
USB storage with real media and physical unplug/replug remain unverified.
No PIN/APN, SIM identifiers, live credentials or lab-specific interface defaults
are added to the image by this change.
