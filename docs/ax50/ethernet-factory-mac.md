# AX50 factory Ethernet MAC initialization

U-Boot may expose a shared placeholder ethaddr instead of the device's
persisted factory address. For Archer AX50 v1, read the six-byte `default-mac`
file from vendor `ubi0:data_vol` using a private temporary read-only mount.
Reject invalid/multicast/zero addresses. Do not write vendor data or bootenv.

The UCI-defaults hook sets br-lan/lan1–4 to the base MAC and WAN to base+1,
only when their configured address is absent or one of the known placeholders.
Explicit different user MAC overrides are preserved. The internal DSA conduit
is not changed. The helper is board-gated and can be inspected with
`/usr/libexec/ax50-factory-mac read` without applying network changes.

On AX50 v1 EU, the resulting LAN MAC matched the historical vendor backup;
LAN SSH, DHCP and HTTPS forwarding worked after network reload and reboot.
The combined Linux 6.12.112 next-functions image was subsequently installed
in bank A and retained the expected addresses and LAN connectivity. Vendor
data and bank B were preserved. This independent split branch has not been
flashed separately; physical WAN cable traffic and all four LAN ports still
need a dedicated test.
