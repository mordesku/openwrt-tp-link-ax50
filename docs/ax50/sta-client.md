# AX50 WPA2/WPA3 station uplink validation

Hardware NAT/flowtable follow-up and remaining limits:
[GRX500 PAE validation](pae-offload.md).

Scenario: one WPA2 or WPA3 Wi-Fi uplink, DHCP, routed/NAT Ethernet LAN.
No credentials, network defaults or branding are added by this branch.

Hardware baseline: Archer AX50 v1 EU, Linux 6.12.112, combined test firmware
built from d6c6c3de0c8cd950bebf9bfc407d0ad68e332a70 plus these changes.
This branch preserves the later upstream RX timestamp changes in a9c0b6e.
The split/rebased branch has not independently been flashed.

Verified during development:
- WPA2 authentication, association, DHCP and HTTPS from Ethernet LAN on 2.4/5 GHz.
- Router reboot and Wi-Fi down/up followed by reconnection and HTTPS.
- Repeated band switches using netifd, including replacement of a hotplug main_dev.
- Normal radio reload with 14/17 dBm: firmware TPC values 112/136 (1/8 dBm),
  reconnection and HTTPS. Live POWER_LIMIT with a connected peer previously
  caused APP_FATAL even at a 3 dB offset; this path now returns EBUSY.
- Final combined image: 6/6 HTTPS 200 over 30 s at 5 GHz/channel 100,
  configured ceiling 26 dBm, no fatal/kernel error in the checked final boot log.

Factory PSDB, channel regulatory limits and calibration are retained. The
26 dBm value is a configured ceiling, not a laboratory RF/EIRP measurement.

Suggested review/retest: WPA2 on each band, down/up, remote deauth and failed
authentication, loss/return of the AP, reload while traffic flows, and baseline
AP operation. Multiple VAPs, IPv6 uplink, MCS/NSS reporting, throughput,
firmware recovery and multi-day stability are not established by these tests.

## Factory addressing, WPA3 and recovery follow-up

Factory CIS Card ID supplies the base Wi-Fi MAC; the second radio uses base+1.
Both netdev and wiphy permanent addresses are initialized. Invalid factory data
uses a per-device random fallback instead of a shared fixed placeholder. No
calibration data is written.

The STA_ADD MFP flag follows negotiated PMF. Station authorization updates
honor the nl80211 change mask, support revocation and propagate firmware errors.
Authenticated, associated, authorized, WME and MFP state is reported to userspace.

The AX50-only procd service checks the local STA gateway every ten seconds.
It accepts a REACHABLE neighbor when the gateway does not answer ICMP, retries
reassociation after repeated gateway failures, and bounds DHCP/radio retries
with a cooldown. Normal scanning/authentication is left to wpa_supplicant.
It does not probe an Internet service or reboot/flash the router.

Hardware follow-up on the combined Linux 6.12.112 build from source
969844e5d5425629b23f807d98978855f503c100: SAE/H2E with required PMF,
DHCP and HTTPS 200 from Ethernet passed on both 2.4 GHz/channel 6 and
5 GHz/channel 100. Returning to 5 GHz passed again. Factory MACs and station
flags were verified after the real bank-A update. Split PR branches have
not independently been flashed.

An earlier controlled wrong gateway-neighbor injection triggered reassociation
and recovered HTTPS after clearing the fault. This was not a physical AP
outage test. On the new image the service was enabled and healthy; the fault
injection was not repeated.

Current HT20 follow-up (combined firmware source e39aaa4, installed/read back
in bank A on 4 December): actual download/upload passed on both bands, with
radio-byte-counter verification, HT MCS rates up to144.4Mb/s and three repeated
reassociations per band. Explicit disable_ht returned to legacy rates with
working data and HT was restored. PAE forwarding/session cleanup passed on
both bands after flashing. Factory B remained unchanged. See
[HT20 validation](../nexelia/HT20-VALIDATION.md).

HT40/VHT/HE and aggregation/performance analysis remain unfinished. A separate
AP5GHz/VAP cleanup experiment lost management access and required a physical
restart; that cleanup experiment remains excluded. AP2.4 WPA3 data was checked
on an earlier combined kernel, not on this exact release. No multi-day
stability or physical AP-outage recovery claim is made.
