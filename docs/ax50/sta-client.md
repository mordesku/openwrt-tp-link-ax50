# AX50 WPA2 station uplink validation

Scenario: one WPA2 Wi-Fi uplink, DHCP on that uplink, routed/NAT Ethernet LAN.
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
AP operation. WPA3/PMF, multiple VAPs, IPv6 uplink, MCS/NSS reporting, throughput,
firmware recovery and multi-day stability are not established by these tests.
