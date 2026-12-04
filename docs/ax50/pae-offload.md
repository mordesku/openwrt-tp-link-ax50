# GRX500 hardware flowtable follow-up

The station path needs a real flow block binding before hardware rules can
reach PAE. `TC_SETUP_FT` receives `flow_block_offload`; interpreting it as
`flow_cls_offload` confuses block setup with subsequent rule callbacks.
The DCDP entry now shares the conduit bind/unbind/refcount implementation.

For STA egress, select the associated AP SID as in normal transmission,
including when the Ethernet destination is a gateway behind that AP. Count
subinterface-selection errors and expose a bounded read-only hardware counter
sample so accepted rules can be distinguished from actual packet hits.

Each callback block owns its sessions. A release callback purges residual
entries on final block detach, preserving entries from other live blocks.
This fixes stale hardware sessions observed after a 2.4 GHz test and fw4 reload.

## Validation on combined firmware

Archer AX50 v1 EU, Linux 6.12.112, ABI
6458693b59685e81022e5ec7ae1cec28. Firmware source includes 4936e53,
5e3dc2b and 06a96e4 on top of the combined branches. Native module builds
with six jobs, signed package verification, package/module payload comparison,
five image preflight cases and real A-only sysupgrade all passed. Rootfs SHA256:
ef9f025db664caae9c3d9ee3e82618b72987211e77de8d5d4b2f0c6f408fbbf8.
Both factory bank-B volume hashes remained unchanged; config/SSH retained.
These split PR commits have not independently been flashed.

- 5 GHz TCP: 32 MiB HTTPS completed, HW_OFFLOAD, two sessions and over
  34,000 hardware packets, then zero tracked sessions after table removal.
- 2.4 GHz TCP: repeated 8 MiB test completed, HW_OFFLOAD, two sessions and
  over 8,000 hardware packets, then zero sessions after removal. The first
  attempt timed out after 2 MiB; software and repeated hardware tests passed.
  The isolated timeout still needs investigation and longer testing.
- Two independent tables: four sessions, remove A -> two remain, B still
  transfers all 32 MiB; remove B -> zero. This exercises owner isolation.
- UDP DNS: 12/12 replies, two hardware sessions and 22 hardware packets.
- With offload enabled, TCP admin ports 22/23/53/80/443/8080 were rejected
  from the upstream network; LAN SSH/HTTP stayed available.

The current router config enables hardware offload on a WPA3/PMF 5 GHz
station uplink. No source defaults force it on other installations. Client
rates remain legacy; measured Internet throughput is not a hardware maximum
or evidence of higher Wi-Fi PHY performance. IPv6, VLAN, physical WAN/modem
offload and long-duration stability require further coverage.
