# Wider STA channels and HE — 4 December 2026

## English

The driver now derives the STA channel from the AP HT/VHT Operation IEs,
validates the chandef and uses the existing firmware channel helper before
association. Local HT/VHT/HE association capabilities and AP peer state are
populated consistently. HT/VHT capability overrides and disable flags are
respected; VHT/HE association advertising stops at80MHz. HE uses only the
<=80MHz MCS maps, with no160/80+80 or PPE promise. STA get_channel reports
the actual negotiated chandef. TS_VAP_CONFIGURE now has the vendor12-byte
layout including status/reserved bytes, and rejects negative firmware status.

Bounded RAM-module tests, Linux6.12.112 on AX50v1EU, WPA3/PMF:

- HT40 compatibility: channel100/40MHz/center5510, MCS15/2SS up to300Mb/s,
  real HTTPS download/upload. A diagnostic module disabled VHT/HE for this test.
- VHT80: channel100/80MHz/center5530, VHT-MCS8/2SS up to780Mb/s, real data.
- HE80: channel100/80MHz, HE-MCS10/11/2SS, PHY up to1134.2Mb/s, real data.
- 2.4GHz: the available AP operates at20MHz; HE-MCS10/11/2SS and actual
  download/upload passed. This does not verify a 2.4GHz40MHz AP.
- Hardware PAE8MiB transfers on both bands: real hardware packet hits and
  session cleanup passed with the wider-channel/HE driver.

A local TCP endpoint on AX50 exchanged32MiB each way through the upstream AP
with the laptop's Wi-Fi NIC. Radio byte counters verified the air path.
HT20: router-to-laptop14.46Mb/s, laptop-to-router18.43Mb/s.
VHT80:16.86/57.13Mb/s. HE80:10.84/36.97Mb/s. This is a router-endpoint test,
not maximum routed throughput. VHT improved one direction about3.1x; HE did
not outperform VHT here and its lower reverse-direction result remains open.
Internet tests were roughly10–24Mb/s, affected by the upstream/server.
Do not present PHY rates as measured application throughput.

The current upstream advertises80MHz, so160MHz is not hardware-verified and
is not negotiated by this change. Aggregation efficiency and transmit-path
performance still need investigation. No multi-day or physical AP-outage
stability claim is made. Firmware-install validation is recorded separately.

## Polski

Uruchomiono negocjację HT40, VHT80 i HE do80MHz oraz przekazywanie właściwych
parametrów do firmware i peera. Klient HE działa także na2,4GHz przy20MHz
obecnego AP. Dane w obu kierunkach oraz PAE sprawdzono na sprzęcie.
Poprawiono też długość komendy agregacji i kontrolę statusu jej odpowiedzi.

W lokalnym teście VHT zwiększył kierunek laptop→AX50 z18,43 do57,13Mb/s.
HE działa, ale nie był szybszy od VHT w tym teście. To nie jest zakończenie
optymalizacji wydajności: PHY powyżej1Gb/s nie oznacza takiego transferu.
160MHz, wydajność agregacji i pozostałe role wymagają dalszej pracy.
