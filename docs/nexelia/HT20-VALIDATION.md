# STA HT20 and reassociation — 4 December 2026

## English

The development driver now initializes STA traffic streams, advertises HT20
and WMM when supported by the AP, and supplies the AP's HT capabilities to
STA_ADD. It also includes extended 2.4 GHz rates and honors DISABLE_HT when
selecting peer HT. VHT/HE peer capabilities are deliberately not copied while
the local association only negotiates HT20. Width remains 20 MHz.

Reassociation requests were previously rejected because prev_bssid was
unsupported. The driver now constructs the reassociation header/current-AP
field and accepts reassociation responses through the existing association
completion path. This fixed a reproducible 2.4 GHz reconnect failure.

RAM-module hardware tests on Archer AX50 v1 EU, Linux 6.12.112:

- Both bands: WPA3 uplink, DHCP and HTTPS forwarded from a wired laptop.
- 5 GHz: HTTPS GET 8 MiB at 19.72 Mb/s and POST 4 MiB at 22.06 Mb/s.
- 2.4 GHz after three reassociations: GET 8 MiB at 19.96 Mb/s and POST 4 MiB
  at 15.90 Mb/s; radio byte counters confirm both transfers used that radio.
- HT MCS rates observed on both bands, up to 144.4 Mb/s (2 streams, short GI).
- PAE: 32 MiB transfer trials and hardware counter/session cleanup checks.
  Detailed results remain in the maintainer's hardware test records.

These are short Internet tests, not maximum-throughput measurements or proof
of long-term stability. Idle RX rate can show a legacy rate from management
traffic. Actual AP loss/return, HT40/VHT/HE, aggregation analysis, AP/multiple
VAP regression tests and long-duration use remain open. The earlier PAE
release does not contain this HT20 work; do not infer otherwise from HEAD.

## Polski

Sterownik inicjalizuje strumienie STA, negocjuje HT20 i WMM z obsługującym je
AP oraz przekazuje parametry HT peera do firmware. Uzupełniono prędkości
2,4 GHz i obsługę wyłączenia HT. Pozostaje szerokość 20 MHz; VHT/HE wymagają
osobnej implementacji i testów.

Naprawiono też odrzucanie reassocjacji z prev_bssid: sterownik buduje właściwą
ramkę i obsługuje odpowiedź. Usunęło to odtworzony problem powrotu połączenia
na 2,4 GHz. Trzy kolejne reassocjacje na tym paśmie przywróciły DHCP i HTTPS.
Transfery i liczniki radia potwierdzają ruch w obu kierunkach, z MCS do
144,4 Mb/s. Wyniki internetowe powyżej nie określają maksymalnej wydajności
routera. Nadal potrzebne są długie testy, zanik/powrót AP i pozostałe tryby.
