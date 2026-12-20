# Reflected-frame filtering in relayd

## English

On AX50 v1 EU (Linux 6.12.112, Wave600 STA), relayd received ARP frames carrying
the receiving interface's own Ethernet source address. It processed them and
emitted a reply/gratuitous ARP into
the client's LAN. Windows event 4199 then reported its newly leased upstream
address as conflicting with the AX50 bridge MAC. DHCP passed, but the client
discarded the address before it could carry application traffic.

The debug log establishes local-source frame processing, but does not
distinguish kernel-generated outgoing frames from reflected incoming frames.
The filter covers both; the test does not establish an upstream AP defect.

The patch ignores frames whose Ethernet source equals the receiving relay
interface's own MAC, in both ARP and IP/broadcast receive paths. It also checks
the minimum header size before reading that address. This handles reflected
incoming packets as well as avoiding self-originated frame processing; it
does not depend on PACKET_OUTGOING classification. No Windows duplicate-IP
detection setting was changed. Normal peer frames still reach the handlers.

The `relayd` package revision is r2. Its feature marker is used by the AX50
client profile to refuse activation with the older daemon. The patch itself
does not implement the client profile or change NAT/firewall configuration.

Hardware comparison: unpatched relayd forwarded upstream DHCP but repeatedly
caused address conflicts. With the patch, the wired Windows client retained
an upstream address, used DHCP server 192.168.50.1 and completed verified TLS
HTTPS through AX50. After both wwan and its wwan6 alias were removed from the
masqueraded zone, conntrack reply destination matched the wired client's
upstream address, proving the AX50 did not SNAT it. Leaving wwan6 in WAN was
insufficient because it referred to the same physical radio.

The signed r2 package and the AX50 profile passed this short DHCP/data test
on both 2.4 and 5 GHz; confirmation and return to routed mode also passed.
No maximum-throughput, multi-client discovery or long-stability claim is made.
See [client profiles](../nexelia/CLIENT-MODES.md).

## Polski

Ramki ARP z własnym źródłowym MAC interfejsu trafiały do relayd. W rezultacie AX50
informował laptop o jego własnym nowym adresie przez MAC mostu, a Windows
wykrywał konflikt i odrzucał dzierżawę. Poprawka odrzuca takie ramki z własnym
adresem źródłowym na obu ścieżkach odbioru. Nie wyłączano wykrywania konfliktów
w Windows.

Po poprawce DHCP od routera nadrzędnego oraz rzeczywisty HTTPS działają na
obu pasmach. Wpis odpowiedzi conntrack potwierdził brak lokalnego SNAT.
To krótkie testy funkcjonalne, bez deklaracji pełnej przezroczystości mostu,
wydajności maksymalnej ani długiej stabilności.
