# Client modes and physical WAN socket

## English

The Archer AX50 v1 page **Network → Ethernet port role** selects whether
the physical WAN socket is an Internet uplink or a fifth LAN port.
It uses the configured LAN bridge rather than an anonymous section index.
In LAN mode, the WAN socket joins that bridge and WAN/WAN6 interfaces are
disabled. Returning to WAN restores their previous auto/disabled settings.
Repeated saves preserve the original settings. Custom VLAN WAN devices
are left for the standard Interfaces page instead of being overwritten.
The page uses standard LuCI Save & Apply with its normal rollback workflow.
Installing the page does not change the default port role.

Automated checks cover membership, both uplink interfaces, repeated saves,
exact restoration of missing and explicitly disabled options, and rejection
of custom WAN VLAN configuration. Live netifd accepted WAN membership in
br-lan. The physical WAN socket then passed 1 Gb/s, DHCP renewal,
host-verified SSH and Ethernet-bound HTTPS via STA5, with zero RX/TX errors.
The browser rendered the selector and successfully applied a return from
manually configured LAN membership to WAN after fixing absent metadata
deletion. No unsaved changes remained. The default firmware configuration
is unchanged; the owner's test router currently uses WAN as LAN.

### Client without NAT

Two distinct approaches must not be presented as interchangeable:

- **4-address/WDS bridge:** a transparent layer-2 bridge requires compatible
  support at both ends. The current Wave600 driver does not advertise or
  implement the 4-address cfg80211 configuration path. This mode is not
  currently available merely by selecting WDS in LuCI.
- **relayd pseudo-bridge:** the installed IPv4 relay can forward DHCP from
  the upstream router and support clients in its IPv4 subnet without local
  NAT. It is not a transparent Ethernet bridge or an IPv6 solution. A
  production profile and actual DHCP/data/recovery validation remain to be
  implemented; package installation alone is not evidence that it works.

Keep routed NAT mode available independently. WAN-as-LAN is an Ethernet
port choice and does not by itself change DHCP, NAT or the Wi-Fi client mode.

Primary references: [Linux wireless 4-address documentation](https://wireless.docs.kernel.org/en/latest/en/users/documentation/iw.html#using-4-address-for-ap-and-client-mode),
[OpenWrt relayd source](https://github.com/openwrt/relayd).

## Polski

**Sieć → Ethernet port role** pozwala przeznaczyć gniazdo WAN na piąty LAN
lub przywrócić mu rolę WAN. Pozostałe porty LAN nie zmieniają konfiguracji.
Interfejsy WAN i WAN6 są wyłączane na czas pracy gniazda w LAN, a ich
poprzednie ustawienia przywracane przy powrocie. Domyślna rola nie zmienia
się po samym zainstalowaniu strony. Fizyczne gniazdo WAN przeszło test
piątego LAN: 1 Gb/s, odnowienie DHCP, SSH i HTTPS, bez błędów RX/TX.
Zapis powrotu do WAN w przeglądarce również przeszedł poprawnie.

Tryb z adresami od routera nadrzędnego to most kliencki. Pełny most WDS/4addr
wymaga zgodności obu routerów i dalszej pracy w naszym sterowniku. Dostępny
pakiet relayd daje alternatywę dla IPv4: pseudomost bez lokalnego NAT, z DHCP
od routera nadrzędnego. Nie zapewnia pełnej przezroczystości ani IPv6.
Profil użytkowy relayd oraz jego testy DHCP, danych i odzyskiwania nadal
wymagają przygotowania. Klient z NAT pozostaje osobnym trybem.
