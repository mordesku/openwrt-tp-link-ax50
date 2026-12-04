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
- **relayd pseudo-bridge:** the patched IPv4 relay can forward DHCP from
  the upstream router and support clients in its IPv4 subnet without local
  NAT. It is not a transparent Ethernet bridge or an IPv6 solution. A
  profile is implemented and passed upstream DHCP, HTTPS and conntrack
  proof of no local SNAT on both client bands. It does not provide IPv6.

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
Profil relayd jest wdrożony: DHCP od routera nadrzędnego, HTTPS i brak SNAT
potwierdzono na obu pasmach. Klient z NAT pozostaje osobnym trybem.

## Selecting a client profile / Wybór trybu klienta

Open **Network → Wi-Fi client mode**. Start the IPv4 relay trial, renew the
wired client's DHCP lease and verify that it has an address from the upstream
router. The panel displays AX50's upstream address; use it for management
after the wired client's address changes. Confirm working relay mode within
180 seconds to keep it. Otherwise the profile returns to routed mode; renew
the wired DHCP lease again to obtain an AX50 LAN address.

CLI equivalents (root):

```sh
/usr/libexec/ax50-client-mode status
/usr/libexec/ax50-client-mode relay
# Renew wired DHCP and verify upstream addressing + Internet, then:
/usr/libexec/ax50-client-mode confirm
# Return to the original LAN DHCP/NAT settings:
/usr/libexec/ax50-client-mode routed
```

The profile requires the normal `lan`/`wwan` interface and `lan`/`wan` zone
layout, a distinct static LAN management subnet, and the patched relayd
package. Unsupported custom layouts are rejected. Both wwan and its wwan6
alias leave the masqueraded WAN zone, since both refer to the same radio.
The upstream Wi-Fi becomes trusted LAN. Local DHCP/RA/DHCPv6 and software/
hardware flow offload are disabled for the relay profile; previous settings
are restored on return. Physical WAN role, modem settings, addresses and
the Wi-Fi credentials are preserved. LTE failover for relayed clients and
IPv6 relaying are not implemented. Full WDS/4addr remains separate work.

The service follows the live wwan device/address after interface events.
An unconfirmed trial is reverted on boot rather than becoming permanent.
Both boot paths were tested on the installed client-relay-v2 image: a confirmed
profile resumed after reboot with verified no-SNAT HTTPS; an unconfirmed trial
restored routed DHCP/NAT and both offload settings, with no relay process left.
The real 180-second timer was tested: routed mode returned after 182.9 seconds
as observed by polling, with `pending=false`. The browser displayed the
active relay mode at the upstream management address. Confirm/return paths
were also tested. No multi-day or multi-client discovery claim is made.

W panelu **Sieć → Wi-Fi client mode** rozpocznij próbę relayd, odnów DHCP
komputera po kablu i sprawdź adres od routera nadrzędnego oraz Internet.
Po zmianie adresu otwórz panel przez adres AX50 podany na tej stronie.
Potwierdź działanie w ciągu 180 sekund; inaczej wróci zwykły klient z NAT.
Po powrocie również odnów DHCP komputera. Rzeczywisty automatyczny powrót
sprawdzono na sprzęcie; pozostałe porty i wybór WAN jako LAN są niezależne.
To pseudomost IPv4, bez obsługi IPv6 i bez deklaracji pełnego mostu WDS.
