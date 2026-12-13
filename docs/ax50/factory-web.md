# AX50 stock Web upgrade — experimental

The known EU 1.1.2 stock envelope contains model/support/version metadata and
an outer MD5 check. Test1 enables the test-image validation path; this is not
a TP-Link production RSA signature. The offline packer requires the exact
known stock template, accepts only CRC-verified kernel/rootfs fullimages and
rejects bootloader/GPHY/other payload types. It never writes flash.

Native nvrammanager -c binaries from 1.0.16 and 1.1.2 accepted the candidate
in QEMU with a US AX50 identity fixture. Each rejected a bad MD5 and a wrong
model. Unaligned MIPS CPU loads were emulated, without altering validation
branches. This does not establish acceptance on every EU firmware/device.

Stock U-Boot passes rootfsname=rootfsA/B instead of root= and ubi.block=.
The kernel patch recognizes those names only on AX50 and ubi0, creates the
matching ubiblock and selects it as root using the existing root-device path.
Arbitrary names and other boards retain existing behavior. Explicit root=
installations continue using their existing path when rootfsname is absent.

This work remains a draft: stock bootcore/memory behavior, the boot counter,
first-boot overlay/config handling, both destination banks and recovery need
hardware validation. Current bank-A sysupgrade and author-format fullimage
releases remain separate from this experiment. Do not upload a candidate
through stock Web UI just to test validation: acceptance starts a real write.
No factory-Web image is claimed safe to install yet.
