# AX50 bank-A sysupgrade proposal

Draft: this is an A-only custom-format updater, not generic dual-bank support.
It rejects a non-A root command line and unexpected UBI volume names/IDs.
It does not change bootenv, factory B, bootloader or calibration.

The stock generic sysupgrade tar is NOT accepted. To prepare a test artifact,
place kernel.uImage and rootfs.squashfs in a directory and run:

    python3 scripts/ax50-pack-sysupgrade.py ARTIFACT_DIRECTORY
    staging_dir/host/bin/fwtool -I ARTIFACT_DIRECTORY/sysupgrade-metadata.json ARTIFACT_DIRECTORY/ax50-a-sysupgrade.bin

The kernel must already boot bank A (root=/dev/ubiblock0_1). The caller must
verify kernel/rootfs pairing and the normal board metadata before installation.
The helper verifies the explicit five-member tar, format, board, size, hashes,
magic bytes and UBI capacity. It grows only kernelA/rootfsA when necessary,
does readback SHA verification and checks B unchanged. A fresh overlay holds
sysupgrade.tgz for standard configuration restore rather than stale modules.

Before a real update: preserve an independent factory/config backup, install
the platform handler in a running A system, run sysupgrade -T, and review the
volume assumptions. An error in RAM stage deliberately stops rather than
automatically rebooting into a potentially incomplete update. This is not an
atomic/power-loss-safe update or automatic bank failover implementation.

Development evidence on AX50 v1 EU, Linux 6.12.112: validator cases passed for
valid image, wrong board, wrong root hash/size, truncation, insufficient/free
UBI and unexpected B names. Config restore was tried on temporary empty UBIFS,
then a real A update was performed. rootfsA grew 45 -> 118 PEB, kernelA stayed
26 PEB. Kernel/rootfs readback matched, B hashes stayed unchanged, and reboot
preserved settings and SSH identity. This split branch has not independently
been flashed. Bank B boot/failover and power-loss recovery are not validated.

The generic build pipeline is intentionally not replaced in this draft; the
maintainer should decide whether to adopt A-only updates or design dual-bank
support before emitting these images as a default release artifact.
