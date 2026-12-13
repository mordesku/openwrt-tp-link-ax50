#!/bin/sh
# AX50 custom sysupgrade format v1. Always bank A; never modify bootenv/B.
REQUIRE_IMAGE_METADATA=1
RAMFS_COPY_BIN="$RAMFS_COPY_BIN sha256sum head jsonfilter"
RAMFS_COPY_DATA="$RAMFS_COPY_DATA /usr/libexec/ax50-image-check"

. /usr/libexec/ax50-image-check

platform_check_image() {
	[ "$#" = 1 ] && ax50_check_image "$1" && ax50_check_layout
}

ax50_upgrade_abort() {
	echo "AX50 UPGRADE STOPPED: $*; do not power off" >/dev/console
	while :; do sleep 60; done
}

platform_do_upgrade() {
	local image="$1" work=/tmp/ax50-upgrade
	local b_before b_after current need name id
	ax50_check_image "$image" && ax50_check_layout || ax50_upgrade_abort 'preflight failed'
	mkdir -p "$work" || ax50_upgrade_abort 'cannot create staging directory'
	tar -xOf "$image" "$AX50_PREFIX/kernel" > "$work/kernel" &&
	tar -xOf "$image" "$AX50_PREFIX/root" > "$work/root" || ax50_upgrade_abort 'extract failed'
	[ "$(sha256sum "$work/kernel" | cut -d' ' -f1)" = "$AX50_KERNEL_SHA" ] &&
	[ "$(sha256sum "$work/root" | cut -d' ' -f1)" = "$AX50_ROOT_SHA" ] || ax50_upgrade_abort 'staging hash mismatch'
	if [ -n "$UPGRADE_BACKUP" ]; then
		tar -tzf "$UPGRADE_BACKUP" >/dev/null || ax50_upgrade_abort 'configuration backup invalid'
	fi
	b_before="$(sha256sum /dev/ubi0_2 /dev/ubi0_3)" || ax50_upgrade_abort 'cannot read bank B'
	if [ -e /dev/ubiblock0_1 ]; then
		ubiblock -r /dev/ubi0_1 || ax50_upgrade_abort 'rootfsA still mounted'
	fi
	for name in kernelA rootfsA; do
		case "$name" in kernelA) id=0; need="$AX50_KERNEL_PEBS" ;; rootfsA) id=1; need="$AX50_ROOT_PEBS" ;; esac
		current="$(cat /sys/class/ubi/ubi0_$id/reserved_ebs)"
		[ "$current" -ge "$need" ] || ubirsvol /dev/ubi0 -N "$name" -s "$((need * AX50_LEB))" || ax50_upgrade_abort "resize $name failed"
	done
	ubiupdatevol /dev/ubi0_1 "$work/root" || ax50_upgrade_abort 'rootfsA write failed'
	[ "$(head -c "$AX50_ROOT_SIZE" /dev/ubi0_1 | sha256sum | cut -d' ' -f1)" = "$AX50_ROOT_SHA" ] || ax50_upgrade_abort 'rootfsA readback failed'
	ubiupdatevol /dev/ubi0_0 "$work/kernel" || ax50_upgrade_abort 'kernelA write failed'
	[ "$(head -c "$AX50_KERNEL_SIZE" /dev/ubi0_0 | sha256sum | cut -d' ' -f1)" = "$AX50_KERNEL_SHA" ] || ax50_upgrade_abort 'kernelA readback failed'
	b_after="$(sha256sum /dev/ubi0_2 /dev/ubi0_3)" || ax50_upgrade_abort 'bank B readback failed'
	[ "$b_before" = "$b_after" ] || ax50_upgrade_abort 'bank B checksum changed'
	# Standard fresh overlay + sysupgrade.tgz restore, so old modules/APK DB
	# cannot override the newly installed kernel and its matching packages.
	ubiupdatevol -t /dev/ubi0_5 || ax50_upgrade_abort 'overlay reset failed'
	if [ -n "$UPGRADE_BACKUP" ]; then
		mkdir -p "$work/overlay"
		mount -t ubifs /dev/ubi0_5 "$work/overlay" || ax50_upgrade_abort 'new overlay mount failed'
		cp "$UPGRADE_BACKUP" "$work/overlay/sysupgrade.tgz" && sync && umount "$work/overlay" || ax50_upgrade_abort 'configuration restore staging failed'
	fi
	echo 'AX50 bank A kernel/rootfs verified; bank B unchanged' >/dev/console
	sync
}
