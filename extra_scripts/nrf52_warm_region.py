#!/usr/bin/env python3
# trunk-ignore-all(ruff/F821)
# trunk-ignore-all(flake8/F821): For SConstruct imports
#
# Post-link guard for the Oxi Backup page on nRF52840 (file name kept from the
# warm-node-store ring that used to sit at 0xEA000-0xED000; Nexus turned it off).
#
# The app-region page below LittleFS (0xEC000-0xED000) is reserved for the Oxi
# Backup (src/mesh/OxiBackupStore.h). Our linker scripts (nrf52840_s140_v6.ld and
# nrf52840_s140_v7.ld) cap the image at 0xEC000, but boards on the framework-default
# script (FLASH ending at 0xED000) could silently place code in that page - the first
# OXIBACKUP NOW would then overwrite this firmware's tail. This turns that into a
# build failure.
#
# Image flash end = __etext + sizeof(.data) (loaded at LMA __etext); symbols from
# the framework's nrf52_common.ld.
import os

Import("env")

WARM_REGION_BASE = 0xEC000  # keep in sync with OXI_BACKUP_PAGE_ADDR in src/mesh/OxiBackupStore.h (one 4 KB page)

_tc = env.PioPlatform().get_package_dir("toolchain-gccarmnoneeabi") or ""
_NM = os.path.join(_tc, "bin", "arm-none-eabi-nm")
if not os.path.isfile(_NM):
    _NM = "arm-none-eabi-nm"  # fall back to PATH


def _assert_warm_region_clear(source, target, env):
    import subprocess
    import sys

    try:
        elf = env.subst("$BUILD_DIR/${PROGNAME}.elf")
        out = subprocess.check_output([_NM, elf], universal_newlines=True)
    except Exception as exc:  # tooling hiccup: warn loudly, don't wedge the build
        print("nrf52_warm_region: WARNING - guard skipped (nm failed: %s)" % exc)
        return

    syms = {}
    for line in out.split("\n"):
        f = line.split()
        if len(f) >= 3 and f[-1] in ("__etext", "__data_start__", "__data_end__"):
            syms[f[-1]] = int(f[0], 16)
    if len(syms) != 3:
        print("nrf52_warm_region: WARNING - guard skipped (linker symbols not found)")
        return

    flash_end = syms["__etext"] + (syms["__data_end__"] - syms["__data_start__"])
    if flash_end > WARM_REGION_BASE:
        sys.stderr.write(
            "\n*** nrf52 Oxi Backup guard: image ends at 0x%X, past the reserved "
            "Oxi Backup page at 0x%X ***\n"
            "The 4 KB page at 0xEC000 holds the Oxi Backup; OXIBACKUP NOW would overwrite\n"
            "this firmware's tail. Shrink the image (OXI_BACKUP_PAGE_ADDR in\n"
            "src/mesh/OxiBackupStore.h, the FLASH LENGTH in src/platform/nrf52/\n"
            "nrf52840_s140_v6.ld and _v7.ld, and this guard must agree).\n\n"
            % (flash_end, WARM_REGION_BASE)
        )
        from SCons.Script import Exit

        Exit(1)
    print(
        "nrf52_warm_region: guard OK -- image ends at 0x%X, %d KB clear of the Oxi Backup page"
        % (flash_end, (WARM_REGION_BASE - flash_end) // 1024)
    )


# Run by extra_scripts/nrf52_postlink_guards.py on every build and before every upload.
env.Append(NRF52_POSTLINK_GUARDS=[_assert_warm_region_clear])
