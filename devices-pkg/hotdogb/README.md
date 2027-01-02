# OnePlus 7T (`hotdogb`)

| | |
| --- | --- |
| Device | OnePlus 7T (hotdogb, PLK110) |
| SoC | Qualcomm Snapdragon 855+ (SM8150-AC); `soc.dtsi` |
| State | Device package being ported to the new architecture; no boot verified yet |

Nothing in the procedure writes to the phone's storage. It is started with `fastboot boot` and runs
from RAM; a reboot brings Android back. It needs an unlocked bootloader.

## State

| What | Feature / boot argument | State |
| --- | --- | --- |
| Boot to the home screen | — | not yet tried on this tree |
| Touch | `touch-synaptics` / `touchscreen=` | driver to port (new schema uses `touch { }`) |
| Buttons | `buttons-pmic` / `buttons=1` | board data present |
| CPU frequency | `cpufreq-epss` / `cpufreq=1` | board data present (SM8150 uses OSM layout) |
| Brightness | `backlight { }` / `backlight=` | DCS data present (90 Hz switch key not in new driver yet) |
| Temperature | `thermal { }` / `thermal=` | data present |
| GPU | `gpu-a660` / `gpu=1` | Adreno 640 data present; a640 specifics to verify |
| Charging | `charger-smb5` / `charger=1` | PM8150B SMB5 driven by the kernel (input and battery current, 5 V) |
| Sound, camera, Wi-Fi, haptics | | drivers to port (TFA9874, PM8150L torch, AW8697, WCN3990, modem-sm8150) |

## Where the values come from

Migrated from the previous hackios-hotdogb work: the stock Android device tree, the vendor kernel
sources and what was measured on the phone while the old tree was running.

## Notes

The port is in progress: board data (`board.dts`, `soc.dtsi`) passes `tools/boards.py check`; the
drivers that were hotdogb-specific patches in the old tree still have to be brought over.
