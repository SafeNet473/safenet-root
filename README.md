# safenet-root

Firmware for the **root**: the ESP32 DevKit on the Raspberry Pi's USB. It is the
fixed root of the anchors' Wi-Fi mesh and:

- collects every anchor's frames (HELLO, sightings, alerts, voice),
- locates each wearable from the anchors' RSSI sightings (`sn_locate`),
- turns alerts into calls and picks the anchor to carry each one (`sn_calls`, `sn_calls_root`),
- talks to the Pi over its USB console: text lines for the dashboard, framed
  voice for the call bridge (`sn_pi_link`).

The mesh itself, the LED and `app_main` are shared with the anchors' ESP32 and
live in `common/esp/sn_esp_core` (safenet-common). This image is the root:
there is no `CONFIG_SN_ROOT_MAC` any more. Flash this image on the root and
safenet-anchor's `esp/` image on the anchors.

## Build and flash

ESP-IDF 6.1.

```sh
git clone --recurse-submodules git@github.com:SafeNet473/safenet-root.git
cd safenet-root
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Bench settings go in an extra defaults file, e.g. `~/bench/root.defaults`:

```sh
idf.py -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;$HOME/bench/root.defaults" build
```

The mesh settings (`CONFIG_SN_MESH_CHANNEL`, `CONFIG_SN_MESH_ID_LAST`,
`CONFIG_SN_MESH_HT20`, parent switching) must match the anchors' build. A
`CONFIG_SN_ROOT_MAC` line left in an old defaults file is ignored with a warning.

## Options (`idf.py menuconfig` → SafeNet root)

| Option | Default | |
|---|---|---|
| `SN_PI_LINK_CONSOLE` | y | Voice frames share the USB console with the text log |
| `SN_PI_CONSOLE_BAUD` | 921600 | Console rate after boot (ROM and boot log stay at 115200) |
| `SN_CALLS` | y | Alerts become voice calls |
| `SN_CALLS_NOVOICE_LOSS_PCT` | 15 | At the grace end, if no anchor passed its probe and the best loss is above this, open no voice: `CALL NO_VOICE`, call over, alert stands |
| `SN_VOICE_TEST` | n | Test build: measure the voice path to each anchor (anchors run `SN_VOICE_LOOPBACK`) |

## Call timing

Cancel windows (common `SN_GRACE_*`): fall 20 s, SOS 5 s, from the first
ALERT. At the end the call goes LIVE, or NO_VOICE when every measured link
was too weak (or a fall's whole grace found none). NO_VOICE is final for the
call; with the reminders build (`CONFIG_SN_REMINDERS`) the root also sends the
wearable reminder id 16 so it says help is coming without a call.

## Provisioning

The Pi's setup tool (safenet-rpi `tools/provision`) sends
`SN SET company=<c> role=root` on the console. The root image refuses
`role=anchor`. See `common/sn_prov/sn_prov_proto.h`.

## Tests

```sh
tests/run.sh       # call manager and locator, simulated anchors, no hardware
```

## Related repos

| Repo | |
|---|---|
| safenet-common | protocol, provisioning, shared mesh core (submodule at `common/`) |
| safenet-anchor | anchor nRF + anchor ESP32 |
| safenet-wearable | the wearable |
| safenet-rpi | Pi services: dashboard, call bridge, setup tool |
