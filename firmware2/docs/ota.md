# Over-the-air update

The firmware can be replaced through WiFi, without a cable. This page explains how it works, how to use it and what its limits are.

## How it works

- The board has 16 MB of flash. [`partitions.csv`](../partitions.csv) has two application slots, `ota_0` and `ota_1`, of 3 MB each. The firmware (about 1.1 MB) fits with room to grow.
- The robot runs one slot. The update is written in the other one, so a cut in the power or in the WiFi in the middle of the update never breaks the running firmware.
- The image is checked when it ends (header, size and checksum) and only then the bootloader is told to boot it.
- **Rollback**: the bootloader starts the new firmware in test mode. The firmware calls `esp_ota_mark_app_valid_cancel_rollback()` after it has joined the WiFi network and the update server is running. If the new firmware crashes or restarts before that, the next reset goes back to the previous slot.
- The update is received by the HTTP server of the robot (`POST /update`, port 80) and it asks for a user and a password (HTTP basic authentication). `GET /info` returns the version and the slot that runs.

The robot stops its motors when an update starts. The ROS connection is lost when it restarts, and it comes back by itself.

## First flash by cable

The table of partitions and the bootloader (which has the rollback option) change, so the first time the robot must be flashed with the USB cable:

```bash
./build.sh run -t upload
```

Then join the `Minibot-XXXX` network during the first minute and choose the WiFi network (see the [README](../README.md#wifi-portal)). The choice is stored, so the next updates do not need it.

## Update through WiFi

1. Power the robot and wait for it to join the network (the log shows `Connected to '...' with the address ...`). Its name is the one of its access point in lower case, for example `minibot-1219.local`, and its address is in the log.
2. Build and flash with the OTA environment:

   ```bash
   ./build.sh run -e esp32-s3-ota -t upload
   ```

   If `minibot-1219.local` does not resolve in your network, use the address: `./build.sh run -e esp32-s3-ota -t upload --upload-port 192.168.0.42`.

3. The script [`scripts/ota_upload.py`](../scripts/ota_upload.py) sends the image and prints the progress. The robot restarts by itself.

Without PlatformIO, any HTTP client works:

```bash
curl --fail --user minibot:minibot --data-binary @.pio/build/esp32-s3-devkitc-1/firmware.bin \
  -H "Content-Type: application/octet-stream" http://minibot-1219.local/update
curl http://minibot-1219.local/info
```

## User and password

They are `UPDATE_USER` and `UPDATE_PASSWORD` in [`include/config_transport.hpp`](../include/config_transport.hpp) (both `minibot` by default). Change the password before you leave the robot in a shared network: it travels in clear text over HTTP, so it keeps out mistakes and casual users, not an attacker that listens to the network. `ota_upload.py` reads `MINIBOT_UPDATE_USER` and `MINIBOT_UPDATE_PASSWORD` from the environment.

## Limits

- The image is not signed. Whoever has the password can flash any firmware. Secure boot and signed updates are an ESP-IDF option, but they cannot be undone on the chip, so they are not enabled.
- The update server runs on the same WiFi as micro-ROS: do not update while the robot is moving. It stops the motors, but the robot is deaf to `/cmd_vel` until it restarts.
- Both environments (`esp32-s3-devkitc-1` and `esp32-s3-ota`) share `sdkconfig.esp32-s3-devkitc-1`, so the flash layout is the same. Build them one after another.
