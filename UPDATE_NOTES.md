# One firmware for both roles and both boards

* Delete: `sdkconfig.receiver`, `sdkconfig.sender`, `main/Kconfig.projbuild` (no longer used).
* Everything else in this zip overwrites / adds files at the same path.
* Build output (GitHub Actions artifact `esp32s3_arm_system_universal`): `esp32s3_arm_system.bin` (app), `bootloader.bin`,
  `partitions.bin`, `esp32s3_arm_system_merged.bin` (flash at 0x0), `manifest.json`.
* In the web app: Node Setup panel -> Role (Arm Receiver / MPU Sender) and Board (YD DevKitC / ESP32-S3-Zero).
  Commands: `node_get`, `node_role sender|receiver`, `node_board yd|zero` (saved to NVS, board reboots).
* Smartwatch bridge: the receiver now also answers the watch Arm app (ESP-NOW frames starting with 'W','A').
