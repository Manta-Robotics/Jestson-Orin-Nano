# MANTA | Jetson Orin Nano deployment reference

The application source exposed through `jetson_control_system` follows the Jetson working tree captured on 2026-12-28. The deployed checkout was based on local commit `74dc44bf5e2dfc9815f1ebf2280802c63c04def8` and had additional tracked and untracked files. The integration retains the public branch history, both black speedboat model releases, and repository-only replay tools, tests and documentation. The board version takes precedence wherever runtime code differs.

## Live layout

Use `~/MANTA-Jetson/jetson_control_system` on the installed vessel. The [directory guide](../../ROOT_MIGRATION_CN.md) maps both symbolic links to the directories used by systemd. Existing unit templates keep their original absolute paths. When provisioning another host, resolve both the checkout location and the application's physical directory before installing units.

This Jetson uses a USB Pixhawk, USB UWB and a SIYI A8 over Ethernet. The profile is a partial snapshot of settings shared across hardware generations. The legacy Rockchip UART and MIPI overlay identifiers are inactive compatibility fields on this installation. Do not apply them to the Jetson boot configuration. The live services select a private profile using `MANTA_CONFIG_FILE`.

## Layout

- The backend owns the manual and follow controllers, gimbal coordination, segmented recording and the PPO session. The selected policy is U57 under `models/cinematography`. Its manifest identifies the actor. The two CUDA sources live under `scripts`. Target-built `cinema_preprocess_1080.so` and `manta_pixels.so` remain on the device.
- The application contains the active stereo modules under `models/installed/dual-zws20261214-174054`, including the view worker in `zws20261214-182346`. The nested model registry selects a different vessel engine from the gimbal registry. Preserve that distinction when provisioning the device. Engine files and device-specific links are external. The dual-camera tree reuses the application's visual model configuration, cap model, face ONNX and installed swimmer, cap and face engines.
- `data/calibration` contains the reference rig geometry. Camera placement and calibration belong to the measured rig.
- `system` and `system.control` contain reference systemd units and overrides. The latter records the saved CPU weights. `control-profile.example.json` and `mediamtx.example.yml` document configuration separately from the application defaults. Replace the home, user, serial and interface placeholders and supply device-local networking, credentials and paths when provisioning. The control profile is partial.
- `recover_gimbal_ingest.py` is the MediaMTX recovery helper. `vision-ab` contains the separate read-only preview service and its source checksums. Raw experiment recordings and test traces required for the optional recording replay are excluded.

## Scope

This is a source snapshot. It excludes device credentials, local environments, runtime caches, compiled TensorRT engines, logs, field recordings and recovery copies. Deployment to a Jetson requires the matching hardware, native libraries and device configuration. Publishing this repository does not restart the boat or activate any controller.
