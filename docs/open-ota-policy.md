# Fully OPEN OTA and firmware origin

A current HPM V3 format4 target advertising capability bit7 with EXIP disabled allows user-generated plaintext OTA. An unsigned package has an empty public-key metadata field and 64 zero signature bytes. Signed packages may use the user's own key; the package's signature is checked for internal validity, without requiring the device's product key fingerprint in OPEN mode. Protected/legacy signed-only targets still require the matching product-key fingerprint and a valid signature. The target BL independently enforces its own authorization policy.

This does not bypass size, layout, product, hardware, image digest, anti-rollback floor or session identity checks. Encrypted targets cannot advertise unrestricted OTA. Existing OPEN hardware with an older signed-only BL needs a BL update before it can accept keyless packages.

Every firmware file that was not obtained through this application's backend Cloudflare R2 download path shows a source warning before upgrade. The user can explicitly proceed. A valid local signature alone does not mark a file as an official download. The warning does not replace the existing model/identity/manual-IMG checks on STM32 or motor recovery flows.

The standard producer is [hpm-firmware-tools](https://gitlab.axisraylab.com/maker/hpm-firmware-tools), version0.2.0 or later. Example: `hpm-bl-v3 pack app.bin user.hpmota --unsigned --product 0x62696d75 --hw-min 0x10001 --hw-max 0x10001 --arv 0`. Python CLI inspection/flashing uses explicit `--allow-unsigned`.

Validation: native parser tests cover unsigned OPEN, independent signers, strict-target rejection and encrypted-mode inconsistency. Frontend tests cover source classification and recovery model identity. Offline UI interaction verifies that a local file requires the risk button and then starts, while R2 skips that source warning. Real Ubuntu Tauri interaction on the PCB1.1 target ending `0008ab9c` completed keyless Classic CAN upgrade, with independent UART APP health confirmation. The legacy exact `0x0100 -> gs_can` mapping remains covered by protocol tests.
