# ECGR 4101/5101 — Project 3: USB Bootloader

## Project Overview

This project implements a USB CDC bootloader for the STM32 NUCLEO-L496ZG-P. The bootloader receives an application binary from a Python script, erases and programs the application flash region, and transfers execution to the installed application when the onboard USER button is pressed. Firmware can be updated without reprogramming the bootloader through ST-LINK.

## Requirements Implemented

- [x] **Requirement 1 — Open the USB Port and Enter Update Mode:** The bootloader initializes the USB CDC stack and waits for an update command or a USER button press. The Python sender initiates an update with the `FWUP` command followed by a 32-bit little-endian image length. A receive buffer and inactivity timeout support variable-size firmware transfers and detect incomplete transfers.
- [x] **Requirement 2 — Overwrite the Application Firmware:** The bootloader unlocks flash, erases all 480 application pages, and programs the incoming firmware in aligned 8-byte double-words. Remaining bytes are padded with `0xFF`. Flash boundaries are checked, programmed data is read back, and flash is locked after programming. Application handoff validates the vector table, deinitializes USB, relocates VTOR, sets the MSP, and branches to the application's reset handler.
- [x] **Requirement 3 — Transmit the Binary File from Python:** `firmware_sender.py` opens the USB CDC serial port, reads the application `.bin` file, sends its length, and transmits the image in chunks of up to 64 bytes. The sender waits for `READY`, `ACK`, and `DONE` responses to prevent overrunning the receiver during flash operations.
- [x] **Requirement 4 — Transition to the Application via the User Button:** The onboard USER button (PC13) is monitored and debounced. Pressing it while the bootloader is idle launches a valid installed application, whether or not a new firmware update has just occurred.

The application is intentionally launched by the USER button rather than automatically after programming, in accordance with the project's demonstration criteria.

## Flash Memory Layout

The implementation assumes the STM32L496ZG's 1 MiB dual-bank flash configuration with 2 KiB pages. It checks the flash geometry before erasing.

| Region | Address Range | Size | Pages |
|---|---|---:|---:|
| Bootloader | `0x08000000`–`0x0800FFFF` | 64 KiB | 32 |
| Application (Bank 1) | `0x08010000`–`0x0807FFFF` | 448 KiB | 224 |
| Application (Bank 2) | `0x08080000`–`0x080FFFFF` | 512 KiB | 256 |
| Total Application | `0x08010000`–`0x080FFFFF` | 960 KiB | 480 |

The application begins at `0x08010000`. The bootloader's flash region is excluded from all firmware update erase and programming operations.

## Repository Structure

```text
Project_3_Bootloader/
├── Lab3_Bootloader/
│   ├── Core/Src/main.c
│   ├── Core/Src/bootloader.c
│   ├── Core/Inc/bootloader.h
│   ├── USB_DEVICE/App/usbd_cdc_if.c
│   └── STM32L496xx_FLASH.ld
├── Lab3_Application/
│   ├── Core/Src/main.c
│   ├── Core/Src/system_stm32l4xx.c
│   ├── STM32L496xx_FLASH.ld
│   └── firmware_sender.py
└── README.md
```

## Build and Run

Required: STM32 NUCLEO-L496ZG-P with both the ST-LINK USB and USER USB ports connected, VS Code with STM32 development tools, STM32CubeProgrammer (`STM32_Programmer_CLI`, installed with the STM32Cube tools — use its full path if it is not on `PATH`), Python 3, and pyserial (`python -m pip install pyserial`).

1. **Bootloader:** build `Lab3_Bootloader` with the Debug preset, then flash it through ST-LINK. `-e all` erases the whole chip first:

   ```powershell
   STM32_Programmer_CLI -c port=SWD -e all -d Lab3_Bootloader\build\Debug\Lab3_Bootloader.elf -v -rst
   ```

2. **Known-good application:** set `FAST_BLINK` to `0` in `Lab3_Application/Core/Src/main.c`, build `Lab3_Application`, and flash it once through ST-LINK. Do **not** use `-e all` here. The `.elf` is linked at `0x08010000`, so the programmer writes it after the bootloader and leaves the bootloader intact. (If you flash the `.bin` instead, add the address: `... Lab3_Application.bin 0x08010000`.)

   ```powershell
   STM32_Programmer_CLI -c port=SWD -d Lab3_Application\build\Debug\Lab3_Application.elf -v -rst
   ```

3. **Before state:** after the reset the bootloader waits. Press the blue USER button. The blue LED (LD2) blinks at 1 Hz.
4. **Find the bootloader's COM port:** press RESET to return to the bootloader, then list ports. The bootloader is the `USB Serial Device` with `VID:PID=0483:5740`, not the ST-LINK Virtual COM Port.

   ```powershell
   python -m serial.tools.list_ports -v
   ```

5. **Update over USB:** set `FAST_BLINK` to `1` and rebuild the application. With the board in the bootloader (press RESET), run this from the `Lab3_Application` directory, replacing `COM6` with your port:

   ```powershell
   python .\firmware_sender.py COM6 .\build\Debug\Lab3_Application.bin
   ```

   Expected output (the erase pause is about 10 s, with the blue LED on):

   ```text
   Opening COM6; image size 10096 bytes
   Erasing all 480 application flash pages...
   Programmed 10096/10096 bytes (100.0%)
   Upload complete. Press the board's blue USER button to launch the application.
   ```

6. **After state:** press USER. The LED now blinks at 5 Hz. The bootloader overwrote the application over USB, with no ST-LINK programming.
7. Press RESET, then USER, without sending a new binary. The installed fast-blink application launches again.

Steps 3–7 do not depend on ST-LINK. The application can also be installed the first time purely over USB by skipping step 2 and sending the `FAST_BLINK 0` build with the Python script.

## Demonstration Video

YouTube (unlisted): https://youtube.com/shorts/61VMoGY-6Mc

