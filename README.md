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

Required: STM32 NUCLEO-L496ZG-P, VS Code with STM32 development tools, Python 3, pyserial, and a stable USER USB connection.

1. Open and build `Lab3_Bootloader` in VS Code using the Debug preset. Flash it to the board through ST-LINK once.
2. Open `Lab3_Application`, set `FAST_BLINK` to `0` in `Core/Src/main.c`, and build the project. CMake generates `build/Debug/Lab3_Application.bin`. Do not flash the application through ST-LINK.
3. With the board powered, connect USER USB. Install pyserial if necessary and identify the USB CDC port:

   ```powershell
   python -m pip install pyserial
   python -m serial.tools.list_ports -v
   ```

4. From the `Lab3_Application` directory, transmit the binary using the CDC port (replace `COM4` with the actual port):

   ```powershell
   python .\firmware_sender.py COM4 .\build\Debug\Lab3_Application.bin
   ```

5. After the sender reports completion, press the blue USER button. The expected result is a 1 Hz blue LED blink.
6. Set `FAST_BLINK` to `1` and rebuild the application. Reset the board to return to the bootloader, repeat the Python upload, and press USER. The expected result is a 5 Hz blink without another ST-LINK programming operation.
7. Reset the board and press USER without sending another binary to verify that the previously installed application can be launched independently.

