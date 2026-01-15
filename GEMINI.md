# Project Overview

This project is for an RS485-controlled 16-channel dimmer system. The system consists of a master "baseboard" and multiple "dimmer" modules.

## Architecture

The system has a modular architecture:

*   **Baseboard:** The central controller that manages the dimmer modules. It communicates with a higher-level controller via RS485 and with the dimmer modules via a serial interface. It also provides local control via buttons and status indication via LEDs.
*   **Dimmer Modules:** Each dimmer module controls a single channel. It receives commands from the baseboard to set the dimming level, ramp speed, and other parameters. It also monitors its own temperature and provides feedback to the baseboard.

## Technologies

*   **Hardware:** The project is based on the STM32F0xx series of microcontrollers.
*   **Firmware:** The firmware is written in C and uses the STM32 HAL library.
*   **Toolchain:** The project is likely developed using STM32CubeMX for configuration and Keil MDK-ARM or a similar toolchain for building.

# Building and Running

The project is divided into two firmware projects: `DE-180824_BASEBOARD` and `DE-180824_DIMMER`.

To build the projects, you will need an ARM-compatible C compiler and the STM32 HAL library. The project files are located in the `fw` directory.

**TODO:** Add specific build commands once the toolchain is confirmed. For example, if using Makefiles, you would run `make` in the respective project directories.

# Development Conventions

*   The code follows the STM32 HAL library conventions.
*   The code is well-commented, with comments in both English and another language (likely Bosnian/Croatian/Serbian).
*   The project uses a consistent naming convention for files and variables.
