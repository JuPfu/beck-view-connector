# Beck View Connector

**Beck View Connector** is a sub-project of the [Beck View Digitize](https://github.com/JuPfu/beck-view-digitize) project. This component serves as an intermediary between the photoelectric sensors attached to the film projector and the computer running Beck View Digitize. It enables the detection, synchronization, and handling of frame advancements and end-of-film events, with real-time data displayed on a connected TFT screen.

![Prototype](./assets/img/beck-view-connector.jpg)
*Image: Prototype of the Beck View Connector, positioned between the film projector and [Beck View Digitize](https://github.com/JuPfu/beck-view-digitize)*

---

## Overview

[beck-view-connector](https://github.com/JuPfu/beck-view-connector) interfaces with the photoelectric sensors that generate frame advance and end-of-film signals. These signals are then transmitted to the computer running [beck-view-digitize](https://github.com/JuPfu/beck-view-digitize). The compiled [beck-view-connector](https://github.com/JuPfu/beck-view-connector) firmware must be flashed to a Raspberry Pi Pico, which processes these signals and forwards them appropriately.

![beck-view](./assets/img/beck-view-overview.jpg)

## Features

**Frame Advance Detection:**  
A photoelectric sensor detects the film projector's [rotating shutter](https://github.com/user-attachments/assets/5ff01cb6-593f-48e8-9ff4-b41a6fde65f2). The moment the shutter blade **enters** the sensor, the connector sends a frame advance signal to [Beck View Digitize](https://github.com/JuPfu/beck-view-digitize), which then triggers the camera mounted in front of the film projector lens.

**Process Details**

* When the shutter blade enters the sensor, the input signal on GPIO 4 rises. This rising edge is the frame advance event.

* The PIO immediately starts a 14 ms pulse on GPIO 2, which is read by the FT232H controller.

* The falling edge (shutter blade leaves the sensor) triggers nothing. Its time stamp is only used for debouncing.

* A rising edge is accepted only if both of the following conditions are met:

  | Constant              | Value    | Condition                                      | Suppresses |
  |-----------------------|----------|------------------------------------------------|------------|
  | `MIN_FRAME_PERIOD_US` | 18000 µs | Minimum time since the last accepted rising edge | Chatter on the leading edge and crosstalk from the pass-on pulse |
  | `MIN_LOW_TIME_US`     | 2000 µs  | Minimum time since the last falling edge       | Chatter on the trailing edge, especially at low projector speed |

* `MIN_FRAME_PERIOD_US` must be longer than the pulse (checked at compile time) and shorter than the shortest frame period (33.3 ms at 30 frames per second).

**End-of-Film Detection:**  
A second photoelectric sensor is used to detect the end of film. The end of film signal is passed on to [Beck View Digitize](https://github.com/JuPfu/beck-view-digitize). The end of film signal is held for 1 second. On receiving the end of film signal [Beck View Digitize](https://github.com/JuPfu/beck-view-digitize) terminates.

**Real-Time Display:**  
Integrates with an ST7789 TFT screen (240 x 135 pixels) to provide frame timing, frames-per-second (FPS), and other statistics. The frame count displayed on the TFT screen after end of film is reached can be compared with the number of frames stored on disc.

**Debounced GPIO Handling:**  
Ensures stable signal processing with debouncing for all GPIO pin events.

**Dual-Core Utilization:**  
Leverages both cores of the Raspberry Pi Pico, dedicating one core for display updates.

**Customizable Timing Configurations:**  
Configurable delays for frame and end-of-film signal processing.

**Modular and Extensible:**  
Designed with a modular structure to allow easy integration and future enhancements.

---

## Requirements

**Hardware:**

- Raspberry Pi Pico
- ST7789 TFT display, 240 x 135 pixels, connected via SPI
- A photoelectric sensor to trigger frame advance signals and a photoelectric sensor to emit an end-of-film signal
- GPIO wiring

**Software:**

- Recommended IDE for this sub-project is Visual Studio Code 
- The plugin <em>Raspberry Pi Pico</em> which also cares for the installation of a compatible toolchain for Raspberry Pi Pico (e.g., `arm-none-eabi-gcc`)

---

## Setup and Installation

### 1. Clone the Repository

  ```bash
  git clone https://github.com/JuPfu/beck-view-connector.git
  cd beck-view-connector
  ```

### 2. Build the Project

Ensure the **Pico SDK** is set up and its environment variables are configured. Then:

  ```bash
  mkdir build
  cd build
  cmake ..
  make
  ```

### 3. Flash to the Raspberry Pi Pico

After building, flash the `build/beck_view_connector.uf2` file to your Pico:

1. Hold the **BOOTSEL** button on the Pico while plugging it into your computer.
2. Copy the `.uf2` file onto the Pico's storage device.

  ---

## GPIO Configuration

  | GPIO Pin | Function                                                        |
  |----------|-----------------------------------------------------------------|
  | 0        | Set permanently high on end of film to stop the projector motor |
  | 1        | Reset input (button, acts on release)                           |
  | 2        | Pass on Frame Advance Signal to FT232H controller               |
  | 3        | Pass on End-of-Film Signal to FT232H controller                 |
  | 4        | Frame Advance Signal Input                                      |
  | 5        | End-of-Film Signal Input                                        |
  | 17       | TFT display CS                                                  |
  | 18       | TFT display SCK                                                 |
  | 19       | TFT display MOSI                                                |
  | 20       | TFT display RESET                                               |
  | 21       | TFT display DC                                                  |
  | 25       | Onboard LED, lit on Frame Advance and End-of-Film Signal        |

  ---

## Usage

**Observe Display:** The TFT screen will display real-time frame information and indicate when the film ends.

---

## Key Components

### Core Functionalities:

- **`gpio_irq_callback_isr`**: Central GPIO interrupt handler for frame advance, end-of-film, and reset.
- **`on_frame_rise`**: Debounces the frame advance signal, starts the pulse, and records the frame timing.
- **`update_display`**: Protothread on the second core for refreshing the display with timing and status updates.

### Protothread System:

Leverages a lightweight threading system for efficient multitasking.

### Timing Configurations:

- `FRAME_ADVANCE_DURATION_US`: Length of the frame advance pulse (14000 µs).
- `END_OF_FILM_DURATION_US`: Length of the end-of-film pulse (1000000 µs).
- `MIN_FRAME_PERIOD_US`: Minimum time between two accepted frame advance signals (18000 µs).
- `MIN_LOW_TIME_US`: Minimum low time before the next frame advance signal is accepted (2000 µs).

---

## Project Structure

```plaintext
beck-view-connector/
├── .vscode/                 # Configuration files for Visual Studio Code
├── examples/                # Example applications or usage scenarios
├── extra/                   # Additional resources or utilities
├── include/
│   └── st7789/              # Header files for the ST7789 display driver
├── st7789/                  # Source files for the ST7789 display driver
├── .gitignore               # Specifies files to ignore in version control
├── CMakeLists.txt           # Build configuration file for CMake
├── README.md                # Project documentation
├── beck_view_connector.cpp  # Main implementation file
├── display.cpp              # Display handling logic
├── display.h                # Header for display handling
├── frame_signal.pio         # PIO program for frame signal processing
├── frame_timing.c           # Frame timing calculations
├── frame_timing.h           # Header for frame timing calculations
├── pico_sdk_import.cmake    # CMake script to import the Pico SDK
├── pt_v1_3.h                # Protothreading system header
└── types.h                  # Type definitions used across the project
```

---

## Contribution

Contributions are welcome! Please fork the repository, create a feature branch, and submit a pull request.

---

## License

This project is licensed under the **MIT License**. See the [LICENSE](LICENSE) file for details.

---

## Acknowledgments

- The **Raspberry Pi Foundation** for the hardware and SDK.
- The open-source community for providing valuable tools and libraries.

For more details on the parent project, visit the [Beck View Digitize repository](https://github.com/JuPfu/beck-view-digitize).

  ---