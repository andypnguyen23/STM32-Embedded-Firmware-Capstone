# STM32 Embedded Firmware Capstone

![unit tests](https://github.com/andypnguyen23/STM32-Embedded-Firmware-Capstone/actions/workflows/tests.yml/badge.svg)

Embedded firmware project on an STM32 Nucleo-F446RE: a sensor driver, serial output, and CAN bus communication, built to practice bare-metal-style C, bus protocols, and hardware debugging.

## Hardware

- ST NUCLEO-F446RE (STM32F446RE, Arm Cortex-M4, on-board ST-LINK debugger)
- LSM6DS3 IMU breakout (SPI)
- SN65HVD230 CAN transceiver modules (3.3 V)
- 8-channel USB logic analyzer (24 MHz, used with PulseView)

## Tools

- STM32CubeIDE 2.3.0
- STM32CubeMX (pin and clock configuration)
- PulseView (logic analyzer captures)

## Architecture

The IMU driver has no STM32 code in it. It reaches the bus and the delay function only through function pointers, so the same driver runs on the STM32 and in PC unit tests. On the board, a FreeRTOS sensor task and report task are connected by a message queue.

```mermaid
flowchart TB
    IMU["LSM6DS3 IMU"]
    ISR["INT1 interrupt (PA10)<br/>counts the edge, sets a thread flag"]
    SENSOR["SensorTask (above normal)<br/>waits for the flag, reads the IMU,<br/>numbers each sample"]
    QUEUE[("Message queue<br/>16 samples")]
    REPORT["ReportTask (normal)<br/>checks sequence numbers,<br/>prints over UART"]
    UART["UART to PC"]
    DRV["Driver (lsm6ds3.c, lsm6ds3.h)<br/>no STM32 headers"]
    IFACE{{"lsm6ds3_bus_t<br/>write, read, delay_ms"}}
    PORT["STM32 port (lsm6ds3_port.c)<br/>SPI mutex, SPI1, IMU_CS pin"]
    MOCK["Mock bus (unit tests)"]

    IMU -- "INT1 data ready" --> ISR
    ISR -- "thread flag" --> SENSOR
    SENSOR --> DRV
    DRV --> IFACE
    IFACE --> PORT
    PORT -- "SPI1: SCK, MOSI, MISO, CS" --> IMU
    SENSOR -- "imu_sample_t" --> QUEUE
    QUEUE --> REPORT
    REPORT --> UART
    IFACE -.-> MOCK
```

## Wiring (IMU over SPI1)

| IMU pin | Nucleo pin | MCU pin | Function |
|---|---|---|---|
| VIN | 3V3 | n/a | Power |
| GND | GND | n/a | Ground |
| SCL | D13 | PA5 | SPI1 SCK |
| SDA | D11 | PA7 | SPI1 MOSI |
| SAO | D12 | PA6 | SPI1 MISO |
| CS | D10 | PB6 | Chip select (GPIO, `IMU_CS`) |
| INT1 | D2 | PA10 | Data-ready interrupt (EXTI, rising edge) |

The IMU's own 3V3 pin is left unconnected, and power goes in through VIN.

PA5 is also the on-board LD2 LED. SPI1 owns PA5 as the clock line, so the LED code is disabled in this project.

## Configuration

- System clock: 84 MHz from HSI via PLL
- SPI1: full-duplex master, 8-bit, MSB first, mode 0 (CPOL low, CPHA 1st edge), software NSS, prescaler 256 (about 330 kbit/s)
- USART2: 115200 baud, 8N1, ST-LINK virtual COM port
- PA10: external interrupt, rising edge, connected to the IMU's INT1, priority 5 (FreeRTOS-safe)
- FreeRTOS (CMSIS-RTOS v2): HAL timebase on TIM6 so the kernel owns SysTick, newlib reentrancy enabled
- IMU: accelerometer and gyro at 104 Hz output rate, 2 g and 245 dps full scale
- TIM2: configured but no longer used since the move to FreeRTOS

## Status

- [x] Toolchain set up, project builds with 0 errors
- [x] LED blink on the Nucleo, flashed and debugged over SWD
- [x] UART output to the PC through the ST-LINK virtual COM port
- [x] SPI1 configured and driver written (register read/write, init, burst read)
- [x] SPI peripheral verified with a MOSI-to-MISO loopback
- [x] SPI driver for the LSM6DS3: WHO_AM_I check, then accelerometer and gyro data
- [x] Data-ready interrupt on INT1
- [x] Logic analyzer capture of SPI transactions, compared with the code
- [x] Hardware-independent driver library with unit tests
- [x] FreeRTOS tasks for sensor reading and reporting
- [ ] CAN communication between the F446's two CAN controllers
- [ ] Custom board designed in KiCad

## Driver overview

The driver is split into three layers, and only the port layer touches the STM32 HAL.

- **Driver** (`lsm6ds3.c`, `lsm6ds3.h`): includes no STM32 headers.
  - `lsm6ds3_init(&dev, &bus)`: checks WHO_AM_I (retrying up to 5 times, because the first read after a reset can fail), then enables block data update and address auto-increment, sets the accelerometer and gyro to 104 Hz output rate with the lowest full-scale range (2 g and 245 dps), and routes the data-ready signal to INT1.
  - `lsm6ds3_read_raw(&dev, &raw)`: reads all 12 output bytes in one burst starting at the gyro registers (`0x22`) and assembles six signed 16-bit values.
  - `lsm6ds3_raw_to_units(&raw, &data)`: converts counts to milli-g (0.061 mg per count) and milli-degrees per second (8.75 mdps per count) with integer math, which avoids floating-point `printf` with the nano C library.
  - Every function returns `LSM6DS3_OK`, `LSM6DS3_ERR_BUS`, `LSM6DS3_ERR_ID`, or `LSM6DS3_ERR_ARG`.
- **Bus interface** (`lsm6ds3_bus_t`): three function pointers (`write`, `read`, `delay_ms`) and a context pointer. The platform supplies them.
- **STM32 port** (`lsm6ds3_port.c`): implements the bus interface over SPI1. It drives chip select, sets the top address bit for reads (`reg | 0x80`), and skips the byte clocked in during the address phase. A mutex (with priority inheritance) wraps every SPI transfer, and the delay function yields to other tasks once the kernel is running. `lsm6ds3_port_init()` creates the mutex.

## FreeRTOS design

- **INT1 interrupt:** the handler lives in `stm32f4xx_it.c`. It counts the edge and wakes the sensor task with a thread flag. It sits there and not in `main.c` because CubeMX regenerates the `HAL_GPIO_EXTI_Callback` in `main.c` and would erase it.
- **SensorTask** (above normal priority, 256-word stack): initializes the IMU, then waits for the INT1 flag. Each wake-up it reads the IMU, converts the values, stamps the sample with a sequence number and the kernel tick, and puts it in the queue without blocking.
- **Message queue:** 16 samples. If it is ever full, the sample is dropped and counted.
- **ReportTask** (normal priority, 512-word stack): takes samples out of the queue, checks that sequence numbers are consecutive, and prints every 10th sample over UART together with the error counters.
- **Counters** printed on every line:
  - `err`: failed SPI reads
  - `miss`: data-ready edges that arrived before the previous one was handled
  - `qdrop`: samples dropped because the queue was full
  - `gaps`: sequence numbers the report task never saw
- **SPI mutex:** only the sensor task uses SPI today, but the mutex in the port layer keeps the bus safe if another task is added.

## Unit tests

The tests in `tests/test_lsm6ds3.c` run on a PC against a mock bus, so they need no STM32 hardware or headers. They cover:

- the init sequence and the order of its register writes
- the WHO_AM_I retry, and giving up without configuring the chip after 5 failures
- bus errors and null arguments
- the burst read and byte order, using the real bytes from the logic analyzer capture below
- unit conversions

Run them with a C compiler and `make`:

```
cd tests
make
```

Expected result: `46 checks, 0 failed`. GitHub also runs them on every push (see the badge at the top).

## Testing log

**SPI loopback (no IMU attached).** With a jumper between MOSI (D11) and MISO (D12), the board prints:

```
loopback tx=0xA5 rx=0xA5
```

With the jumper removed, MISO floats and the received byte is `0x00`, so the match comes from the wire and not from the code.

**WHO_AM_I.** With the IMU wired, writing `0x40` to CTRL1_XL and reading it back returns `0x40`, and WHO_AM_I (`0x0F`) reads a steady `0x69`, the expected ID for the LSM6DS3.

The first WHO_AM_I read after a Nucleo reset can return `0x00`, and the next read succeeds. The driver retries up to 5 times. Before the driver refactor, startup printed:

```
WHO_AM_I = 0x69 after 2 tries
```

**Live readings, board flat and stationary.** Streaming over UART, one line per 10 samples:

```
t=116 n=10 A 49 8 -978 G 1820 -4200 -358
```

- Accelerometer Z is about -978 mg, which is gravity. The sign is negative because the IMU is mounted with its Z axis pointing down. X and Y are small and match a slight tilt of the breadboard.
- Gyro readings are steady at about 1.9, -4.3, and -0.3 degrees per second. That is the zero-rate offset of the sensor while it is stationary.

**Data-ready interrupt (INT1 on PA10).** In the polling-loop version, the sample counter `n` advanced by exactly 10 on every printed line, and the timestamp `t` advanced by about 99 ms per line. That is about 100 samples per second with no missed samples.

**Logic analyzer (Saleae Logic, PulseView, 4 MHz, SPI decoder in mode 0).** Channels: CS on D0, SCK on D1, MOSI on D2, MISO on D3, INT1 on D4. SCK idles low, and the clock runs at about 330 kbit/s, matching the firmware configuration.

- WHO_AM_I read: MOSI `8F 00`, MISO `FF 69`.
- Burst read: MOSI `A2` followed by twelve `00` bytes, MISO `FF CE 00 16 FE E5 FF 00 03 A3 00 A8 C1`. The six little-endian 16-bit values decode as follows, and they match the UART output:

| Value | Bytes | Raw count | Converted |
|---|---|---|---|
| Gyro X | `CE 00` | 206 | about 1802 mdps |
| Gyro Y | `16 FE` | -490 | about -4287 mdps |
| Gyro Z | `E5 FF` | -27 | about -236 mdps |
| Accel X | `00 03` | 768 | about 47 mg |
| Accel Y | `A3 00` | 163 | about 10 mg |
| Accel Z | `A8 C1` | -15960 | about -974 mg |

INT1 goes high before CS falls and drops again when the output registers have been read.

![WHO_AM_I capture](docs/whoami_capture.png)
![Burst read capture](docs/burstread_capture.png)

**Driver refactor.** After splitting the driver from the STM32 code, the UART output on the board matched the earlier results. The host unit tests build with `-Wall -Wextra -Werror -pedantic` and pass in CI (46 checks, 0 failed).

**FreeRTOS pipeline.** After moving to the sensor task, report task, queue, and mutex, the board ran for about 9.5 minutes (567 seconds, 57,030 samples, about 100 samples per second) with every counter at zero:

```
t=567880 n=57030 A 50 10 -976 G 1951 -4331 8 err=0 miss=0 qdrop=0 gaps=0
```

The sequence number `n` advanced by 10 on every printed line, and the readings matched the earlier polling version.

## Project layout

- `Core/` - application code (`main.c`, generated peripheral setup, `stm32f4xx_it.c`) and the IMU driver (`lsm6ds3.c`, `lsm6ds3.h`, `lsm6ds3_port.c`, `lsm6ds3_port.h`)
- `Drivers/` - ST HAL, CMSIS, and board support package code
- `Middlewares/` - FreeRTOS kernel and the CMSIS-RTOS v2 wrapper (generated by CubeMX)
- `tests/` - host unit tests and Makefile
- `docs/` - logic analyzer captures
- `.github/workflows/` - runs the unit tests on every push
- `*.ioc` - CubeMX configuration for the Nucleo-F446RE

## Building and flashing

1. Install STM32CubeIDE and import this folder as an existing project.
2. Build with the hammer icon.
3. Connect the Nucleo with a USB cable and use Run or Debug As, STM32 C/C++ Application.
4. Open the ST-LINK virtual COM port at 115200 baud and press reset to see startup output.

## Notes

- The first IMU read after a reset can fail, so the driver retries the WHO_AM_I check up to 5 times before giving up.
- The `tests/` folder is excluded from the CubeIDE build, because the test program has its own `main()`.
- The board's LED2 setting is turned off in CubeMX (Bsp settings). If regenerating restores `BSP_LED_Init(LED2)`, comment it out so it does not reconfigure PA5.
- Custom code lives inside `USER CODE` blocks or in separate files so regeneration does not overwrite it. The one exception to watch is `HAL_GPIO_EXTI_Callback` in `main.c`, which CubeMX regenerates, so INT1 is handled in `stm32f4xx_it.c` instead.
- Because FreeRTOS owns SysTick, the HAL timebase is TIM6, and the CubeMX-generated `HAL_TIM_PeriodElapsedCallback` handles it.
- Check register values (output data rate, full-scale bits, and sensitivities) against the LSM6DS3 datasheet.
