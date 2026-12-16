# Embedded Motion Tracking and Analytics System

**Course:** CS1121 – University of Idaho  
**Platform:** Arduino Nano (ATmega328P)  
**Language:** C++ (Arduino)

## Project overview

This project is a portable motion-tracking ball that uses an accelerometer and gyroscope to collect motion data. A push button starts and stops a recording session. The OLED display shows elapsed time, estimated speed, acceleration, summary statistics, and a speed-versus-time graph. The project demonstrates how data structures and algorithms can be applied to real sensor data on a microcontroller with limited memory.

## Main features

- Button-controlled motion recording and automatic sensor calibration.
- Live display of time, speed, and acceleration magnitude.
- Minimum and maximum speed, maximum acceleration, and average acceleration magnitude.
- Graph of stored speed measurements in chronological order.
- Sorting, searching, and ranking of recorded measurements through the Serial Monitor.
- FIFO session history and LIFO undo of queue operations.

## Hardware and wiring

The sketch is configured for a classic Arduino Nano, an MPU6050 motion sensor, a 128 × 64 I2C SSD1306 OLED, and a momentary push button. A suitable regulated power supply and connecting wires are also needed.

| Connection | Arduino Nano |
| --- | --- |
| MPU6050 SDA and OLED SDA | A4 |
| MPU6050 SCL and OLED SCL | A5 |
| MPU6050 GND and OLED GND | GND |
| MPU6050 VCC and OLED VCC | Supply voltage supported by each module |
| Push button terminal 1 | D2 |
| Push button terminal 2 | GND |

The button uses the Nano's internal pull-up resistor. Verify the voltage and I2C logic-level requirements of the specific breakout boards before connecting them; a bare MPU6050 is not 5 V tolerant. Use level shifting if required. The default I2C addresses are `0x68` for the MPU6050 and `0x3C` for the OLED. These can be changed in the sketch. A commented alternative OLED constructor is included for SH1106 displays.

## Data structures and algorithms

| Structure or algorithm | Application in the project | Complexity |
| --- | --- | --- |
| Array | Stores measurement records and indexes in fixed-size memory | O(1) indexed access |
| Linked list | Maintains the chronological sequence using next-node indexes | O(1) append |
| Insertion sort | Sorts record indexes by speed or acceleration without changing the original sequence | O(n²) worst case |
| Linear search | Finds an exact value by checking records in sequence | O(n) |
| Binary search | Finds an exact value in sorted records or chronological timestamps | O(log n) after sorting |
| Max heap / priority queue | Ranks stored acceleration events and retrieves the largest first | O(1) peek; O(log n) insertion/removal |
| Circular queue | Stores completed session summaries in FIFO order | O(1) core enqueue/dequeue |
| Stack | Reverses the most recent queue operation in LIFO order | O(1) undo; O(k) when a full undo history shifts its k entries |

The code uses fixed-size storage instead of dynamic memory allocation to conserve SRAM. Sorting uses an index array, so the original chronological data remains available for graphing. The queue retains up to four session summaries; the undo stack retains up to six operations. Only the latest session's detailed measurements are retained. The heap ranks stored samples, while summary maxima are updated from the more frequent sensor readings.

## How to compile and upload

1. Install [Arduino IDE](https://www.arduino.cc/en/software).
2. Download or clone this repository. If downloading a ZIP, extract it first.
3. Open `PhysicsBallNano/PhysicsBallNano.ino` in Arduino IDE. Keep the sketch inside its matching `PhysicsBallNano` folder.
4. In Boards Manager, install **Arduino AVR Boards** if it is not already installed.
5. In Library Manager, search for and install **U8g2** by olikraus. `Wire.h` and the other standard headers are included with the AVR environment; no separate MPU6050 library is required.
6. Connect the Arduino Nano to the computer using a USB data cable.
7. Select **Tools > Board > Arduino AVR Boards > Arduino Nano**.
8. Select **Tools > Processor > ATmega328P** and the correct **Tools > Port**. If upload fails because of the bootloader, try **ATmega328P (Old Bootloader)**.
9. Click **Verify** to compile, then **Upload** to program the board.
10. Open Serial Monitor at **115200 baud**, with the line ending set to **Newline**, to access the analytics commands.

## How to use the device

1. Power the device and wait for the Ready screen.
2. Press the button and keep the ball stationary during calibration.
3. Move the ball when the Measuring screen appears. The display shows elapsed time, estimated speed, and acceleration magnitude.
4. Press the button again to stop recording. The results screen displays the session statistics.
5. Press again to view the speed graph (labeled Velocity Graph on the display).
6. Press again to return to Ready and prepare for another trial.

Recording also stops automatically when the measurement storage fills or the 20-second time limit is reached. Use the Serial Monitor command `d` to remove an older session if the session queue is full.

## Serial Monitor commands

| Command | Description |
| --- | --- |
| `h` | Show command help |
| `r` | Simulate a button press |
| `p` | Print measurements in chronological order (CSV format) |
| `v` | Sort and print records by speed |
| `a` | Sort and print records by acceleration |
| `l v 1.25` | Linear search for a speed of 1.25 m/s |
| `b v 1.25` | Binary search for a speed of 1.25 m/s |
| `l a 2.50` | Linear search for an acceleration of 2.50 m/s² |
| `b a 2.50` | Binary search for an acceleration of 2.50 m/s² |
| `b t 0.400` | Binary search for a timestamp of 0.400 seconds |
| `t` | Print up to five highest stored acceleration events |
| `q` | Display the session queue |
| `d` | Dequeue the oldest session |
| `u` | Undo the latest queue operation |
| `s` | Display the latest session summary |

Searches require an exact stored value (speed and acceleration rounded to two decimal places, timestamps to milliseconds). Use `p` first to choose an existing value. Analytics commands are available outside active recording.

## Prototype and sample outputs

The following photographs show the physical prototype and its display screens. They document the prototype; the numerical readings are not hardcoded into the supplied sketch.

| Ready | Measuring | Results | Velocity graph |
| --- | --- | --- | --- |
| ![Ready screen](images/ready.webp) | ![Live readings](images/measuring.webp) | ![Results screen](images/results.webp) | ![Velocity graph](images/velocity-graph.webp) |

<img src="images/prototype.jpeg" alt="Completed motion tracking ball" width="320">

Example readings from the photographed results screen:

| Measurement | Value |
| --- | ---: |
| Recording time | 13.27 s |
| Minimum speed | 0.00 m/s |
| Maximum speed | 3.73 m/s |
| Maximum acceleration | 33.24 m/s² |
| Average acceleration | 0.94 m/s² |

## Limitations and testing

- Speed is estimated by integrating acceleration after gravity compensation. Sensor noise, rotation, and integration drift can affect accuracy. The display uses the word velocity, but the values are speed (velocity magnitude).
- The stationary detection is approximate and can mistake constant-velocity motion for rest.
- The sketch stores up to 48 detailed records, roughly every 400 ms, and targets sensor updates every 25 ms. Timing can vary during display updates.
- Session history is stored in RAM and is lost when power is removed.
- The supplied sketch still requires verification in Arduino IDE and testing on the physical hardware. The photos show the prototype, not an independently verified run of this exact sketch.

## Team members and contributions

- **Abir Islam Mishad** — Hardware integration, motion measurements, prototype development, and hardware testing.
- **Farhadul Islam Shanto** — Data structures and algorithms, data processing, session management, and software testing.
- **Shared work** — Project planning, system integration, debugging, testing, and documentation.

*The individual contribution descriptions are proposed and should be confirmed by both team members before submission.*

## Project files

```text
PhysicsBallNano/
  PhysicsBallNano.ino
images/
  ready.webp
  measuring.webp
  results.webp
  velocity-graph.webp
  prototype.jpeg
README.md
```
