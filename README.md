<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="./docs/vayu.png">
  <img src="./docs/vayu.gif" width="100%" alt="VAYU-32 — Flight Data Logger. A powered paraglider crosses a mountain lake at sunset while a cat watches from the ridge.">
</picture>

<p align="center"><strong>ESP32 altimeter and flight data logger for powered paragliders</strong></p>
<p align="center">
  <a href="./EnvironmentLogger/EnvironmentLogger.ino">Arduino sketch</a>
  &nbsp; · &nbsp; <a href="./docs/EL-01-Rev-B.png">Full-size circuit diagram</a>
  &nbsp; · &nbsp; <a href="#setup">Setup</a>
  &nbsp; · &nbsp; <a href="#record-a-run">Record a run</a>
</p>

VAYU-32 displays relative altitude, air temperature, humidity and probe temperature on a 20 × 4 LCD. A second screen shows motion, roll and pitch. The ESP32 records both data streams on a microSD card using the same clock.

| Log file | Target rate | Measurements |
| --- | ---: | --- |
| `LOG####.CSV` | 2.5 Hz | Pressure, relative altitude, air temperature, humidity and Type K probe temperature |
| `IMU####.CSV` | 200 Hz | Three-axis acceleration, three-axis angular velocity, roll and pitch |

## Circuit diagram

[![EL-01 Rev B showing the DOIT ESP32 DEVKIT V1 wired to the BMP581, SHT45, MAX31856, MPU6050 or MPU6500, LCD, microSD card and status LEDs](./docs/EL-01-Rev-B.png)](./docs/EL-01-Rev-B.png)

*EL-01 Rev B.* The drawing is labelled v8.6. Firmware v8.7 keeps all 16 GPIO assignments and adds relative altitude, roll and pitch to the logs.

The drawing omits the LCD and microSD power connections and the LED series resistors. Use a common ground, check each module’s supply rating and keep ESP32 signals at 3.3 V. If the LCD backpack pulls SDA and SCL up to 5 V, use a bidirectional I²C level shifter.

## Setup

1. [Download the project](https://github.com/RonitMehta08/VAYU-32/archive/refs/heads/main.zip), extract it and open [EnvironmentLogger.ino](./EnvironmentLogger/EnvironmentLogger.ino) in Arduino IDE.
2. In Boards Manager, install **esp32 by Espressif Systems** and select **DOIT ESP32 DEVKIT V1**.
3. Install the four libraries below through Library Manager. The sketch includes the drivers for the motion sensor, thermocouple interface and LCD.
4. Insert a FAT32 microSD card, select the board’s port and upload the sketch.

| Build dependency | Version |
| --- | --- |
| ESP32 Arduino core | 3.3.4 |
| SdFat | 2.3.0 |
| Sensirion Core | 0.7.3 |
| Sensirion I2C SHT4x | 1.1.2 |
| SparkFun BMP581 Arduino Library | 1.0.1 |

To compile with Arduino CLI after installing the dependencies, run this command from the project root.

```sh
arduino-cli compile --fqbn esp32:esp32:esp32doit-devkit-v1 EnvironmentLogger
```

## Record a run

1. **Set the reference height.** Start the ESP32 at the desired zero point. The first valid BMP581 pressure reading sets the altitude reference for that run. The LCD shows height relative to this point in feet.
2. **Check recording.** Open Serial Monitor at **115200 baud**. The `# RUN` lines show the environmental and motion row counts under `N` and `IMU`. Look for increasing counts and zero values for `drops` and `uncertain`.
3. **Close the files.** Send `s` in Serial Monitor. Wait for `# Card closed` or `SD:STP` before removing the card or disconnecting power.

Files with the same four-digit number belong to the same run. Both timestamps start at ESP32 boot. Divide `elapsed_us` in the motion log by 1,000 to compare it with `elapsed_ms` in the environmental log. At the target rates, about 80 motion samples fall between consecutive environmental readings.
