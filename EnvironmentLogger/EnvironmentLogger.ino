#include <Arduino.h>
#include <SdFat.h>
#include <SensirionI2cSht4x.h>
#include <SPI.h>
#include <Wire.h>
#include <atomic>
#include <driver/gpio.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

// Set to 0 to run without the pressure sensor.
#ifndef ENABLE_BMP581
#define ENABLE_BMP581 1
#endif
#if ENABLE_BMP581
#include <SparkFun_BMP581_Arduino_Library.h>
#endif

// Set to 0 to test the logger without LCD I2C transactions.
#ifndef ENABLE_LCD
#define ENABLE_LCD 1
#endif

#if !CONFIG_IDF_TARGET_ESP32
#error Select DOIT ESP32 DEVKIT V1.
#endif

// HD44780-compatible 20x4 display with the common PCF8574 backpack pin mapping.
class LoggerLcd {
 public:
  static constexpr uint8_t columns = 20;
  static constexpr uint8_t rows = 4;

  explicit LoggerLcd(TwoWire& bus) : bus_(bus) {}

  uint8_t address() const { return address_; }

  bool begin() {
    constexpr uint8_t addresses[] = {0x27, 0x3F};
    for (uint8_t candidate : addresses) {
      bus_.beginTransmission(candidate);
      const uint8_t status = bus_.endTransmission();
      if (status == 0) {
        address_ = candidate;
        return initialize();
      }
      if (status != 2) return false;
    }
    return false;
  }

  bool writeRow(uint8_t row, const char* text) {
    constexpr uint8_t offsets[] = {0x00, 0x40, 0x14, 0x54};
    // Cursor command plus 20 characters, within the ESP32 Wire buffer of 128 bytes.
    uint8_t data[(columns + 1) * bytesPerCharacter];
    encodeByte(data, 0x80 | offsets[row], 0);
    for (uint8_t col = 0; col < columns; ++col) {
      encodeByte(data + (col + 1) * bytesPerCharacter, text[col], registerSelect);
    }
    return transmit(data, sizeof(data));
  }

 private:
  static constexpr uint8_t registerSelect = 0x01, enable = 0x04, backlight = 0x08;
  static constexpr size_t bytesPerCharacter = 6;

  TwoWire& bus_;
  uint8_t address_ = 0;

  bool transmit(const uint8_t* data, size_t size) {
    bus_.beginTransmission(address_);
    const size_t buffered = bus_.write(data, size);
    const uint8_t status = bus_.endTransmission();
    return buffered == size && status == 0;
  }

  static void encodeNibble(uint8_t* data, uint8_t nibble) {
    const uint8_t output = nibble | backlight;
    data[0] = output;
    data[1] = output | enable;
    data[2] = output;
  }

  static void encodeByte(uint8_t* data, uint8_t value, uint8_t mode) {
    encodeNibble(data, (value & 0xF0) | mode);
    encodeNibble(data + 3, ((value << 4) & 0xF0) | mode);
  }

  bool sendNibble(uint8_t value) {
    uint8_t data[3];
    encodeNibble(data, value);
    return transmit(data, sizeof(data));
  }

  bool command(uint8_t value) {
    uint8_t data[bytesPerCharacter];
    encodeByte(data, value, 0);
    return transmit(data, sizeof(data));
  }

  bool initialize() {
    // Resynchronize the HD44780 even if it was already powered in 4-bit mode.
    delay(50);
    if (!transmit(&backlight, 1) || !sendNibble(0x30)) return false;
    delay(5);
    if (!sendNibble(0x30)) return false;
    delayMicroseconds(150);
    if (!sendNibble(0x30)) return false;
    delayMicroseconds(150);
    if (!sendNibble(0x20) || !command(0x28) || !command(0x08) || !command(0x01)) return false;
    delay(3);
    // Increment the cursor automatically and enable the display with no cursor.
    return command(0x06) && command(0x0C);
  }
};

// DOIT ESP32 DEVKIT V1 (ESP32-WROOM). Keep SD CS off the strapping pins.
#if ENABLE_BMP581
constexpr int pressureSda = 16, pressureScl = 17;
#endif
constexpr int motionSda = 4, motionScl = 5;
constexpr int humiditySda = 21, humidityScl = 22;
TwoWire& humidityBus = Wire;
constexpr int sdSck = 18, sdMiso = 19, sdMosi = 23, sdCs = 27;
constexpr int greenLed = 25, redLed = 26;
// Separate HSPI bus. The SD writer owns VSPI even during card retries.
constexpr int tcSck = 14, tcMiso = 34, tcMosi = 13, tcCs = 33;

constexpr uint32_t samplePeriodMs = 400, retryMs = 3000, syncPeriodMs = 5000;
constexpr uint32_t lcdRefreshMs = 1000, lcdIdleBudgetMs = 120;
constexpr uint32_t shtRetryDelayMs = 12, shtRestartIntervalMs = 1000;
constexpr uint32_t lcdShtHoldMs = 2000;
constexpr unsigned lcdSummarySeconds = 16, lcdAxesSeconds = 3;
std::atomic<uint32_t> stoppedAtSeconds{0};
constexpr unsigned shtFailuresBeforeRestart = 2;
static_assert(samplePeriodMs >= 300 && samplePeriodMs <= 500, "Choose 300 to 500 ms");
constexpr uint32_t i2cHz = 100000;
constexpr uint8_t shtAddress = SHT45_I2C_ADDR_44;
constexpr unsigned sdClockMHz = 1;  // Match the SD write probe for bench wiring.
constexpr bool printSamplesToSerial = false;  // Enable wired sample output for bench debugging.

struct Sample {
  uint64_t elapsedMs;
  float temperatureC;
  float humidityPct;
  float pressurePa;
  float relativeAltitudeFt;
  float tcC;
  bool shtOk;
  bool bmpOk;
  bool tcOk;
  uint8_t tcFault;
};

const char csvHeader[] =
    "seq,elapsed_ms,temp_c,rh_pct,pressure_pa,sht_ok,bmp_ok,queue_drops_total,"
    "sd_uncertain_rows_total,reset_reason,period_ms,tc_c,tc_ok,tc_fault,relative_altitude_ft\n";

constexpr int16_t noAngle = INT16_MIN;
struct MotionSample {
  uint64_t elapsedUs;
  uint32_t sequence;
  uint32_t segment;
  int16_t ax, ay, az, gx, gy, gz;
  int16_t rollCdeg = noAngle, pitchCdeg = noAngle;  // Hundredths of a degree.
};

const char motionHeader[] =
    "seq,elapsed_us,segment,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,roll_deg,pitch_deg\n";
constexpr float accelCountsPerG = 8192.0f;  // ±4 g
constexpr float gyroCountsPerDps = 65.5f;   // ±500 degrees/s
QueueHandle_t motionSamples;
std::atomic<uint32_t> motionDrops{0};
std::atomic<bool> acquisitionStopped{false};
std::atomic<bool> motionStopped{false};
constexpr size_t motionQueueSize = 1024;
uint64_t uptimeMs();
std::atomic<uint32_t> uncertainMotionRows{0};

enum class StorageState : uint8_t { Starting, Waiting, Logging, Stopped };

// Each sensor has its own pins. No shared Wire lock or unbounded SCL wait.
template<int sda, int scl>
class SoftI2c {
 public:
  bool begin(const char* name) {
    pinMode(sda, OUTPUT_OPEN_DRAIN | PULLUP);
    pinMode(scl, OUTPUT_OPEN_DRAIN | PULLUP);
    digitalWrite(sda, HIGH);
    digitalWrite(scl, HIGH);
    delayMicroseconds(50);
    Serial.printf("# %s bus SDA%d=%d SCL%d=%d\n", name, sda, digitalRead(sda), scl, digitalRead(scl));
    if (!digitalRead(scl)) return false;

    // Clock out an unfinished byte if the module held SDA across a reset.
    for (int i = 0; i < 9 && !digitalRead(sda); ++i) {
      digitalWrite(scl, LOW);
      delayMicroseconds(5);
      if (!raiseClock()) return false;
    }
    if (!digitalRead(sda)) return false;
    digitalWrite(scl, LOW);
    delayMicroseconds(5);
    const bool independent = digitalRead(sda);
    if (!independent) Serial.printf("# %s SDA follows SCL. Check for a bridge.\n", name);
    return stop() && independent;
  }

  bool write(uint8_t address, uint8_t reg, uint8_t value) {
    return writeBytes(address, reg, &value, 1);
  }

  bool writeBytes(uint8_t address, uint8_t reg, const uint8_t* data, size_t count) {
    bool ok = start(address, false) && sendByte(reg);
    for (size_t i = 0; ok && i < count; ++i) ok = sendByte(data[i]);
    return stop() && ok;
  }

  bool read(uint8_t address, uint8_t reg, uint8_t* data, size_t count) {
    bool ok = start(address, false) && sendByte(reg) && start(address, true);
    for (size_t i = 0; ok && i < count; ++i) {
      uint8_t value = 0;
      for (int bit = 0; bit < 8; ++bit) {
        bool high;
        if (!clockBit(true, high)) {
          ok = false;
          break;
        }
        value = (value << 1) | (high ? 1 : 0);
      }
      if (!ok) break;
      data[i] = value;
      bool ignored;
      ok = clockBit(i + 1 == count, ignored);  // NACK the last byte.
    }
    return stop() && ok;
  }

 private:
  static bool raiseClock() {
    digitalWrite(scl, HIGH);
    const uint32_t startUs = micros();
    while (!digitalRead(scl)) {
      if (micros() - startUs >= 1000) return false;
    }
    delayMicroseconds(5);
    return true;
  }

  static bool clockBit(bool releaseData, bool& high) {
    digitalWrite(sda, releaseData ? HIGH : LOW);
    delayMicroseconds(5);
    if (!raiseClock()) return false;
    high = digitalRead(sda);
    digitalWrite(scl, LOW);
    return true;
  }

  static bool sendByte(uint8_t value) {
    bool high;
    for (uint8_t mask = 0x80; mask; mask >>= 1) {
      if (!clockBit(value & mask, high)) return false;
    }
    return clockBit(true, high) && !high;
  }

  static bool start(uint8_t address, bool reading) {
    digitalWrite(sda, HIGH);
    delayMicroseconds(5);
    if (!raiseClock() || !digitalRead(sda)) return false;
    digitalWrite(sda, LOW);
    delayMicroseconds(5);
    digitalWrite(scl, LOW);
    return sendByte((address << 1) | (reading ? 1 : 0));
  }

  static bool stop() {
    digitalWrite(scl, LOW);
    digitalWrite(sda, LOW);
    delayMicroseconds(5);
    const bool raised = raiseClock();
    digitalWrite(sda, HIGH);
    delayMicroseconds(5);
    return raised && digitalRead(sda);
  }
};

// Track the direction of up in sensor coordinates. Gyro integration follows
// turns between samples, while near-1 g measurements correct long-term drift.
class TiltEstimator {
 public:
  void update(MotionSample& frame, float magnitude, uint64_t previousUs) {
    const uint64_t us = frame.elapsedUs;
    if (!previousUs || us - previousUs > 100000 || us - lastGravityUs_ > 1000000) {
      lastGravityUs_ = 0;
    }
    const bool nearGravity = magnitude >= 0.85f * accelCountsPerG &&
                             magnitude <= 1.15f * accelCountsPerG;
    if (!lastGravityUs_) {
      if (!nearGravity) return;
      x_ = frame.ax / magnitude;
      y_ = frame.ay / magnitude;
      z_ = frame.az / magnitude;
    } else {
      const float dt = (us - previousUs) * 1e-6f;
      const float scale = dt * DEG_TO_RAD / gyroCountsPerDps;
      const float dx = (y_ * frame.gz - z_ * frame.gy) * scale;
      const float dy = (z_ * frame.gx - x_ * frame.gz) * scale;
      const float dz = (x_ * frame.gy - y_ * frame.gx) * scale;
      x_ += dx;
      y_ += dy;
      z_ += dz;
      if (nearGravity) {
        const float weight = dt / (0.5f + dt);
        x_ += weight * (frame.ax / magnitude - x_);
        y_ += weight * (frame.ay / magnitude - y_);
        z_ += weight * (frame.az / magnitude - z_);
      }
      const float norm = sqrtf(x_*x_ + y_*y_ + z_*z_);
      x_ /= norm;
      y_ /= norm;
      z_ /= norm;
    }
    if (nearGravity) lastGravityUs_ = us;
    const float yz = sqrtf(y_*y_ + z_*z_);
    // Roll is undefined when the X axis points straight up or down.
    if (yz > 0.01f) frame.rollCdeg = lroundf(atan2f(y_, z_) * RAD_TO_DEG * 100);
    frame.pitchCdeg = lroundf(atan2f(-x_, yz) * RAD_TO_DEG * 100);
  }

 private:
  float x_ = 0, y_ = 0, z_ = 0;
  uint64_t lastGravityUs_ = 0;
};

class MpuImu {
 public:
  // Only the motion task touches the bus and driver state. The LCD reads a snapshot.
  uint32_t ageMs() const {
    const uint32_t last = lastFrameMs_.load();
    return uint32_t(uptimeMs()) - last;
  }
  bool ready() const { return milliG_.load() >= 0 && ageMs() <= 250; }
  const char* status() const {
    if (milliG_.load() < 0) return "waiting";
    return ageMs() <= 250 ? "OK" : "STALE";
  }
  int milliG() const { return ready() ? milliG_.load() : -1; }

  MotionSample lcdSample() {
    portENTER_CRITICAL(&lcdLock_);
    const MotionSample sample = lcdSample_;
    portEXIT_CRITICAL(&lcdLock_);
    return sample;
  }

  void run() {
    unsigned fifoFailures = 0;
    while (!acquisitionStopped.load()) {
      const bool direct = fifoFailures >= 2;
      bool configuringFifo = false;
      if (!begin(direct, configuringFifo)) {
        if (configuringFifo && ++fifoFailures == 2) {
          Serial.println("# MPU FIFO setup failed twice. Switching to live registers.");
        }
        for (uint32_t waited = 0; waited < retryMs && !acquisitionStopped.load(); waited += 50) {
          delay(50);
        }
        continue;
      }
      ++segment_;
      lastUs_ = 0;
      const uint32_t initialSequence = sequence_;
      uint64_t lastDataMs = uptimeMs();
      while (!acquisitionStopped.load()) {
        const uint32_t previous = sequence_;
        if (!(direct ? readLive() : drain())) break;
        const uint64_t now = uptimeMs();
        if (sequence_ != previous) lastDataMs = now;
        if (now - lastDataMs > 150) {
          Serial.printf("# MPU no new %s samples for 150 ms.\n", direct ? "live" : "FIFO");
          break;
        }
        // Yield even during catch-up. Live mode polls the data-ready flag.
        delay(direct ? 1 : 15);
      }
      if (!direct) {
        const bool frozen = writeReg(0x23, 0);
        if (acquisitionStopped.load() && (!frozen || !drain())) {
          Serial.println("# MPU final FIFO read failed.");
        }
        writeReg(0x6A, 0);
      }
      milliG_.store(-1);
      if (acquisitionStopped.load()) break;
      if (!direct) {
        if (sequence_ - initialSequence >= 1000) fifoFailures = 0;
        if (++fifoFailures == 2) Serial.println("# MPU switching to live registers. Check sample intervals.");
      }
      delay(100);
    }
  }

 private:
  static constexpr uint32_t periodUs = 5000;
  static constexpr size_t frameSize = 12;
  static constexpr uint8_t id6050 = 0x68, id6500 = 0x70;
  uint8_t address_ = 0, chipId_ = 0;
  uint64_t lastUs_ = 0;
  uint32_t sequence_ = 0, segment_ = 0;
  portMUX_TYPE lcdLock_ = portMUX_INITIALIZER_UNLOCKED;
  MotionSample lcdSample_{};
  TiltEstimator tilt_;
  std::atomic<int> milliG_{-1};
  std::atomic<uint32_t> lastFrameMs_{0};
  SoftI2c<motionSda, motionScl> bus_;

  bool writeReg(uint8_t reg, uint8_t value) {
    if (bus_.write(address_, reg, value)) return true;
    Serial.printf("# MPU write failed at register 0x%02X.\n", reg);
    return false;
  }

  bool readRegs(uint8_t reg, uint8_t* data, size_t count) {
    if (bus_.read(address_, reg, data, count)) return true;
    Serial.printf("# MPU read failed at register 0x%02X (%u bytes).\n", reg, unsigned(count));
    return false;
  }

  bool begin(bool direct, bool& configuringFifo) {
    if (!bus_.begin("MPU")) {
      Serial.println("# MPU bus line test failed on GPIO4/5.");
      return false;
    }
    for (address_ = 0x68; address_ <= 0x69; ++address_) {
      uint8_t id;
      if (!readRegs(0x75, &id, 1)) continue;
      Serial.printf("# MPU 0x%02X WHO_AM_I=0x%02X\n", address_, id);
      if (id != id6050 && id != id6500) continue;
      chipId_ = id;
      // EN restarts the ESP32 while the sensor can still be filling its old FIFO.
      if (!writeReg(0x6B, 0x80)) return false;
      delay(120);
      if (!writeReg(0x6B, 1) || !writeReg(0x6C, 0)) return false;
      delay(100);
      if (acquisitionStopped.load()) return false;
      // 1 kHz / 5, roughly 20 Hz filters, +/-4 g, +/-500 dps.
      if (!writeReg(0x1A, 4) || !writeReg(0x19, 4) ||
          !writeReg(0x1B, 0x08) || !writeReg(0x1C, 0x08) ||
          (chipId_ == id6500 && !writeReg(0x1D, 4))) return false;
      if (direct) return writeReg(0x38, 1);
      configuringFifo = true;
      if (!writeReg(0x23, 0) || !writeReg(0x6A, 0) || !writeReg(0x6A, 0x04)) return false;
      delay(2);
      uint8_t staleStatus;
      return readRegs(0x3A, &staleStatus, 1) && writeReg(0x38, 0x10) &&
             writeReg(0x6A, 0x40) && writeReg(0x23, 0x78);
    }
    Serial.println("# MPU identification failed. Retrying.");
    return false;
  }

  static int16_t signedWord(const uint8_t* bytes) {
    return static_cast<int16_t>((bytes[0] << 8) | bytes[1]);
  }

  void enqueue(uint64_t us, const uint8_t* accel, const uint8_t* gyro, bool direct) {
    const bool first = lastUs_ == 0;
    MotionSample sample{us, ++sequence_, segment_,
                        signedWord(accel), signedWord(accel+2), signedWord(accel+4),
                        signedWord(gyro), signedWord(gyro+2), signedWord(gyro+4)};
    const float x = sample.ax, y = sample.ay, z = sample.az;
    const float magnitude = sqrtf(x*x + y*y + z*z);
    tilt_.update(sample, magnitude, lastUs_);
    lastUs_ = us;
    // Keep the six axes and tilt from one frame without consuming the SD queue.
    if (ENABLE_LCD) {
      portENTER_CRITICAL(&lcdLock_);
      lcdSample_ = sample;
      portEXIT_CRITICAL(&lcdLock_);
    }
    lastFrameMs_.store(uint32_t(us / 1000));
    milliG_.store(lroundf(magnitude * 1000 / accelCountsPerG));
    if (xQueueSend(motionSamples, &sample, 0) != pdPASS) ++motionDrops;
    if (first) {
      Serial.printf("# %s ready at 0x%02X, %s, 200 Hz target, +/-4 g, +/-500 dps.\n",
                    chipId_ == id6500 ? "MPU6500" : "MPU6050", address_, direct ? "live" : "FIFO");
    }
  }

  bool readLive() {
    uint8_t status, raw[14];
    if (!readRegs(0x3A, &status, 1)) return false;
    if (!(status & 1)) return true;
    const uint64_t us = esp_timer_get_time();
    if (!readRegs(0x3B, raw, sizeof(raw))) return false;
    // The two temperature bytes between accel and gyro are absent from our FIFO.
    enqueue(us, raw, raw + 8, true);
    return true;
  }

  bool drain() {
    uint8_t status, count[2];
    if (!readRegs(0x3A, &status, 1) || !readRegs(0x72, count, 2)) return false;
    const uint64_t observedUs = esp_timer_get_time();
    const size_t bytes = (count[0] << 8) | count[1];
    const size_t fifoCapacity = chipId_ == id6500 ? 512 : 1024;
    if ((status & 0x10) || bytes >= fifoCapacity) {
      Serial.printf("# MPU FIFO overflow or invalid count. status=0x%02X bytes=%u\n", status, unsigned(bytes));
      return false;
    }
    size_t frames = bytes / frameSize;
    if (!frames) return true;
    // The FIFO has no timestamps. Keep nominal spacing within each batch.
    const uint64_t span = (frames - 1) * periodUs;
    if (observedUs < span + periodUs) {
      Serial.println("# MPU FIFO count exceeds elapsed time.");
      return false;
    }
    const uint64_t latestStart = observedUs - span;
    uint64_t firstUs = lastUs_ ? lastUs_ + periodUs : latestStart - periodUs / 2;
    firstUs = constrain(firstUs, latestStart - periodUs, latestStart);
    if (firstUs <= lastUs_) {
      Serial.println("# MPU FIFO samples overlap previous timestamps.");
      return false;
    }
    uint8_t buffer[10 * frameSize];
    while (frames) {
      const size_t batch = min(frames, sizeof(buffer) / frameSize);
      if (!readRegs(0x74, buffer, batch * frameSize)) return false;
      for (size_t i = 0; i < batch; ++i) {
        const uint8_t* p = buffer + i * frameSize;
        enqueue(firstUs, p, p + 6, false);
        firstUs += periodUs;
      }
      frames -= batch;
    }
    return true;
  }
};

// MAX31856 one-shot mode checks for an open thermocouple on every conversion.
// Each conversion runs between sample slots without blocking the loop.
class Max31856 {
 public:
  void begin() {
    pinMode(tcCs, OUTPUT);
    digitalWrite(tcCs, HIGH);
    busReady_ = bus_.begin(tcSck, tcMiso, tcMosi, tcCs);
    if (!busReady_) {
      bus_.end();
      Serial.println("# MAX31856 HSPI initialization failed.");
      return;
    }
    trigger();
  }

  void read(Sample& sample) {
    if (!busReady_) {
      begin();
      return;
    }

    // Read CR0 through SR in one burst. Accept only a confirmed, completed
    // one-shot, never a power-on zero or a previous result after an SPI error.
    uint8_t reg[16];
    readRegisters(reg, sizeof(reg));
    if (pending_ && (reg[0] & ~oneShot) == config && reg[1] == typeK && reg[2] == 0) {
      // An input voltage fault can suspend conversion with 1SHOT still set.
      sample.tcFault = reg[0x0F];
      if (!(reg[0] & oneShot) && !sample.tcFault) {
        // LTCBH..LTCBL hold a signed 19-bit value in bits 23:5.
        int32_t counts = (reg[0x0C] << 11) | (reg[0x0D] << 3) | (reg[0x0E] >> 5);
        if (counts & 0x40000) counts -= 0x80000;
        sample.tcC = counts / 128.0f;
        sample.tcOk = sample.tcC >= -200 && sample.tcC <= 1372;
      }
    }
    trigger();
  }

 private:
  static constexpr uint8_t config = 0x10 | 0x01;  // Open check, internal CJ, 50 Hz.
  static constexpr uint8_t oneShot = 0x40, typeK = 0x03;
  SPIClass bus_{HSPI};
  bool busReady_ = false, pending_ = false;

  void select(uint8_t address) {
    bus_.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    digitalWrite(tcCs, LOW);
    bus_.transfer(address);
  }

  void deselect() {
    digitalWrite(tcCs, HIGH);
    bus_.endTransaction();
  }

  void readRegisters(uint8_t* data, size_t size) {
    select(0x00);
    for (size_t i = 0; i < size; ++i) data[i] = bus_.transfer(0);
    deselect();
  }

  void trigger() {
    // CS rising starts the conversion after CR0, CR1 and MASK are set.
    // Reapply the settings so a power-cycled module recovers automatically.
    select(0x80);
    bus_.transfer(config | oneShot);
    bus_.transfer(typeK);
    bus_.transfer(0x00);
    deselect();
    uint8_t cr0;
    readRegisters(&cr0, 1);
    pending_ = cr0 == (config | oneShot);
  }
};

SensirionI2cSht4x humiditySensor;
MpuImu motion;
Max31856 thermocouple;
LoggerLcd lcd(humidityBus);
SdFat32 card;
File32 logFile, motionFile;
QueueHandle_t samples;

std::atomic<StorageState> storageState{StorageState::Starting};
std::atomic<const char*> sdStage{"start"}, loopStage{"setup"};
std::atomic<uint32_t> lastLoopMs{0};
std::atomic<bool> postingSample{false};
std::atomic<uint32_t> syncedMotion{0};
std::atomic<uint32_t> queueDrops{0};
std::atomic<uint32_t> uncertainRows{0};
std::atomic<uint32_t> syncedRows{0};

unsigned resetReason;
bool humidityBusReady = false;
bool shtOnline = false;
unsigned consecutiveShtFailures = 0;
uint64_t nextShtRestart = 0, nextSample = 0;
std::atomic<const char*> bmpStage{"off"};
std::atomic<uint32_t> pressureTimeouts{0};
#if ENABLE_BMP581
constexpr uint32_t pressureBudgetMs = 30;
struct PressureReply {
  uint64_t slot;
  float pa;
  bool valid;
};
QueueHandle_t pressureRequests, pressureReplies;
#endif
int nextLogNumber = 1;

uint64_t uptimeMs() {
  return static_cast<uint64_t>(esp_timer_get_time()) / 1000;
}

#if ENABLE_BMP581
// Keep the Bosch compensation and configuration API from the installed
// SparkFun library. Use bounded GPIO transfers for both setup and reads.
class PressureDevice {
 public:
  bool begin() {
    if (!bus_.begin("BMP581")) return false;
    dev_ = {};
    dev_.intf = BMP5_I2C_INTF;
    dev_.intf_ptr = this;
    dev_.read = readRegisters;
    dev_.write = writeRegisters;
    dev_.delay_us = waitUs;
    for (uint8_t address : {BMP581_I2C_ADDRESS_DEFAULT, BMP581_I2C_ADDRESS_SECONDARY}) {
      address_ = address;
      if (bmp5_soft_reset(&dev_) != BMP5_OK || bmp5_init(&dev_) != BMP5_OK) continue;
      config_.press_en = BMP5_ENABLE;
      config_.odr = BMP5_ODR_20_HZ;
      config_.osr_t = BMP5_OVERSAMPLING_2X;
      config_.osr_p = BMP5_OVERSAMPLING_32X;
      struct bmp5_int_source_select sources{};
      sources.drdy_en = BMP5_ENABLE;
      bmp5_osr_odr_eff effective{};
      if (bmp5_set_power_mode(BMP5_POWERMODE_STANDBY, &dev_) == BMP5_OK &&
          bmp5_set_osr_odr_press_config(&config_, &dev_) == BMP5_OK &&
          bmp5_configure_interrupt(BMP5_LATCHED, BMP5_ACTIVE_HIGH, BMP5_INTR_PUSH_PULL,
                                   BMP5_INTR_ENABLE, &dev_) == BMP5_OK &&
          bmp5_int_source_select(&sources, &dev_) == BMP5_OK &&
          bmp5_set_power_mode(BMP5_POWERMODE_NORMAL, &dev_) == BMP5_OK &&
          bmp5_get_osr_odr_eff(&effective, &dev_) == BMP5_OK &&
          effective.odr_is_valid && effective.osr_p_eff == config_.osr_p) {
        Serial.printf("# BMP581 ready at 0x%02X.\n", address);
        return true;
      }
    }
    Serial.println("# BMP581 initialization failed. Retrying.");
    return false;
  }

  bool sample(float& pa) {
    uint8_t status = 0;
    bmpStage.store("status");
    if (bmp5_get_interrupt_status(&status, &dev_) != BMP5_OK ||
        !(status & BMP5_INT_ASSERTED_DRDY)) return false;
    bmpStage.store("data");
    bmp5_sensor_data data{};
    if (bmp5_get_sensor_data(&data, &config_, &dev_) != BMP5_OK ||
        !isfinite(data.pressure) || data.pressure < 30000 || data.pressure > 125000) return false;
    pa = data.pressure;
    return true;
  }

 private:
  SoftI2c<pressureSda, pressureScl> bus_;
  uint8_t address_ = 0;
  bmp5_dev dev_{};
  bmp5_osr_odr_press_config config_{};

  static void waitUs(uint32_t us, void*) { delayMicroseconds(us); }

  static int8_t readRegisters(uint8_t reg, uint8_t* data, uint32_t len, void* context) {
    auto& self = *static_cast<PressureDevice*>(context);
    return self.bus_.read(self.address_, reg, data, len) ? BMP5_INTF_RET_SUCCESS : BMP5_E_COM_FAIL;
  }

  static int8_t writeRegisters(uint8_t reg, const uint8_t* data, uint32_t len, void* context) {
    auto& self = *static_cast<PressureDevice*>(context);
    return self.bus_.writeBytes(self.address_, reg, data, len) ? BMP5_INTF_RET_SUCCESS : BMP5_E_COM_FAIL;
  }
};

void pressureTask(void*) {
  PressureDevice device;
  unsigned failures = 0;
  while (!acquisitionStopped.load()) {
    bmpStage.store("init");
    if (!device.begin()) {
      bmpStage.store("retry");
      delay(retryMs);
      continue;
    }
    delay(60);  // One full conversion at 20 Hz.
    failures = 0;
    while (!acquisitionStopped.load()) {
      bmpStage.store("idle");
      uint64_t slot;
      if (xQueueReceive(pressureRequests, &slot, pdMS_TO_TICKS(100)) != pdPASS) continue;
      if (uptimeMs() - slot >= pressureBudgetMs) continue;
      PressureReply reply{slot, 0, false};
      reply.valid = device.sample(reply.pa);
      xQueueOverwrite(pressureReplies, &reply);
      if (reply.valid) {
        failures = 0;
      } else {
        Serial.printf("# BMP581 %s failed. SDA16=%d SCL17=%d\n", bmpStage.load(),
                      digitalRead(pressureSda), digitalRead(pressureScl));
        if (++failures >= 2) break;
      }
    }
  }
  bmpStage.store("stopped");
  vTaskDelete(nullptr);
}

void readPressure(Sample& sample) {
  // A blocked or missing pressure device must never hold up the logger.
  // Only a response for this exact slot can populate this CSV row.
  const uint64_t slot = sample.elapsedMs;
  xQueueOverwrite(pressureRequests, &slot);
  PressureReply reply{};
  for (;;) {
    const uint64_t age = uptimeMs() - slot;
    if (age >= pressureBudgetMs) break;
    if (xQueueReceive(pressureReplies, &reply, pdMS_TO_TICKS(pressureBudgetMs - age)) != pdPASS) break;
    if (reply.slot != slot) continue;
    if (reply.valid && uptimeMs() - slot <= pressureBudgetMs) {
      sample.pressurePa = reply.pa;
      // Keep the first valid pressure as zero, even across BMP581 retries.
      static const double referencePa = reply.pa;
      constexpr double metresPerFoot = 0.3048;
      sample.relativeAltitudeFt = (44330.0 / metresPerFoot) * (1.0 - pow(reply.pa / referencePa, 0.1903));
      sample.bmpOk = true;
    }
    return;
  }
  ++pressureTimeouts;
}
#endif

bool startHumidity() {
  humidityBus.end();
  humidityBusReady = humidityBus.begin(humiditySda, humidityScl, i2cHz);
  if (!humidityBusReady) {
    Serial.printf("# SHT45 I2C initialization failed on SDA GPIO%d, SCL GPIO%d.\n",
                  humiditySda, humidityScl);
    return false;
  }
  humidityBus.setTimeOut(30);

  humidityBus.beginTransmission(shtAddress);
  const unsigned probeStatus = humidityBus.endTransmission();
  if (probeStatus != 0) {
    const int sdaLevel = gpio_get_level(static_cast<gpio_num_t>(humiditySda));
    const int sclLevel = gpio_get_level(static_cast<gpio_num_t>(humidityScl));
    const char* reason = "bus error";
    if (probeStatus == 2) reason = "no ACK";
    if (probeStatus == 5) reason = "timeout";
    Serial.printf("# SHT45 I2C %s at 0x%02X (Wire status %u). After probe SDA GPIO%d=%d, SCL GPIO%d=%d.\n",
                  reason, static_cast<unsigned>(shtAddress), probeStatus,
                  humiditySda, sdaLevel, humidityScl, sclLevel);
    return false;
  }

  humiditySensor.begin(humidityBus, shtAddress);
  uint32_t serialNumber;
  const int16_t resetError = humiditySensor.softReset();
  const int16_t error = resetError ? resetError : humiditySensor.serialNumber(serialNumber);
  if (error != 0) {
    char detail[80];
    errorToString(static_cast<uint16_t>(error), detail, sizeof(detail));
    Serial.printf("# SHT45 answered at 0x%02X, but %s failed. %s\n",
                  static_cast<unsigned>(shtAddress), resetError ? "soft reset" : "serial-number read",
                  detail);
    return false;
  }
  Serial.printf("# SHT45 ready (serial %08lX).\n", static_cast<unsigned long>(serialNumber));
  return true;
}

bool readHumidity(Sample& sample) {
  constexpr unsigned attempts = 2;
  for (unsigned attempt = 1; attempt <= attempts; ++attempt) {
    float temperature = NAN, humidity = NAN;
    const int16_t error = humiditySensor.measureHighPrecision(temperature, humidity);
    if (error == 0 && isfinite(temperature) && temperature >= -40 && temperature <= 125 &&
        isfinite(humidity) && humidity >= -6 && humidity <= 119) {
      sample.temperatureC = temperature;
      // The SHT4x transfer function can exceed the physical 0 to 100% range.
      sample.humidityPct = constrain(humidity, 0.0f, 100.0f);
      return true;
    }

    char detail[80];
    if (error != 0) {
      errorToString(static_cast<uint16_t>(error), detail, sizeof(detail));
    } else {
      snprintf(detail, sizeof(detail), "Invalid result (T=%g C, RH=%g%%)", temperature, humidity);
    }
    Serial.printf("# SHT45 at %llu ms, attempt %u/%u, code 0x%04X. %s\n",
                  static_cast<unsigned long long>(sample.elapsedMs), attempt, attempts,
                  static_cast<unsigned>(static_cast<uint16_t>(error)), detail);
    // A failed write may still have started a conversion. Wait before issuing a fresh command.
    if (attempt < attempts) delay(shtRetryDelayMs);
  }
  return false;
}

Sample readSample(uint64_t now) {
  Sample result{};
  result.elapsedMs = now;
  loopStage.store("MAX31856");
  thermocouple.read(result);

#if ENABLE_BMP581
  loopStage.store("pressure-wait");
  readPressure(result);
#endif

  loopStage.store("SHT45");
  if (!shtOnline && now >= nextShtRestart) {
    shtOnline = startHumidity();
    nextShtRestart = uptimeMs() + shtRestartIntervalMs;
  }
  if (shtOnline) {
    result.shtOk = readHumidity(result);
    if (result.shtOk) {
      consecutiveShtFailures = 0;
    } else if (++consecutiveShtFailures >= shtFailuresBeforeRestart) {
      consecutiveShtFailures = 0;
      shtOnline = false;
      Serial.println("# SHT45 I2C restart scheduled after consecutive failed samples.");
    }
  }
  return result;
}

int formatMotion(const MotionSample& sample, char* row, size_t capacity) {
  char roll[9] = "", pitch[9] = "";
  if (sample.rollCdeg != noAngle) snprintf(roll, sizeof(roll), "%.2f", sample.rollCdeg / 100.0);
  if (sample.pitchCdeg != noAngle) snprintf(pitch, sizeof(pitch), "%.2f", sample.pitchCdeg / 100.0);
  return snprintf(row, capacity, "%lu,%llu,%lu,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%s,%s\n",
                  static_cast<unsigned long>(sample.sequence),
                  static_cast<unsigned long long>(sample.elapsedUs),
                  static_cast<unsigned long>(sample.segment),
                  sample.ax / accelCountsPerG, sample.ay / accelCountsPerG,
                  sample.az / accelCountsPerG, sample.gx / gyroCountsPerDps,
                  sample.gy / gyroCountsPerDps, sample.gz / gyroCountsPerDps, roll, pitch);
}

int formatSample(const Sample& sample, char* row, size_t capacity) {
  char temperature[16] = "", humidity[16] = "", pressure[16] = "", tc[16] = "", altitude[16] = "";
  if (sample.shtOk) {
    snprintf(temperature, sizeof(temperature), "%.2f", sample.temperatureC);
    snprintf(humidity, sizeof(humidity), "%.2f", sample.humidityPct);
  }
  if (sample.bmpOk) {
    snprintf(pressure, sizeof(pressure), "%.2f", sample.pressurePa);
    snprintf(altitude, sizeof(altitude), "%.2f", sample.relativeAltitudeFt);
  }
  if (sample.tcOk) snprintf(tc, sizeof(tc), "%.2f", sample.tcC);
  return snprintf(row, capacity, "%llu,%llu,%s,%s,%s,%u,%u,%lu,%lu,%u,%u,%s,%u,%u,%s\n",
                  static_cast<unsigned long long>(sample.elapsedMs / samplePeriodMs),
                  static_cast<unsigned long long>(sample.elapsedMs), temperature,
                  humidity, pressure, static_cast<unsigned>(sample.shtOk),
                  static_cast<unsigned>(sample.bmpOk), static_cast<unsigned long>(queueDrops.load()),
                  static_cast<unsigned long>(uncertainRows.load()), resetReason,
                  static_cast<unsigned>(samplePeriodMs), tc,
                  static_cast<unsigned>(sample.tcOk), static_cast<unsigned>(sample.tcFault), altitude);
}

void formatLcd(const Sample& sample, const Sample& lastGoodSht, uint64_t now,
               StorageState state, bool stopping,
               char (&lines)[LoggerLcd::rows][LoggerLcd::columns + 1]) {
  constexpr size_t lineSize = LoggerLcd::columns + 1;
  const bool showLastSht = !sample.shtOk && lastGoodSht.shtOk &&
                           now - lastGoodSht.elapsedMs < lcdShtHoldMs;
  if (sample.shtOk || showLastSht) {
    const Sample& displayed = showLastSht ? lastGoodSht : sample;
    snprintf(lines[1], lineSize, "T:%6.2fC RH:%5.1f%%%c", displayed.temperatureC,
             displayed.humidityPct, showLastSht ? '*' : ' ');
  } else {
    snprintf(lines[1], lineSize, "SHT45: %-13s", sample.elapsedMs ? "READ ERROR" : "WAITING");
  }
  char tc[9] = "--";
  if (sample.tcOk) {
    if (snprintf(tc, sizeof(tc), "%.2fC", sample.tcC) >= int(sizeof(tc))) {
      snprintf(tc, sizeof(tc), "%.1fC", sample.tcC);
    }
  } else if (sample.elapsedMs) {
    if (sample.tcFault & 0x01) {
      strcpy(tc, "OPEN");
    } else if (sample.tcFault) {
      snprintf(tc, sizeof(tc), "ERR 0x%02X", static_cast<unsigned>(sample.tcFault));
    } else {
      strcpy(tc, "NO DATA");
    }
  }
  const char* sdStatus = "INI";
  switch (state) {
    case StorageState::Starting: break;
    case StorageState::Waiting: sdStatus = "ERR"; break;
    case StorageState::Logging: sdStatus = stopping ? "SAV" : "REC"; break;
    case StorageState::Stopped: sdStatus = "STP"; break;
  }

  // Same origin as the CSV timestamps. Keep seconds visible on both pages.
  const uint32_t elapsed = stopping ? stoppedAtSeconds.load() : uint32_t(now / 1000);
  const unsigned seconds = min(elapsed, uint32_t(3599999));  // up to 999:59:59
  char timer[10];
  snprintf(timer, sizeof(timer), "%02u:%02u:%02u", seconds / 3600, seconds / 60 % 60, seconds % 60);
  const bool loss = motionDrops.load() || uncertainMotionRows.load() ||
                    queueDrops.load() || uncertainRows.load();
  const int milliG = motion.milliG();
  const bool axes = elapsed % (lcdSummarySeconds + lcdAxesSeconds) >= lcdSummarySeconds;
  if (axes && !stopping && state == StorageState::Logging && !loss && milliG >= 0) {
    const MotionSample frame = motion.lcdSample();
    const int16_t accel[] = {frame.ax, frame.ay, frame.az};
    const int16_t gyro[] = {frame.gx, frame.gy, frame.gz};
    char roll[5] = "--", pitch[5] = "--";
    if (frame.rollCdeg != noAngle) snprintf(roll, sizeof(roll), "%+ld", lroundf(frame.rollCdeg / 100.0f));
    if (frame.pitchCdeg != noAngle) snprintf(pitch, sizeof(pitch), "%+ld", lroundf(frame.pitchCdeg / 100.0f));
    // Each axis uses 14 columns, leaving six for tilt and SD status.
    // 0xDF is the degree symbol on the HD44780 A00 character ROM.
    char side[3][7];
    snprintf(side[0], sizeof(side[0]), "R%4s\xDF", roll);
    snprintf(side[1], sizeof(side[1]), "P%4s\xDF", pitch);
    snprintf(side[2], sizeof(side[2]), "SD:%s", sdStatus);
    for (int i = 0; i < 3; ++i) {
      snprintf(lines[i], lineSize, "%c%+5.2fg%+4.0f\xDF/s%s", 'X'+i,
               accel[i] / accelCountsPerG, gyro[i] / gyroCountsPerDps, side[i]);
    }
    snprintf(lines[3], lineSize, "ACC:%5.2fg %9s", milliG / 1000.0, timer);
    return;
  }

  if (sample.bmpOk) {
    const float feet = fabsf(sample.relativeAltitudeFt) < 0.05f ? 0 : sample.relativeAltitudeFt;
    snprintf(lines[0], lineSize, "REL ALT: %+8.1f ft", feet);
  } else {
    const char* status = !ENABLE_BMP581 ? "OFF" : sample.elapsedMs ? "NO DATA" : "WAIT";
    snprintf(lines[0], lineSize, "REL ALT: %11s", status);
  }
  snprintf(lines[2], lineSize, "Type K TC:  %8s", tc);
  if (stopping || state != StorageState::Logging) {
    snprintf(lines[3], lineSize, "SD:%s     %9s", sdStatus, timer);
  } else if (loss) {
    snprintf(lines[3], lineSize, "LOG LOSS   %9s", timer);
  } else if (milliG < 0) {
    snprintf(lines[3], lineSize, "ACC:NO DATA%9s", timer);
  } else {
    snprintf(lines[3], lineSize, "Uptime:    %9s", timer);
  }
}

void updateLcd(const Sample& sample, const Sample& lastGoodSht, StorageState state, bool stopping) {
  static bool ready = false;
  static uint64_t refreshAt = 0, retryAt = 0;
  static uint8_t row = LoggerLcd::rows;
  static StorageState lastState = StorageState::Starting;
  static bool lastStopping = false;
  static char frame[LoggerLcd::rows][LoggerLcd::columns + 1]{};
  static char shown[LoggerLcd::rows][LoggerLcd::columns + 1]{};

  // Own the shared bus in the acquisition loop and defer LCD work near a sample.
  const uint64_t now = uptimeMs();
  if (!humidityBusReady || (!stopping && now + lcdIdleBudgetMs >= nextSample)) return;
  if (!ready) {
    if (now < retryAt) return;
    ready = lcd.begin();
    retryAt = uptimeMs() + retryMs;
    if (!ready) return;
    Serial.printf("# LCD ready at 0x%02X.\n", static_cast<unsigned>(lcd.address()));
    memset(shown, 0, sizeof(shown));
    refreshAt = 0;
    row = LoggerLcd::rows;
  }
  if (state != lastState || stopping != lastStopping) {
    lastState = state;
    lastStopping = stopping;
    refreshAt = 0;
    row = LoggerLcd::rows;
  }
  if (row == LoggerLcd::rows) {
    if (now < refreshAt) return;
    formatLcd(sample, lastGoodSht, now, state, stopping, frame);
    refreshAt = (now / lcdRefreshMs + 1) * lcdRefreshMs;
    row = 0;
  }

  // An initialization or a row write can time out independently.
  if (!stopping && uptimeMs() + lcdIdleBudgetMs >= nextSample) return;
  if (memcmp(shown[row], frame[row], LoggerLcd::columns) != 0) {
    if (!lcd.writeRow(row, frame[row])) {
      ready = false;
      retryAt = uptimeMs() + retryMs;
      Serial.println("# LCD write failed. Retrying the display.");
      return;
    }
    memcpy(shown[row], frame[row], sizeof(shown[row]));
  }
  ++row;
}

bool openNewLog() {
  // SdFat releases SPI when the card is closed. Restore the selected pins on each mount.
  pinMode(sdCs, OUTPUT);
  digitalWrite(sdCs, HIGH);
  SPI.begin(sdSck, sdMiso, sdMosi, sdCs);
  if (!card.begin(SdSpiConfig(sdCs, DEDICATED_SPI | USER_SPI_BEGIN,
                              SD_SCK_MHZ(sdClockMHz), &SPI))) {
    Serial.printf("# SD mount failed at %u MHz. CS GPIO%d, SCK GPIO%d, MISO GPIO%d, MOSI GPIO%d.\n",
                  sdClockMHz, sdCs, sdSck, sdMiso, sdMosi);
    card.initErrorPrint(&Serial);
    return false;
  }
  if (card.fatType() != 32) {
    Serial.println("# SD card must use FAT32.");
    return false;
  }
  char name[13], motionName[13];
  while (nextLogNumber <= 9999) {
    snprintf(name, sizeof(name), "LOG%04u.CSV", static_cast<unsigned>(nextLogNumber));
    snprintf(motionName, sizeof(motionName), "IMU%04u.CSV", static_cast<unsigned>(nextLogNumber));
    if (card.exists(name) || card.exists(motionName)) {
      ++nextLogNumber;
      continue;
    }
    if (logFile.open(name, O_WRONLY | O_CREAT | O_EXCL)) {
      ++nextLogNumber;
      if (!motionFile.open(motionName, O_WRONLY | O_CREAT | O_EXCL) ||
          logFile.write(csvHeader, sizeof(csvHeader) - 1) != sizeof(csvHeader) - 1 ||
          motionFile.write(motionHeader, sizeof(motionHeader) - 1) != sizeof(motionHeader) - 1 ||
          !logFile.sync() || !motionFile.sync()) {
        Serial.printf("# SD could not initialize %s and %s.\n", name, motionName);
        return false;
      }
      Serial.printf("# Logging to %s and %s\n", name, motionName);
      return true;
    }
    if (!card.exists(name)) {
      Serial.printf("# SD could not create %s.\n", name);
      return false;
    }
    ++nextLogNumber;
  }
  Serial.println("# No free log filenames. Back up the existing CSV files.");
  return false;
}

// Buffer complete rows independently. Switching files on every environmental
// sample evicts SdFat's shared sector cache. Flush both before sync or Stop.
template <size_t capacity>
class CsvBatch {
 public:
  bool append(File32& file, const char* row, size_t length) {
    if (length > capacity) return false;
    if (used_ + length > capacity && !flush(file)) return false;
    memcpy(data_ + used_, row, length);
    used_ += length;
    return true;
  }
  bool flush(File32& file) {
    if (!used_) return true;
    if (file.write(data_, used_) != used_) return false;
    clear();
    return true;
  }
  void clear() { used_ = 0; }
 private:
  char data_[capacity];
  size_t used_ = 0;
};

void motionTask(void*) {
  motion.run();
  motionStopped.store(true);
  vTaskDelete(nullptr);
}

void loggingTask(void*) {
  static CsvBatch<1536> environmentBatch;
  static CsvBatch<4096> motionBatch;
  StorageState state = StorageState::Waiting;
  uint64_t retryAt = 0, firstPendingAt = 0;
  uint32_t pending = 0, pendingMotion = 0;
  for (;;) {
    if (state == StorageState::Waiting && uptimeMs() >= retryAt) {
      sdStage.store("mount");
      if (openNewLog()) {
        state = StorageState::Logging;
        storageState.store(state);
      } else {
        storageState.store(StorageState::Waiting);
        if (logFile.isOpen()) logFile.close();
        if (motionFile.isOpen()) motionFile.close();
        card.end();
        Serial.println("# Retrying SD in 3 seconds.");
        retryAt = uptimeMs() + retryMs;
      }
    }

    if (state == StorageState::Waiting) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    sdStage.store("queue");
    bool writeOk = true;
    Sample sample{};
    const TickType_t wait = uxQueueMessagesWaiting(motionSamples) ? 0 : pdMS_TO_TICKS(10);
    if (xQueueReceive(samples, &sample, wait) == pdPASS) {
      if (!pending && !pendingMotion) firstPendingAt = uptimeMs();
      ++pending;
      char row[160];
      sdStage.store("environment");
      const int length = formatSample(sample, row, sizeof(row));
      writeOk = length > 0 && static_cast<size_t>(length) < sizeof(row) &&
                environmentBatch.append(logFile, row, length);
    }

    // Bound each batch so a motion backlog cannot starve the environmental log.
    MotionSample frame;
    for (int i = 0; writeOk && i < 16 && xQueueReceive(motionSamples, &frame, 0) == pdPASS; ++i) {
      if (!pending && !pendingMotion) firstPendingAt = uptimeMs();
      ++pendingMotion;
      char row[128];
      sdStage.store("motion");
      const int length = formatMotion(frame, row, sizeof(row));
      writeOk = length > 0 && static_cast<size_t>(length) < sizeof(row) &&
                motionBatch.append(motionFile, row, length);
    }

    const bool readyToStop = acquisitionStopped.load() && motionStopped.load() && !postingSample.load() &&
                             uxQueueMessagesWaiting(samples) == 0 &&
                             uxQueueMessagesWaiting(motionSamples) == 0;
    if (writeOk && (pending || pendingMotion) &&
        (readyToStop || uptimeMs() - firstPendingAt >= syncPeriodMs)) {
      sdStage.store("sync");
      writeOk = motionBatch.flush(motionFile) && environmentBatch.flush(logFile) &&
                logFile.sync() && motionFile.sync();
      if (writeOk) {
        syncedRows.fetch_add(pending);
        syncedMotion.fetch_add(pendingMotion);
        pending = 0;
        pendingMotion = 0;
      }
    }

    if (readyToStop) sdStage.store("close");
    if (writeOk && readyToStop && logFile.close() && motionFile.close()) {
      card.end();
      sdStage.store("closed");
      storageState.store(StorageState::Stopped);
      Serial.printf("# Card closed. Queue drops %lu, uncertain SD rows %lu.\n",
                    static_cast<unsigned long>(queueDrops.load()),
                    static_cast<unsigned long>(uncertainRows.load()));
      Serial.printf("# MPU queue drops %lu, uncertain SD rows %lu.\n",
                    static_cast<unsigned long>(motionDrops.load()),
                    static_cast<unsigned long>(uncertainMotionRows.load()));
      vTaskDelete(nullptr);
      return;
    }

    if (!writeOk || readyToStop) {
      // A failed write or sync can leave some rows on disk. Do not replay them.
      environmentBatch.clear();
      motionBatch.clear();
      uncertainRows.fetch_add(pending);
      uncertainMotionRows.fetch_add(pendingMotion);
      pending = 0;
      pendingMotion = 0;
      state = StorageState::Waiting;
      storageState.store(state);
      if (logFile.isOpen()) logFile.close();
      if (motionFile.isOpen()) motionFile.close();
      card.end();
      Serial.println("# SD write/sync/close failed. A retry opens a new file.");
      retryAt = uptimeMs() + retryMs;
    }
    // A permanent backlog must still leave CPU time for the idle task.
    vTaskDelay(1);
  }
}

// Serial shutdown and diagnostics stay independent of sensor and LCD I/O.
void controlTask(void*) {
  uint64_t nextReport = 0;
  while (storageState.load() != StorageState::Stopped) {
    const uint64_t now = uptimeMs();
    const int command = Serial.read();
    if (!acquisitionStopped.load() && (command == 's' || command == 'S')) {
      stoppedAtSeconds.store(uint32_t(now / 1000));
      acquisitionStopped.store(true);
      Serial.println("# Stop requested. Waiting for the card to close.");
    }
    if (now >= nextReport) {
      nextReport = now + 2000;
      const uint32_t last = lastLoopMs.load();
      Serial.printf("# RUN %llums loop=%s age=%ums SD=%s N=%u IMU=%u queue=%u/%u drops=%u uncertain=%u MPU=%s frameAge=%ums BMP=%s timeouts=%u\n",
                    (unsigned long long)now, loopStage.load(), unsigned(uint32_t(uptimeMs()) - last),
                    sdStage.load(), unsigned(syncedRows.load()), unsigned(syncedMotion.load()),
                    unsigned(uxQueueMessagesWaiting(motionSamples)), unsigned(motionQueueSize),
                    unsigned(motionDrops.load()), unsigned(uncertainMotionRows.load()),
                    motion.status(), unsigned(motion.ageMs()), bmpStage.load(),
                    unsigned(pressureTimeouts.load()));
    }
    delay(25);
  }
  vTaskDelete(nullptr);
}

void setup() {
  Serial.begin(115200);
  resetReason = static_cast<unsigned>(esp_reset_reason());
  Serial.printf("\n# Environment Logger v8.7. Period %u ms. Reset reason %u.\n",
                static_cast<unsigned>(samplePeriodMs), resetReason);
  Serial.printf("# BMP581 %s. Send s to stop and close the log.\n",
                ENABLE_BMP581 ? "enabled" : "disabled");
  Serial.printf("# LCD I2C %s.\n", ENABLE_LCD ? "enabled" : "disabled");
  Serial.printf("# MAX31856 Type K. SCK GPIO%d, MISO GPIO%d, MOSI GPIO%d, CS GPIO%d.\n",
                tcSck, tcMiso, tcMosi, tcCs);
  if (printSamplesToSerial) Serial.print(csvHeader);
  pinMode(greenLed, OUTPUT);
  pinMode(redLed, OUTPUT);
  delay(100);  // Allow the MPU to power up before its first ID read.
  samples = xQueueCreate(128, sizeof(Sample));
  motionSamples = xQueueCreate(motionQueueSize, sizeof(MotionSample));
#if ENABLE_BMP581
  pressureRequests = xQueueCreate(1, sizeof(uint64_t));
  pressureReplies = xQueueCreate(1, sizeof(PressureReply));
#endif
  if (!samples || !motionSamples ||
#if ENABLE_BMP581
      !pressureRequests || !pressureReplies ||
      xTaskCreatePinnedToCore(pressureTask, "pressure", 4096, nullptr, 2, nullptr, 1) != pdPASS ||
#endif
      xTaskCreatePinnedToCore(loggingTask, "sd-writer", 8192, nullptr, 1, nullptr, 0) != pdPASS ||
      xTaskCreatePinnedToCore(motionTask, "imu", 6144, nullptr, 2, nullptr, 0) != pdPASS ||
      xTaskCreatePinnedToCore(controlTask, "serial-status", 4096, nullptr, 3, nullptr, 0) != pdPASS) {
    digitalWrite(redLed, HIGH);
    acquisitionStopped.store(true);
    motionStopped.store(true);
    Serial.println("# Logger task allocation failed. Check memory.");
    for (;;) delay(1000);
  }

  thermocouple.begin();
  // First 50 Hz conversion takes up to 185 ms plus the open-circuit test.
  const uint64_t tcReadyBy = uptimeMs() + 220;
  delay(100);  // Let the environmental sensors finish power-up.
  shtOnline = startHumidity();
  nextShtRestart = uptimeMs() + shtRestartIntervalMs;
  nextSample = (max(uptimeMs(), tcReadyBy) / samplePeriodMs + 1) * samplePeriodMs;
}

void loop() {
  static Sample latestSample{}, lastGoodSht{};
  const uint64_t now = uptimeMs();
  lastLoopMs.store(uint32_t(now));
  loopStage.store("loop");
  if (!acquisitionStopped.load() && now >= nextSample) {
    nextSample = (now / samplePeriodMs + 1) * samplePeriodMs;
    const Sample current = readSample(now);
    if (!latestSample.elapsedMs || latestSample.tcOk != current.tcOk ||
        latestSample.tcFault != current.tcFault) {
      if (current.tcOk) {
        Serial.println("# MAX31856 Type K ready.");
      } else if (current.tcFault) {
        Serial.printf("# MAX31856 fault 0x%02X.\n", static_cast<unsigned>(current.tcFault));
      } else {
        Serial.println("# MAX31856 no valid conversion. Check power and SPI wiring.");
      }
    }
    latestSample = current;
    if (latestSample.shtOk) lastGoodSht = latestSample;
    // Stop can arrive while a sensor is unresponsive. Only protect the short
    // queue handoff so a blocked sensor cannot prevent closing both files.
    postingSample.store(true);
    if (!acquisitionStopped.load() && xQueueSend(samples, &latestSample, 0) != pdPASS) {
      queueDrops.fetch_add(1);
    }
    postingSample.store(false);
    if (printSamplesToSerial) {
      char row[160];
      formatSample(latestSample, row, sizeof(row));
      Serial.print(row);
    }
  }


  const StorageState state = storageState.load();
  const bool stopping = acquisitionStopped.load();
  const bool latestSampleOk = latestSample.shtOk && (!ENABLE_BMP581 || latestSample.bmpOk) &&
                              latestSample.tcOk && motion.ready() && !motionDrops &&
                              !uncertainMotionRows.load();
  const bool healthy = state == StorageState::Logging && latestSampleOk && !stopping;
  digitalWrite(greenLed, state == StorageState::Stopped || (healthy && now % 1000 < 120));
  digitalWrite(redLed, state != StorageState::Stopped && !healthy);
  if (ENABLE_LCD) {
    loopStage.store("LCD");
    updateLcd(latestSample, lastGoodSht, state, stopping);
  }
  loopStage.store("idle");
  delay(5);
}
