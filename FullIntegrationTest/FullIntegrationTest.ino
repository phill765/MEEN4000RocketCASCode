// Barometer Libraries
#include <Wire.h>
#include <Adafruit_BMP3XX.h>

// Gyroscope Library
#include <ICM42688.h>
#include <math.h>

// GNSS Library
#include <SparkFun_u-blox_GNSS_v3.h>

#define SEALEVELPRESSURE_HPA (1022.8)  // Sea level pressure in SLC, may be configured to take input from GUI?

int currentState = 0;
float bmpTemp;
float bmpPress;
float bmpAlt;

bool newVal = false;
bool snapshotVal = false;


// Defining Sensor Objects
Adafruit_BMP3XX bmp;           // Barometer in I2C Mode (Wire)
ICM42688 IMU(Wire1, 0x68);     // Gyroscope in I2C Mode (Wire1)
SFE_UBLOX_GNSS_SERIAL myGNSS;  // GNSS

// GPS / GNSS Constants and Variables
const int GNSS_RX_PIN = D0;  // Connect to NEO-F10 TX
const int GNSS_TX_PIN = D1;  // Connect to NEO-F10 RX

long latitude;
long longitude;
long altitude;
byte SIV;

// Gyroscope Constants and variables
constexpr float RAD_TO_DEG_F = 57.2957795f;
constexpr float ALPHA = 0.96f;          // Smoother gyro weight for roll/pitch
constexpr float GYRO_DEADBAND = 0.15f;  // deg/s threshold to ignore resting noise

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;
float imuTemp = 0.0f;

float rollOffset = 0.0f;
float pitchOffset = 0.0f;
float gyroZOffset = 0.0f;
bool anglesInitialized = false;
uint32_t lastMicros = 0;

float ax;
float ay;
float az;

float gx;
float gy;
float gz;

float rawAccelRoll;
float rawAccelPitch;

float accelRoll;
float accelPitch;

// Timing Variables
uint32_t lastPrintMillis = 0;


// Custon Function Declarations

void calibrateGyroZ() {
  Serial.println("Calibrating Gyro Z... Keep sensor completely still.");
  float sum = 0.0f;
  const int samples = 2000;
  for (int i = 0; i < samples; i++) {
    IMU.getAGT();
    sum += IMU.gyrZ();
    delay(2);
  }
  gyroZOffset = sum / samples;
  Serial.print("Gyro Z Offset: ");
  Serial.println(gyroZOffset, 4);
}

void setup() {
  Serial.begin(115200);
  while (!Serial)
    ;
  delay(1000);
  Serial.println("Full Integration Test");
  // BAROMETER START UP
  // Default I²C address is 0x77 (or 0x76 if SDO is tied to GND)
  if (!bmp.begin_I2C()) {
    Serial.println("Could not find a valid BMP388 sensor, check wiring!");
    while (1)
      ;
  }
  // Set up oversampling and filter initialization
  bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
  bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
  bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
  bmp.setOutputDataRate(BMP3_ODR_50_HZ);

  // GYROSCOPE START UP
  Wire1.begin(D4, D5);
  int status = IMU.begin();
  if (status < 0) {
    Serial.print("ICM-42688-P initialization failed. Error code: ");
    Serial.println(status);
    while (1) {}
  }

  Serial.println("ICM-42688-P initialized!");
  calibrateGyroZ();

  // GPS START UP
  Serial1.begin(38400, SERIAL_8N1, GNSS_RX_PIN, GNSS_TX_PIN);

  // Connect the library to Serial1
  while (myGNSS.begin(Serial1) == false) {
    Serial.println("u-blox GNSS not detected at 38400 baud. Retrying...");
    delay(1000);
  }

  Serial.println("GNSS connected!");

  // Optional: Save CPU overhead by outputting only UBX binary messages instead of NMEA
  myGNSS.setUART1Output(COM_TYPE_UBX);

  lastMicros = micros();
}

void loop() {
  uint32_t nowMicros = micros();
  float dt = (nowMicros - lastMicros) * 1e-6f;
  lastMicros = nowMicros;

  switch (currentState) {
    case 1:  // Read Barometer
      if (!bmp.performReading()) {
        Serial.println("Failed to perform reading :(");
        currentState = 2;  // Advance state even on failure so the loop doesn't stall
        return;
      }
      bmpTemp = bmp.temperature;
      bmpPress = bmp.pressure / 100.0f;  // Converting Pa to hPa
      bmpAlt = bmp.readAltitude(SEALEVELPRESSURE_HPA);

      currentState = 2;  // Move to IMU state
      break;

    case 2:  // Read Gyroscope / Accelerometer
      if (dt <= 0.0f || dt > 0.5f) {
        dt = 0.01f;
      }
      IMU.getAGT();
      ax = IMU.accX();
      ay = IMU.accY();
      az = IMU.accZ();
      gx = IMU.gyrX();
      gy = IMU.gyrY();
      gz = IMU.gyrZ() - gyroZOffset;  // Remove resting bias

      // Apply deadband to stop slow creep when stationary
      if (fabsf(gz) < GYRO_DEADBAND) {
        gz = 0.0f;
      }

      rawAccelRoll = atan2f(ay, az) * RAD_TO_DEG_F;
      rawAccelPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;

      if (!anglesInitialized) {
        rollOffset = rawAccelRoll;
        pitchOffset = rawAccelPitch;
        roll = 0.0f;
        pitch = 0.0f;
        yaw = 0.0f;
        anglesInitialized = true;
      } else {
        accelRoll = rawAccelRoll - rollOffset;
        accelPitch = rawAccelPitch - pitchOffset;
        roll = ALPHA * (roll + gx * dt) + (1.0f - ALPHA) * accelRoll;
        pitch = ALPHA * (pitch + gy * dt) + (1.0f - ALPHA) * accelPitch;
        yaw += gz * dt;
      }
      imuTemp = IMU.temp();

      currentState = 3;  // Move to Next state
      break;
    case 3:
      if (myGNSS.getPVT()) {
        latitude = myGNSS.getLatitude();
        longitude = myGNSS.getLongitude();
        altitude = myGNSS.getAltitude();

        SIV = myGNSS.getSIV();
      }
      currentState = 4;  // Move to Next state
      break;
    case 4:  // Print all recorded data on a 1-second timer
      if (millis() - lastPrintMillis >= 1000) {
        lastPrintMillis = millis();

        Serial.println("--- Sensor Telemetry ---");

        // Barometer Data
        Serial.print("BMP Temp: ");
        Serial.print(bmpTemp);
        Serial.print(" C | ");
        Serial.print("Press: ");
        Serial.print(bmpPress);
        Serial.print(" hPa | ");
        Serial.print("Alt: ");
        Serial.print(bmpAlt);
        Serial.println(" m");

        // Raw IMU Data
        Serial.print("Accel (g): X=");
        Serial.print(ax);
        Serial.print(" Y=");
        Serial.print(ay);
        Serial.print(" Z=");
        Serial.println(az);

        Serial.print("Gyro (dps): X=");
        Serial.print(gx);
        Serial.print(" Y=");
        Serial.print(gy);
        Serial.print(" Z=");
        Serial.println(gz);

        // Orientation & IMU Temp
        Serial.print("Orientation: Roll=");
        Serial.print(roll);
        Serial.print(" | Pitch=");
        Serial.print(pitch);
        Serial.print(" | Yaw=");
        Serial.println(yaw);

        Serial.print("IMU Temp: ");
        Serial.print(imuTemp);
        Serial.println(" C");

        // GPS Location, Altitude, and SIV
        Serial.print("Lat: ");
        Serial.print(latitude / 10000000.0, 7);
        Serial.print(" | Lon: ");
        Serial.print(longitude / 10000000.0, 7);
        Serial.print(" | Altitude: ");
        Serial.print(altitude / 1000.0);
        Serial.print(" | Satellites: ");
        Serial.println(SIV);
      }
        currentState = 1;  // Loop back to Barometer state
      break;
    default:
      currentState = 1;  // Failsafe reset
      break;
  }
}
