// Barometer Libraries
#include <Wire.h>
#include <Adafruit_BMP3XX.h>

// Gyroscope Library
#include <ICM42688.h>
#include <math.h>

#define SEALEVELPRESSURE_HPA (1022.8)  // Sea level pressure in SLC, may be configured to take input from GUI?

int currentState = 0;
char bmpTemp;
char bmpPress;
char bmpAlt;

bool newVal = false;
bool snapshotVal = false;


// Defining Sensor Objects
Adafruit_BMP3XX bmp;       // Barometer in I2C Mode
ICM42688 IMU(Wire, 0x68);  // Gyroscope in I2C Mode

// Gyroscope Constants
constexpr float RAD_TO_DEG_F = 57.2957795f;
constexpr float ALPHA = 0.96f;          // Smoother gyro weight for roll/pitch
constexpr float GYRO_DEADBAND = 0.15f;  // deg/s threshold to ignore resting noise

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;

float rollOffset = 0.0f;
float pitchOffset = 0.0f;
float gyroZOffset = 0.0f;
bool anglesInitialized = false;
uint32_t lastMicros = 0;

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
  Wire.begin(D4, D5);
  int status = IMU.begin();
  if (status < 0) {
    Serial.print("ICM-42688-P initialization failed. Error code: ");
    Serial.println(status);
    while (1) {}
  }

  Serial.println("ICM-42688-P initialized!");
  calibrateGyroZ();

  lastMicros = micros();
}

void loop() {
  switch (currentState) {
    case 1:
      // Read Barometer
      if (!bmp.performReading()) {
        Serial.println("Failed to perform reading :(");
        return;
      }

      bmpTemp = bmp.temperature;
      bmpPress = bmp.pressure / 100;  // Converting to units of Pa
      bmpAlt = bmp.readAltitude(SEALEVELPRESSURE_HPA);
      break;
    case 2:
      // Read Gyroscope

      break;
  }
}
