/* TelescopeSetupAssistant
 * Version 1.0.0 - December 26, 2026
 * 
 * Arduino sketch to help with telescope setup, specifically to align with North, and to level a Dobsonian tube
 * when doing initial setup.
 *
 * Written for a Sparkfun Redboard Turbo that reads an SCL3300 inclinometer via SPI interface using David
 * Armstrong's library, and reads an HMC6343 Digital compass using IIC protocol and uses the WMM_Tinier libary
 * to compensate for magnetic variation, and then writes out the current tilt and corrected compass heading to
 * a SparkFun Micro OLED Breakout (Qwiic) display.  It adds a Sparkfun GPS SAM-M8Q (Qwiic) to get the latitude
 * and longitude and date/time variaables, and also adds tilt-compensated compass heading math combining the
 * SCL3300 roll/pitch with the HMC6343.  Displays signed level-offset angles (-90° to +90°) instead of 0°–360°
 * tilt angles for the tilt display.  For the corrected compass heading, AI choose to smooth out the display
 * jitter with a method that gives least jitter.
*/

#include <SPI.h>
#include <Wire.h>
#include <math.h>
#include <SCL3300.h>
#include <SFE_HMC6343.h>
#include <WMM_Tinier.h>
#include <SparkFun_Qwiic_OLED.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>

// Sensor, GPS, and Display Instances
SCL3300 inclinometer;
SFE_HMC6343 compass;
WMM_Tinier wmm;
QwiicMicroOLED myOLED;
SFE_UBLOX_GNSS myGNSS;

// SPI Chip Select Pin for SCL3300
const uint8_t SCL3300_CS_PIN = 10;

// Axis Sign Multipliers (+1.0 or -1.0) to match SCL3300 tilt to HMC6343 magnetometer frame
const float PITCH_SIGN = 1.0;
const float ROLL_SIGN  = 1.0;

// Heading Smoothing Parameters (Tuned for minimum jitter)
const float HEADING_ALPHA   = 0.08; // Lower = smoother (range 0.05 to 0.20)
const float DISPLAY_DEADBAND = 0.2; // Ignore changes smaller than 0.2 deg when steady

double smoothSin = 0.0;
double smoothCos = 0.0;
bool headingFilterInit = false;
float displayedHeading = -1.0;

// Fallback Coordinates & Date (used until the SAM-M8Q acquires a valid fix)
float latitude  = 38.7521;
float longitude = -121.2880;
uint8_t wmmYear  = 26;
uint8_t wmmMonth = 12;
uint8_t wmmDay   = 26;

// Live GPS Date/Time Variables (UTC)
uint16_t gpsYear   = 2026;
uint8_t  gpsMonth  = 12;
uint8_t  gpsDay    = 26;
uint8_t  gpsHour   = 0;
uint8_t  gpsMinute = 0;
uint8_t  gpsSecond = 0;

bool hasGpsFix = false;
float magDeclination = 0.0;
unsigned long lastGpsPoll = 0;

void setup() {
  Serial.begin(115200);
  delay(500);

  Wire.begin();

  // 1. Initialize Micro OLED Display
  if (!myOLED.begin()) {
    Serial.println("Micro OLED initialization failed! Check Qwiic connection.");
    while (1);
  }
  myOLED.erase();
  myOLED.text(0, 0, "Booting...");
  myOLED.display();

  // 2. Initialize SCL3300 Inclinometer (SPI)
  if (!inclinometer.begin(SCL3300_CS_PIN)) {
    Serial.println("SCL3300 initialization failed! Check ICSP SPI wiring.");
    myOLED.erase();
    myOLED.text(0, 0, "SCL3300");
    myOLED.text(0, 12, "FAIL");
    myOLED.display();
    while (1);
  }
  inclinometer.setMode(4);

  // 3. Initialize HMC6343 Digital Compass (I2C)
  if (!compass.init()) {
    Serial.println("HMC6343 initialization failed! Check I2C wiring.");
    myOLED.erase();
    myOLED.text(0, 0, "HMC6343");
    myOLED.text(0, 12, "FAIL");
    myOLED.display();
    while (1);
  }

  // 4. Initialize SAM-M8Q GPS (I2C)
  if (!myGNSS.begin()) {
    Serial.println("SAM-M8Q GPS not detected! Check Qwiic wiring.");
    myOLED.erase();
    myOLED.text(0, 0, "GPS SAM-M8Q");
    myOLED.text(0, 12, "FAIL");
    myOLED.display();
    while (1);
  }
  myGNSS.setI2COutput(COM_TYPE_UBX);

  // 5. Initialize WMM_Tinier with fallback values until GPS locks
  wmm.begin();
  magDeclination = wmm.magneticDeclination(latitude, longitude, wmmYear, wmmMonth, wmmDay);
}

void loop() {
  // 1. Poll SAM-M8Q GPS once per second (1 Hz)
  if (millis() - lastGpsPoll >= 1000) {
    lastGpsPoll = millis();

    if (myGNSS.getDateValid() && myGNSS.getTimeValid()) {
      gpsYear   = myGNSS.getYear();
      gpsMonth  = myGNSS.getMonth();
      gpsDay    = myGNSS.getDay();
      gpsHour   = myGNSS.getHour();
      gpsMinute = myGNSS.getMinute();
      gpsSecond = myGNSS.getSecond();

      if (gpsYear >= 2025 && gpsYear <= 2030) {
        wmmYear  = (uint8_t)(gpsYear - 2000);
        wmmMonth = gpsMonth;
        wmmDay   = gpsDay;
      }
    }

    if (myGNSS.getFixType() >= 2) {
      latitude  = myGNSS.getLatitude() / 10000000.0;
      longitude = myGNSS.getLongitude() / 10000000.0;
      hasGpsFix = true;
      magDeclination = wmm.magneticDeclination(latitude, longitude, wmmYear, wmmMonth, wmmDay);
    } else {
      hasGpsFix = false;
    }
  }

  // 2. Read SCL3300 Signed Level-Offset Tilt Angles (-90.00 to +90.00 deg)
  double tiltX  = 0.0;
  double tiltY  = 0.0;
  bool sclValid = false;

  if (inclinometer.available()) {
    tiltX = constrain(inclinometer.getTiltLevelOffsetAngleX(), -90.0, 90.0);
    tiltY = constrain(inclinometer.getTiltLevelOffsetAngleY(), -90.0, 90.0);
    sclValid = true;
  } else {
    inclinometer.reset();
  }

  double pitchDeg = PITCH_SIGN * tiltX;
  double rollDeg  = ROLL_SIGN  * tiltY;

  // 3. Read Raw 3-Axis Magnetometer Data from HMC6343
  compass.readMag();
  float mx = (float)compass.magX;
  float my = (float)compass.magY;
  float mz = (float)compass.magZ;

  // 4. Tilt-Compensated Heading Math
  double pitchRad = pitchDeg * DEG_TO_RAD;
  double rollRad  = rollDeg  * DEG_TO_RAD;

  double cosPitch = cos(pitchRad);
  double sinPitch = sin(pitchRad);
  double cosRoll  = cos(rollRad);
  double sinRoll  = sin(rollRad);

  double Xh = mx * cosPitch + my * sinRoll * sinPitch + mz * cosRoll * sinPitch;
  double Yh = my * cosRoll  - mz * sinRoll;

  float tiltCompMagHeading = atan2(-Yh, Xh) * RAD_TO_DEG;
  if (tiltCompMagHeading < 0.0) {
    tiltCompMagHeading += 360.0;
  }

  // 5. Apply WMM_Tinier Magnetic Variation for Raw True Heading
  float rawTrueHeading = tiltCompMagHeading + magDeclination;
  while (rawTrueHeading >= 360.0) rawTrueHeading -= 360.0;
  while (rawTrueHeading < 0.0)    rawTrueHeading += 360.0;

  // 6. Circular Vector EMA Filter (Eliminates 360/0 wrap-around jitter)
  double hdgRad = rawTrueHeading * DEG_TO_RAD;
  double curSin = sin(hdgRad);
  double curCos = cos(hdgRad);

  if (!headingFilterInit) {
    smoothSin = curSin;
    smoothCos = curCos;
    headingFilterInit = true;
  } else {
    smoothSin = (HEADING_ALPHA * curSin) + ((1.0 - HEADING_ALPHA) * smoothSin);
    smoothCos = (HEADING_ALPHA * curCos) + ((1.0 - HEADING_ALPHA) * smoothCos);
  }

  float filteredHeading = atan2(smoothSin, smoothCos) * RAD_TO_DEG;
  if (filteredHeading < 0.0) {
    filteredHeading += 360.0;
  }

  // Apply deadband so stationary display digits stay rock-solid
  if (displayedHeading < 0.0) {
    displayedHeading = filteredHeading;
  } else {
    float diff = fabs(filteredHeading - displayedHeading);
    if (diff > 180.0) diff = 360.0 - diff; // Shortest angular distance across North
    if (diff >= DISPLAY_DEADBAND) {
      displayedHeading = filteredHeading;
    }
  }

  // 7. Format Strings for 64x48 Micro OLED
  char line1[16];
  char line2[16];
  char line3[16];
  char line4[16];

  snprintf(line1, sizeof(line1), "HDG:%5.1f", displayedHeading);
  snprintf(line2, sizeof(line2), "D:%+4.1f %c", magDeclination, hasGpsFix ? '*' : '?');

  if (sclValid) {
    snprintf(line3, sizeof(line3), "X:%+6.2f", tiltX);
    snprintf(line4, sizeof(line4), "Y:%+6.2f", tiltY);
  } else {
    snprintf(line3, sizeof(line3), "X: RESET");
    snprintf(line4, sizeof(line4), "Y: RESET");
  }

  myOLED.erase();
  myOLED.text(0, 0,  line1);
  myOLED.text(0, 12, line2);
  myOLED.text(0, 25, line3);
  myOLED.text(0, 37, line4);
  myOLED.display();

  // 8. Output Telemetry to Serial Monitor
  Serial.print("UTC: ");
  Serial.print(gpsYear); Serial.print("-");
  if (gpsMonth < 10) Serial.print("0"); Serial.print(gpsMonth); Serial.print("-");
  if (gpsDay < 10)   Serial.print("0"); Serial.print(gpsDay);   Serial.print(" ");
  if (gpsHour < 10)  Serial.print("0"); Serial.print(gpsHour);  Serial.print(":");
  if (gpsMinute < 10) Serial.print("0"); Serial.print(gpsMinute); Serial.print(":");
  if (gpsSecond < 10) Serial.print("0"); Serial.print(gpsSecond);

  Serial.print(" | Fix: ");      Serial.print(hasGpsFix ? "YES" : "NO");
  Serial.print(" | Smooth Hdg: "); Serial.print(displayedHeading, 1);
  Serial.print(" | Raw Hdg: ");    Serial.print(rawTrueHeading, 1);
  Serial.print(" | Tilt X: ");   Serial.print(tiltX >= 0 ? "+" : ""); Serial.print(tiltX, 2);
  Serial.print(" | Tilt Y: ");   Serial.print(tiltY >= 0 ? "+" : ""); Serial.println(tiltY, 2);

  delay(250);
}
