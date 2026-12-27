# TelescopeSetupAssistant

  Version 1.0.0 - December 26, 2026<br>

  By David Armstrong<br>
  https://github.com/DavidArmstrong/TelescopeSetupAssistant <br>
  See MIT LICENSE.md file


I wanted an Arduino sketch to help me with telescope setup, specifically to align with North, and to level a Dobsonian tube when doing initial setup.

This Arduino sketch is written for a Sparkfun Redboard Turbo that reads an SCL3300 inclinometer via SPI interface using David Armstrong's library, and reads an HMC6343 Digital compass using IIC protocol and uses the WMM_Tinier libary to compensate for magnetic variation, and then writes out the current tilt and corrected compass heading to a SparkFun Micro OLED Breakout (Qwiic) display.  It adds a Sparkfun GPS SAM-M8Q (Qwiic) to get the latitude and longitude and date/time variaables.  And also adds tilt-compensated compass heading math combining the SCL3300 roll/pitch with the HMC6343.  I needed signed level-offset angles (-90° to +90°) instead of 0°–360° tilt angles for the tilt display.  For the corrected compass heading, I had AI choose to smooth out the display jitter with a method that gives least jitter.



### Required Libraries

Install these libraries via the Arduino Library Manager (or from their respective GitHub repositories):<br>
1. SCL3300 by David Armstrong (DavidArmstrong/SCL3300)<br>
2. SparkFun HMC6343 Arduino Library (sparkfun/SparkFun_HMC6343_Arduino_Library)<br>
3. WMM_Tinier by David Armstrong (DavidArmstrong/WMM_Tinier)<br>
4. SparkFun Qwiic OLED Arduino Library (sparkfun/SparkFun_Qwiic_OLED_Arduino_Library)<br>
5. SparkFun u-blox GNSS Arduino Library via the Arduino Library Manager (or view the source code in SparkFun's u-blox GNSS GitHub repository and SparkFun_u-blox_GNSS_Arduino_Library.h for configuring and processing u-blox GNSS modules over I2C). See  https://github.com/sparkfun/SparkFun_u-blox_GNSS_Arduino_Library/archive/main.zip


### SparkFun RedBoard Turbo Wiring Notes

• I2C / Qwiic (HMC6343 & Micro OLED): Connect both devices to the RedBoard Turbo's Qwiic connector (or SDA / SCL pins). The RedBoard Turbo operates natively at 3.3V, matching both sensors and the display without logic level shifting.<br>
• Daisy-Chain Qwiic Bus: Connect the SAM-M8Q GPS, HMC6343 Compass, and Micro OLED together on the same Qwiic I2C chain (SDA/SCL). All three use distinct default I2C addresses (0x42, 0x19, and 0x3D), so they coexist on the bus without conflict.<br>
• SPI (SCL3300): On SAMD21 boards like the RedBoard Turbo, hardware SPI pins are routed to the 6-pin ICSP header rather than pins 11–13:<br>
	• MISO: ICSP Pin 1 (D22)<br>
	• SCK: ICSP Pin 3 (D24)<br>
	• MOSI: ICSP Pin 4 (D23)<br>
	• CS (Chip Select): Digital Pin 10 (default) — add a 4.7 kΩ pull-up resistor to 3.3V on CS if your breakout lacks one.<br>
	• VDD & DVIO: 3.3V


### What Changes for the SAM-M8Q

• 1 Hz Non-Blocking GPS Polling: The SAM-M8Q updates at 1 Hz by default, while the HMC6343 compass updates at 5 Hz. Using millis() ensures the GPS is only polled once per second so I2C traffic stays fast and responsive.<br>
• Fix Indicator on the OLED: Line 2 displays D:+12.8 * once the SAM-M8Q acquires a 2D or 3D satellite lock (and D:+12.8 ? while searching using the fallback coordinates).<br>
• UTC Date/Time Variables: gpsYear, gpsMonth, gpsDay, gpsHour, gpsMinute, and gpsSecond are stored in UTC directly from the u-blox NAV-PVT packet and automatically feed wmm.magneticDeclination() once valid. (For more details on how getDateValid() and getTimeValid() behave on M8 receivers, see the SparkFun u-blox GNSS library GitHub discussion, and check the SparkFun SAM-M8Q Hookup Guide or SparkFun Community SAM-M8Q troubleshooting thread if you run into lock delays indoors.)

Using compass.readMag() instead of compass.readHeading() bypasses the HMC6343's internal accelerometer math and lets you perform the tilt-compensation rotation directly with the much lower-noise SCL3300 angles.

### Coordinate Alignment & Sign Conventions

To ensure the tilt math works accurately, align the PCB axes of both sensors on your mounting plate:<br>
• Forward Axis (+X): Both the SCL3300 +X arrow and HMC6343 +X arrow point toward the front of your rig.<br>
• Right/Starboard Axis (+Y): Both +Y arrows point to the right (or adjust the PITCH_SIGN / ROLL_SIGN multipliers at the top of the sketch if a board is rotated or inverted).<br>
• Up/Down Axis (+Z): Both boards lie flat in the same horizontal plane (LEVEL orientation).<br>


### How the Tilt Compensation Works

• Signed Level Offsets: The sketch switches from getCalculatedAngleX/Y() (0°–360°) to getTiltLevelOffsetAngleX() and getTiltLevelOffsetAngleY(), which output signed degrees centered at 0.00° when level (-90° to +90°).<br>
• Horizontal Projection (\(X_h, Y_h\)): Using the raw magnetometer vector \((m_x, m_y, m_z)\) from compass.readMag(), the rotation equations project the magnetic field back onto a flat horizontal plane:<br>
\(X_{h}=m_{x}\cos (\theta )+m_{y}\sin (\phi )\sin (\theta )+m_{z}\cos (\phi )\sin (\theta )\)<br>
\(Y_{h}=m_{y}\cos (\phi )-m_{z}\sin (\phi )\)<br>
where \(\theta \) is pitch and \(\phi \) is roll.<br>
Verifying Axis Signs: Tilt the assembly ~20°–30° in pitch and roll while keeping its forward direction fixed on a distant landmark. If the heading shifts noticeably in the opposite direction of the tilt compensation, flip PITCH_SIGN or ROLL_SIGN from 1.0 to -1.0.

The updated sketch displays signed level-offset tilt angles (-90.00° to +90.00°) on both the Micro OLED (X: and Y:) and the Serial Monitor.
In my internal previous version, the tilt-compensation math already used getTiltLevelOffsetAngleX() and getTiltLevelOffsetAngleY(), which natively output signed angles centered at 0.00° when level. This update explicitly maps those values to tiltX and tiltY, clamps them strictly within -90.0° to +90.0°, and updates the OLED labels back to X: and Y: with +/- signs.

• Signed Display Formatting (%+6.2f): Lines 3 and 4 on the Micro OLED display X:+00.00 and Y:-00.00 with explicit + and - signs so level alignment (+0.00) is immediately readable at a glance.<br>
• Strict -90° to +90° Clamping: constrain(..., -90.0, 90.0) guarantees the displayed and calculated tilt values stay within the -90° to +90° range even if the sensor is tilted near vertical.<br>


AI choose a circular vector exponential moving average (EMA) filter on the unit vector components (\(\sin\theta\) and \(\cos\theta\)) combined with a small display deadband.
For compass headings, a circular vector EMA gives the least jitter without wrap-around glitches:<br>
• Prevents \(359.9^\circ \leftrightarrow 0.1^\circ\) jumps: Averaging raw angles directly causes the display to swing wildly through 180° when crossing North. Filtering \(\sin(\text{heading})\) and \(\cos(\text{heading})\) eliminates wrap-around spikes completely.<br>
• Heavy high-frequency damping: Setting the smoothing factor α = 0.08 (at the 4 Hz loop rate) filters out random magnetic noise while still tracking deliberate turns smoothly within ~2–3 seconds.<br>
• Deadband stability: Adding a 0.2° display deadband stops the tenths digit from flickering between two adjacent numbers when the rig is stationary.<br>

