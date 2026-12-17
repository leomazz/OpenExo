/**
 * @file FsrFreeConfig.h
 * @brief User settings for the FSR-free gait phase estimation, the pelvis IMU
 *        streamed by the Nano 33 BLE, and the SD-card data logger.
 *
 * Everything that must be checked on the real device is marked "CHECK".
 */
#ifndef FSR_FREE_CONFIG_H
#define FSR_FREE_CONFIG_H

/* ------------------------------------------------------------------------
 * 1) Source of the gait phase used by the controllers
 * ------------------------------------------------------------------------
 *  PHASE_SOURCE_FSR          original OpenExo pipeline (condition C1)
 *  PHASE_SOURCE_ENCODER      phase portrait of the hip encoder angle
 *  PHASE_SOURCE_ENCODER_IMU  phase portrait of the thigh angle
 *                            (hip encoder + pelvis pitch from the Nano IMU)
 *
 *  Both estimators ALWAYS run and are ALWAYS logged, whatever is selected
 *  here; this only decides which one drives the assistance.
 */
#define PHASE_SOURCE_FSR          0
#define PHASE_SOURCE_ENCODER      1
#define PHASE_SOURCE_ENCODER_IMU  2

#ifndef PHASE_SOURCE
#define PHASE_SOURCE PHASE_SOURCE_FSR
#endif

/* ------------------------------------------------------------------------
 * 2) Sign conventions (CHECK on the device before any trial)
 * ------------------------------------------------------------------------
 *  Hip angle used by the estimator = HIP_FLEXION_SIGN * joint position,
 *  so that FLEXION IS POSITIVE on both sides.
 *  Walk slowly with the motors at zero torque and look at the logged
 *  hip_deg: it must increase when the thigh moves forward.
 */
// From LOG002 (2026-12-01): the left AK60v3 angle is lowest at heel strike
// (maximum flexion) and highest at toe off; the right one the opposite
// (motors mounted mirrored). CHECK again after the AK60v3 decoding fix.
#define HIP_FLEXION_SIGN_LEFT   (-1.0f)
#define HIP_FLEXION_SIGN_RIGHT  (1.0f)

/*
 *  Thigh angle relative to the vertical (flexion positive):
 *      thigh_deg = hip_deg - pelvis_anterior_tilt_deg
 *  (if the pelvis tilts forward with the thigh still, the encoder reads more
 *  flexion, so the pelvis tilt must be subtracted).
 *  The pelvis axes below define pelvis_anterior_tilt_deg; see section 3.
 */

/* ------------------------------------------------------------------------
 * 3) Mounting of the Nano 33 BLE in the control box
 * ------------------------------------------------------------------------
 *  Axis index: 0 = x, 1 = y, 2 = z of the Nano IMU.
 *  Sign: +1 or -1 so that the named direction is positive.
 *
 *  VERTICAL : axis that points UP when the user stands still
 *             (the accelerometer reads about +1 g on it after the sign).
 *  FORWARD  : front-back (anteroposterior) axis; sign chosen so that the
 *             reading INCREASES with an ANTERIOR tilt (+1 if the axis points
 *             to the user's back, -1 if it points to the front).
 *  LATERAL  : axis about which the pelvis tilts forward; sign chosen so that
 *             the gyroscope is POSITIVE for an ANTERIOR tilt.
 *
 *  Quick check: stand still -> logged acc on VERTICAL axis ~ +1 g;
 *  lean the trunk forward -> pelvis_tilt_deg increases.
 */
// From LOG002 (2026-12-01): mean acceleration (0.06, 0.98, 0.06) g -> y is UP.
// Box at the back of the waist: y up, x to the user's left, z to the back.
// Confirmed by the mounting and by the three walking logs of 2026-12-14: z and
// the rate about x repeat every step (front-back, pitch), x every stride
// (lateral); z rises after foot contact; d(tilt_acc)/dt follows +gx.
// Earlier builds used forward = x, lateral = -z and measured the inclination
// in the frontal plane: do not use pelvis_tilt_deg or pp_imu_* of those logs.
#define PELVIS_AXIS_VERTICAL    1
#define PELVIS_SIGN_VERTICAL    (1.0f)
#define PELVIS_AXIS_FORWARD     2
#define PELVIS_SIGN_FORWARD     (1.0f)
#define PELVIS_AXIS_LATERAL     0
#define PELVIS_SIGN_LATERAL     (1.0f)

/* Complementary filter time constant (s). Was a fixed per-sample weight of
 * 0.98 at 100 Hz, i.e. tau = 0.01*0.98/0.02 = 0.49 s; now written in time so
 * it does not change with the IMU rate. */
#define PELVIS_CF_TAU_S         (0.49f)

/* IMU data older than this is considered lost (safeguard and logging). */
#define PELVIS_IMU_TIMEOUT_US   (50000UL)

/* Nano side: IMU sampling (BMI270, Nano 33 BLE Rev2).
 * Tests on a spare Nano (codigos/Nano_IMU_rate_test, Nano_IMU_odr_test):
 * the library read took 10.7 ms per sample (100 kHz I2C, double reads), which
 * limited the exo to ~48 Hz. Now: internal I2C at 400 kHz, one 12-byte burst
 * read (~0.5 ms), sensor at 200 Hz with the normal filter (3 dB cutoff 89 Hz
 * acc / 77 Hz gyro, BMI270 datasheet tables 7 and 10; the library's OSR2 mode
 * halves it), accelerometer +-8 g (impacts; Bouten 1997, Ancillao 2018).
 * Values written right after IMU.begin() and read back (flag in the message). */
#define NANO_IMU_FAST            1          // 0 = original library read (100 Hz, +-4 g, OSR2)
#define NANO_IMU_PERIOD_US       (5000UL)   // nominal sample period (sensor reports 199.68 Hz)
#define NANO_IMU_I2C_HZ          (400000UL)
#define NANO_IMU_ACC_CONF        (0xA9)     // filter_perf=1, bwp=normal(2), odr=200 Hz(9)
#define NANO_IMU_GYR_CONF        (0xA9)     // filter_perf=1, noise_perf=0, bwp=normal(2), odr=200 Hz(9)
#define NANO_IMU_ACC_RANGE       (0x02)     // BMI2_ACC_RANGE_8G
#define PELVIS_ACC_LSB_PER_G     (4096.0f)  // +-8 g
#define PELVIS_GYR_LSB_PER_DPS   (16.384f)  // +-2000 deg/s (library default, unchanged)

/* Nano 33 BLE revision: Rev2 boards carry a BMI270 + BMM150, the original
 * board carries an LSM9DS1. Uncomment for Rev2 (needs the library
 * "Arduino_BMI270_BMM150"). Original board: no library needed, the LSM9DS1
 * is read directly in PelvisImu.cpp. (CHECK the silkscreen)               */
#define NANO33_IMU_BMI270    // Nano 33 BLE Rev2 (confirmed)

/* ------------------------------------------------------------------------
 * 4) Phase-portrait estimator (Choi et al., Sensors 2023, 23:8276)
 * ------------------------------------------------------------------------ */
#define PP_ALPHA               (2.5f)   // cutoff = ALPHA * gait frequency (Choi: 2.5)
#define PP_FILTER_ORDER        (2)      // Butterworth order (n = 2 inferred from Choi's 0.761 rad delay)
#define PP_NORM_POLE_1KHZ      (0.98f)  // pole of the normalization IIR at 1 kHz (Choi: 0.98)
#define PP_PHASE_OFFSET_PCT    (17.0f)  // phi_off: heel strike after max hip flexion, % of cycle.
                                        // Starting value from Choi 2023 (HS ~17 %); IDENTIFY from your data.
#define PP_TOE_OFF_PCT         (60.0f)  // toe-off position in the cycle (after HS), %. IDENTIFY from your data.
#define PP_INITIAL_STRIDE_MS   (1100.0f)// initial guess of the stride period
#define PP_MIN_STRIDE_MS       (600.0f) // safeguard: valid stride period range
#define PP_MAX_STRIDE_MS       (2000.0f)
#define PP_MIN_AMPLITUDE_DEG   (5.0f)   // half range of the angle below which the gait is not trusted
#define PP_STRIDES_TO_VALID    (2)      // strides needed after start before the phase is trusted

/* ------------------------------------------------------------------------
 * 5) SD-card logger (Teensy 4.1 built-in slot)
 * ------------------------------------------------------------------------
 *  A new file LOGnnn.BIN is opened when a trial starts in the app and closed
 *  when the trial stops. STOP THE TRIAL IN THE APP BEFORE SWITCHING OFF,
 *  otherwise the end of the file is not written.
 *  Convert with tools/oexlog_to_csv.py.
 */
#define DATALOG_ENABLE         1
#define DATALOG_AUTO_WITH_TRIAL 1     // 1: also log automatically during a trial; 0: only the GUI buttons
#define DATALOG_DECIMATION     1                      // 1 = every control loop (500 Hz)
#define DATALOG_PREALLOC_BYTES (300UL * 1024UL * 1024UL) // ~ 30 min at 500 Hz
#define DATALOG_RING_BYTES     (64 * 1024)

/* ------------------------------------------------------------------------
 * 6) Static FSR calibration (standing still) and standing posture
 * ------------------------------------------------------------------------
 *  Original OpenExo: the FSR calibration takes the min/max of each sensor over
 *  5 s and expects the person to WALK. If the person stands still (which is
 *  what happens when "Start Trial" sends the calibration), max ~ min and the
 *  calibrated value explodes (huge or negative readings, no ground contact).
 *
 *  With FSR_STATIC_CALIBRATION = 1 the person STANDS STILL, weight on both
 *  feet, during the 5 s window:
 *    loaded level   = mean raw reading during the window
 *    calibrated FSR = (raw - unloaded) / (loaded - unloaded)
 *  (heel: raw ADC, unloaded = FSR_UNLOADED_ADC; toe: regressed value,
 *  unloaded = 0 because the regression already clamps it to 0)
 *  so ~1 = standing load, ~0 = foot in the air, >1 = single support.
 *  The step-based refinement is skipped (contact detection works at once).
 *  If a sensor is not loaded (loaded - unloaded < FSR_MIN_LOADED_SPAN_ADC)
 *  its calibration is rejected and fsr_cal_ok = 0 in the log.
 *
 *  During the same window the hip angle and pelvis tilt are averaged; that
 *  standing posture becomes the zero of the logged / GUI hip angle.
 */
#define FSR_STATIC_CALIBRATION   1
#define FSR_UNLOADED_ADC         (0.0f)  // raw ADC with the foot in the air (CHECK: L/R_*_fsr_raw in the log)
#define FSR_MIN_LOADED_SPAN_ADC  (30.0f) // heel FSR (raw ADC): minimum loaded - unloaded difference to accept
#define FSR_REG_MIN_LOADED       (0.5f)  // toe FSR (regressed units, 0 when unloaded): minimum standing level to accept (CHECK)
#define STAND_MAX_STD_DEG        (2.0f)  // hip angle std during the window above this -> person moved (stand_ok = 0)

/* ------------------------------------------------------------------------
 * 6b) FSR ground contact with levels learned while walking
 * ------------------------------------------------------------------------
 *  The static calibration takes 0 as the unloaded level. Some heel FSRs never
 *  unload in swing (left heel 3300-4090 of 4095 in LOG003/005/007), so the
 *  heel looked loaded all the time and no ground strike was detected.
 *  With FSR_ADAPTIVE_RANGE = 1 each FSR keeps a running max (loaded) and min
 *  (unloaded): a new extreme is taken at once, otherwise both relax towards
 *  the reading with time constant FSR_ADAPT_TAU_S. Contact is a Schmitt
 *  trigger on (raw - min) / (max - min) (FsrAdaptiveRange.h). Starts from the
 *  static calibration; needs a few strides to settle (~10 s on a preloaded heel).
 *  Offline on LOG003/005/007 (11-14/12/2026): strikes detected 96-100 %
 *  (0 % on the left with the static range), +5 to +9 ms.
 *  The heel uses higher thresholds: a preloaded heel rises again in mid swing.
 */
#define FSR_ADAPTIVE_RANGE        1
#define FSR_ADAPT_TAU_S           (10.0f)  // relaxation of the loaded / unloaded levels (s)
#define FSR_ADAPT_MIN_SPAN_FRAC   (0.05f)  // max - min below this fraction of the standing level: hold the contact state
#define FSR_MIN_STATE_MS          (80.0f)  // minimum time between two contact changes of one FSR
#define FSR_HEEL_CONTACT_LO       (0.50f)  // heel: contact off below this (normalised)
#define FSR_HEEL_CONTACT_HI       (0.90f)  // heel: contact on above this
#define FSR_TOE_CONTACT_LO        (0.35f)  // toe: contact off below this
#define FSR_TOE_CONTACT_HI        (0.65f)  // toe: contact on above this

/* ------------------------------------------------------------------------
 * 7) AK60v3 feedback format
 * ------------------------------------------------------------------------
 *  The trial logs of 2026-12-01 show the AK60v3 replies in the CubeMars
 *  "servo" layout (signed int16 fields), not in the MIT layout the original
 *  code decoded: the current field was always 0x0000 or 0xFFFF (0 or -0.01 A
 *  as int16), decoded as -10.3 A / +319 A. The angle was off by a factor and
 *  an offset. With AK60V3_SERVO_FEEDBACK = 1 the reply is read as
 *    buf[0..1] position int16 x AK60V3_POS_LSB_DEG  (deg, output shaft)
 *    buf[2..3] speed    int16 x AK60V3_SPD_LSB_ERPM (electrical rpm)
 *    buf[4..5] current  int16 x AK60V3_CUR_LSB_A    (A)
 *    buf[6] temperature (deg C), buf[7] error code (logged raw)
 *  CHECK on the bench: turn the joint by a known angle (e.g. 90 deg with a
 *  protractor) and compare with hip_abs_deg in the log; check the scale
 *  factors against the CubeMars manual of your motor/firmware.
 */
#define AK60V3_SERVO_FEEDBACK    1
#define AK60V3_POS_LSB_DEG       (0.1f)
#define AK60V3_SPD_LSB_ERPM      (10.0f)
#define AK60V3_CUR_LSB_A         (0.01f)
#define AK60V3_POLE_PAIRS        (14.0f) // CHECK (manual); only affects the logged velocity
#define AK60V3_GEAR_RATIO        (6.0f)  // internal reduction; only affects the logged velocity

/* ------------------------------------------------------------------------
 * 8) AK60v3 protocol per CubeMars "V3 Drive Software User Manual" V1.0.1
 * ------------------------------------------------------------------------
 *  - Feedback frames: extended ID = function<<8 | drive ID. 0x29 = state
 *    (periodic, 1-2000 Hz, set in the CubeMars tool), 0x2C = start-up frame
 *    (payload 0xFA..0xFD, NOT a state sample) (manual p. 34).
 *  - byte 7 = error code: 0 ok, 1 motor over-temp, 2 over-current,
 *    3 over-voltage, 4 under-voltage, 5 encoder, 6 MOSFET over-temp,
 *    7 stall (p. 35); 0x77 = disable acknowledge (p. 29).
 *  - MIT command torque field: output torque in N.m, range +-12 for the
 *    AK60-6; position +-12.56 rad; speed +-60 rad/s (table p. 31).
 */
#define AK60V3_MIT_TORQUE_FIELD  1       // 1: send torque (N.m, +-12) as the manual; 0: original (current on +-10.3 A, ~+5% torque)
#define AK60V3_T_MAX_NM          (12.0f)
#define AK60V3_P_MAX_RAD         (12.56f)
#define AK60V3_V_MAX_RADS        (60.0f)
#define AK60V3_FN_STATE          (0x29)
#define AK60V3_FN_STARTUP        (0x2C)
#define AK60V3_DISABLE_ACK       (0x77)
#define AK60V3_ERR_TRIP_FRAMES   (5)     // consecutive frames with error 1..7 -> motor error (torque off)

/* CAN: read the motor feedback also while the motor is disabled, so the
 * encoder is logged without torque (original code read only when enabled). */
#define CAN_READ_WHEN_DISABLED   1

/* Teensy -> Nano real-time I2C. At 100 kHz each 24-byte send blocked the
 * loop ~4.4 ms (LOG004-006). 400 kHz is within the I2C fast mode of both
 * MCUs; set back to 100000 if the GUI stops receiving data. */
#define RT_I2C_CLOCK_HZ          (400000)

#endif
