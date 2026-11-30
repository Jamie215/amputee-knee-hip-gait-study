/*
 * GAITIMU legacy-dual PERIPHERAL (shank)  -- v2: triggered sampling + raw gyro
 * Board: Arduino Nano 33 BLE Rev2  (onboard BMI270; magnetometer unused)
 *
 * Ported from DualIMU_Goniometer/peripheral_imu. What changed in v2:
 *   - The peripheral no longer free-runs at 50 Hz. It samples its IMU only when the
 *     central sends a SYNC TOKEN ('T' + 1 sequence byte) and replies with a packet
 *     carrying that same sequence number. The central reads its own IMU at the same
 *     moment, so the two samples can be paired exactly (see docs/protocol.md).
 *   - The packet also carries the bias-corrected raw gyro (rad/s) and this board's
 *     own sample timestamp (micros at the middle of the IMU read).
 * Unchanged: collect-on-demand ('S' keepalive / 'X' idle), the handedness fix, the
 * Mahony filter and its soft accelerometer gate, the sensor-fault guard, the
 * watchdogs, the LED codes and the PDiag health frame (0xAB, byte-identical).
 *
 * Commands from the central (Central TX D1 -> Peripheral RX D0):
 *   'S'          keepalive / start (activates; calibrates gyro bias, ~3 s, board still)
 *   'X'          idle now
 *   'T', seq     sync token: sample now and reply with a v2 shank frame for seq
 *
 * v2 shank frame (48 bytes), Peripheral TX D1 -> Central RX D0:
 *   [0]      0xAC header
 *   [1]      seq (uint8, echoed from the token)
 *   [2..5]   uint32 t_us   peripheral micros() at the middle of the IMU read
 *   [6..21]  float q0..q3  Mahony orientation (w, x, y, z)
 *   [22..33] float ax,ay,az  accelerometer, g (handedness-corrected)
 *   [34..45] float gx,gy,gz  gyroscope, rad/s (handedness-corrected, bias removed)
 *   [46]     status: 1 = good sample, 0 = rejected by the fault guard / not ready
 *   [47]     XOR of [1..46]
 * Byte order little-endian (native on the nRF52840). MUST match central_imu.ino.
 *
 * NOT TESTED ON HARDWARE from the development session: flash both boards and check
 * with `gaitimu record --port <port> --monitor` (see firmware/README.md).
 */

#include "Arduino_BMI270_BMM150.h"

// Optional: speed up the internal I2C bus to the IMU (default ~100 kHz). A faster bus
// shortens each read (measured ~8-11 ms at the default) and so tightens the pairing.
// Off by default until verified on the bench.
#define FAST_I2C 0
#if FAST_I2C
#include <Wire.h>
#endif

const float TWO_KP = 2.0f * 0.5f;
const float TWO_KI = 2.0f * 0.02f;
float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
unsigned long lastMicros = 0;

// --------------------------------------------------------------------------- //
// Diagnostics: identical PDiag struct to v1 so the central's relay is unchanged.
// --------------------------------------------------------------------------- //
#define DIAG 1
const unsigned long DIAG_PERIOD_MS = 1000;

struct __attribute__((packed)) PDiag {
  uint32_t upMs;
  uint16_t pktsSent;
  uint16_t keepalives;
  uint16_t rateReinits;
  uint16_t stallReinits;
  uint16_t beginFails;
  uint16_t lastReinitMs;
  uint32_t loopMaxUs;
  uint32_t sendLateMaxUs;   // v2: max time from token received to packet written
  uint32_t sendLateAvgUs;   // v2: mean of the same
  int16_t  gyroMaxDps;
  int16_t  gyroAvgDps10;
  int16_t  accMinMg;
  int16_t  accMaxMg;
  int16_t  integDps10;
  int16_t  biasDps100;
  uint16_t badSamples;
  uint16_t readMaxMs;
  uint8_t  biasOk;
  uint8_t  active;
};
const uint8_t HDR_PDIAG = 0xAB;
const uint8_t HDR_SHANK_V2 = 0xAC;
const int SHANK_V2_LEN = 48;

uint16_t dPkts = 0, dKeepalives = 0, dBad = 0;
unsigned long dReadMax = 0;
uint16_t dRateReinits = 0, dStallReinits = 0, dBeginFails = 0, dLastReinitMs = 0;
unsigned long dLoopMax = 0, dLateMax = 0, dLateSum = 0;
float dGyroMax = 0, dGyroSum = 0, dAccMin = 99, dAccMax = 0;
float dBiasMax = 0;
uint8_t dBiasOk = 0;
unsigned long lastLoopUs = 0, lastDiagMs = 0;

float gyroBias[3] = {0.0f, 0.0f, 0.0f};
const float BIAS_SANITY_DPS = 3.0f;

const float ACC_TRUST_FULL_G = 0.10f;
const float ACC_TRUST_ZERO_G = 0.60f;

const unsigned long STALL_WARN_MS   = 250;
const unsigned long REINIT_EVERY_MS = 500;
unsigned long lastSampleMs = 0;
unsigned long lastReinitMs = 0;

const unsigned long RATE_WINDOW_MS         = 1000;
const unsigned long MIN_SAMPLES_PER_WINDOW = 30;
unsigned long sampleCount  = 0;
unsigned long rateWindowMs = 0;

const unsigned long READ_MAX_US     = 50000;
const float ACC_MIN_G               = 0.25f;
const float ACC_MAX_G               = 4.0f;
const float GYRO_CONTRA_DPS         = 1000.0f;
const float GYRO_CONTRA_ACC_TOL_G   = 0.15f;
const unsigned long SENSOR_DEAD_MS  = 5000;
unsigned long lastGoodMs = 0;

bool active = false;
unsigned long lastCmdMs = 0;
const unsigned long CMD_TIMEOUT_MS = 1000;

const unsigned long HEARTBEAT_MS = 150;
const unsigned long IDLE_BLINK_MS = 700;
bool ledState = false;
unsigned long lastBlinkMs = 0;

// Token parser state: 'T' is followed by exactly one sequence byte (any value).
bool awaitingSeq = false;
unsigned long lastTokenMs = 0;     // watchdogs only judge the sensor while tokens arrive
unsigned long tokenCount = 0;      // tokens answered in the current rate window
const unsigned long TOKENS_ACTIVE_MS = 100;

// Arduino_BMI270_BMM150 returns a REFLECTED (left-handed) frame; negate x of
// accel AND gyro to restore a right-handed frame. DO NOT REMOVE.
inline void readAccel(float &ax, float &ay, float &az) {
  IMU.readAcceleration(ax, ay, az); ax = -ax;
}
inline void readGyro(float &gx, float &gy, float &gz) {
  IMU.readGyroscope(gx, gy, gz); gx = -gx;
}

void calibrateGyroBias() {
  const int N = 300;
  float sx = 0, sy = 0, sz = 0;
  int got = 0;
  unsigned long t0 = millis();
  while (got < N && millis() - t0 < 4000) {
    if (IMU.gyroscopeAvailable()) {
      float gx, gy, gz;
      readGyro(gx, gy, gz);
      sx += gx; sy += gy; sz += gz; got++;
    }
  }
  if (got > 0) {
    float bx = sx / got, by = sy / got, bz = sz / got;
    float m = max(fabs(bx), max(fabs(by), fabs(bz)));
    dBiasMax = m;
    dBiasOk = (m <= BIAS_SANITY_DPS);
    if (m <= BIAS_SANITY_DPS) {
      gyroBias[0] = bx; gyroBias[1] = by; gyroBias[2] = bz;
    }
  }
}

void seedFromAccel(float ax, float ay, float az) {
  float roll  = atan2(ay, az);
  float pitch = atan2(-ax, sqrt(ay * ay + az * az));
  float cr = cos(roll * 0.5f),  sr = sin(roll * 0.5f);
  float cp = cos(pitch * 0.5f), sp = sin(pitch * 0.5f);
  q0 = cr * cp; q1 = sr * cp; q2 = cr * sp; q3 = -sr * sp;
}

void mahonyUpdate(float gx, float gy, float gz,
                  float ax, float ay, float az, float dt) {
  float amag = sqrt(ax * ax + ay * ay + az * az);
  if (amag > 1e-6f) {
    float err = fabs(amag - 1.0f);
    float trust;
    if (err <= ACC_TRUST_FULL_G)      trust = 1.0f;
    else if (err >= ACC_TRUST_ZERO_G) trust = 0.0f;
    else trust = (ACC_TRUST_ZERO_G - err) / (ACC_TRUST_ZERO_G - ACC_TRUST_FULL_G);

    if (trust > 0.0f) {
      float recipNorm = 1.0f / amag;
      ax *= recipNorm; ay *= recipNorm; az *= recipNorm;
      float halfvx = q1 * q3 - q0 * q2;
      float halfvy = q0 * q1 + q2 * q3;
      float halfvz = q0 * q0 - 0.5f + q3 * q3;
      float halfex = (ay * halfvz - az * halfvy) * trust;
      float halfey = (az * halfvx - ax * halfvz) * trust;
      float halfez = (ax * halfvy - ay * halfvx) * trust;
      if (TWO_KI > 0.0f) {
        integralFBx += TWO_KI * halfex * dt;
        integralFBy += TWO_KI * halfey * dt;
        integralFBz += TWO_KI * halfez * dt;
        gx += integralFBx; gy += integralFBy; gz += integralFBz;
      }
      gx += TWO_KP * halfex; gy += TWO_KP * halfey; gz += TWO_KP * halfez;
    }
  }
  gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
  float qa = q0, qb = q1, qc = q2;
  q0 += (-qb * gx - qc * gy - q3 * gz);
  q1 += ( qa * gx + qc * gz - q3 * gy);
  q2 += ( qa * gy - qb * gz + q3 * gx);
  q3 += ( qa * gz + qb * gy - qc * gx);
  float recipNorm = 1.0f / sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
}

void setup() {
  Serial1.begin(115200);        // board-to-board link (must match central)
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  for (int i = 0; i < 3; i++) {   // boot blink: confirms this firmware is running
    digitalWrite(LED_BUILTIN, HIGH); delay(60);
    digitalWrite(LED_BUILTIN, LOW);  delay(120);
  }
  if (!IMU.begin()) {
    for (int i = 0; i < 10; i++) { digitalWrite(LED_BUILTIN, HIGH); delay(150);
                                   digitalWrite(LED_BUILTIN, LOW);  delay(150); }
    NVIC_SystemReset();
  }
#if FAST_I2C
  Wire1.setClock(400000);       // the Nano 33 BLE's IMU sits on the internal Wire1 bus
#endif
}

void reinitSeed(unsigned long timeout_ms) {
  lastMicros = micros();
  integralFBx = integralFBy = integralFBz = 0.0f;
  unsigned long t0 = millis();
  while (!IMU.accelerationAvailable() && millis() - t0 < timeout_ms) { ; }
  if (IMU.accelerationAvailable()) {
    float ax, ay, az;
    readAccel(ax, ay, az);
    seedFromAccel(ax, ay, az);
  }
}

void activate() {
  calibrateGyroBias();
  reinitSeed(2000);
  lastSampleMs = millis();
  lastGoodMs   = millis();
  rateWindowMs = millis();
  lastCmdMs    = millis();          // after the ~3 s calibration, so we don't time out
  awaitingSeq  = false;
  while (Serial1.available()) Serial1.read();   // drop tokens queued while calibrating
  active = true;
}

void reinitIMU(bool lowRate) {
  unsigned long t0 = millis();
  if (lowRate) dRateReinits++; else dStallReinits++;
  if (!IMU.begin()) dBeginFails++;
#if FAST_I2C
  Wire1.setClock(400000);
#endif
  reinitSeed(300);
  lastSampleMs = millis();
  lastReinitMs = millis();
  dLastReinitMs = (uint16_t)(millis() - t0);
}

void sendShankV2(uint8_t seq, uint32_t tUs, const float acc[3], const float gyr[3], bool good) {
  const float z[4] = {0, 0, 0, 0};
  const float q[4] = {q0, q1, q2, q3};
  uint8_t pkt[SHANK_V2_LEN];
  pkt[0] = HDR_SHANK_V2;
  pkt[1] = seq;
  memcpy(&pkt[2], &tUs, 4);
  memcpy(&pkt[6],  good ? q : z, 16);
  memcpy(&pkt[22], good ? acc : z, 12);
  memcpy(&pkt[34], good ? gyr : z, 12);
  pkt[46] = good ? 1 : 0;
  uint8_t cs = 0;
  for (int i = 1; i <= 46; i++) cs ^= pkt[i];
  pkt[47] = cs;
  Serial1.write(pkt, SHANK_V2_LEN);   // 48 B at 50 Hz = ~21% of the 115200 link
  dPkts++;
}

// Sample the IMU right now (in response to a token) and reply.
void sampleAndReply(uint8_t seq, unsigned long tokenUs) {
  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  bool ready = IMU.accelerationAvailable() && IMU.gyroscopeAvailable();
  unsigned long r0 = micros();
  readAccel(ax, ay, az);
  readGyro(gx, gy, gz);                       // deg/s, handedness-corrected
  unsigned long r1 = micros();
  unsigned long readUs = r1 - r0;
  uint32_t tSample = r0 + readUs / 2;         // middle of the read
  gx -= gyroBias[0]; gy -= gyroBias[1]; gz -= gyroBias[2];

  float gm = sqrt(gx * gx + gy * gy + gz * gz);
  float am = sqrt(ax * ax + ay * ay + az * az);
  if (gm > dGyroMax) dGyroMax = gm;
  dGyroSum += gm;
  if (am < dAccMin) dAccMin = am;
  if (am > dAccMax) dAccMax = am;
  if (readUs > dReadMax) dReadMax = readUs;
  if (ready) lastSampleMs = millis();         // the sensor produced new data (stall watchdog)

  bool good = ready
           && readUs <= READ_MAX_US
           && am >= ACC_MIN_G && am <= ACC_MAX_G
           && gm < 2000.0f
           && !(gm > GYRO_CONTRA_DPS && fabs(am - 1.0f) < GYRO_CONTRA_ACC_TOL_G);
  float acc[3] = {ax, ay, az};
  float gyr[3] = {gx * DEG_TO_RAD, gy * DEG_TO_RAD, gz * DEG_TO_RAD};
  if (good) {
    unsigned long now = micros();
    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;
    if (dt <= 0 || dt > 0.5f) dt = 1.0f / 50.0f;
    mahonyUpdate(gyr[0], gyr[1], gyr[2], ax, ay, az, dt);
    sampleCount++;
    lastGoodMs = millis();
  } else {
    dBad++;
  }
  sendShankV2(seq, tSample, acc, gyr, good);
  unsigned long late = micros() - tokenUs;   // token -> packet written
  if (late > dLateMax) dLateMax = late;
  dLateSum += late;
}

#if DIAG
void sendDiag() {
  PDiag d;
  d.upMs = millis();
  d.pktsSent = dPkts;
  d.keepalives = dKeepalives;
  d.rateReinits = dRateReinits;
  d.stallReinits = dStallReinits;
  d.beginFails = dBeginFails;
  d.lastReinitMs = dLastReinitMs;
  d.loopMaxUs = dLoopMax;
  d.sendLateMaxUs = dLateMax;
  d.sendLateAvgUs = dPkts ? dLateSum / dPkts : 0;
  d.gyroMaxDps = (int16_t)min(dGyroMax, 32767.0f);
  d.gyroAvgDps10 = (int16_t)min(dPkts ? dGyroSum / dPkts * 10 : 0.0f, 32767.0f);
  d.accMinMg = (int16_t)min(dAccMin * 1000, 32767.0f);
  d.accMaxMg = (int16_t)min(dAccMax * 1000, 32767.0f);
  float integ = sqrt(integralFBx * integralFBx + integralFBy * integralFBy +
                     integralFBz * integralFBz) * RAD_TO_DEG * 10;
  d.integDps10 = (int16_t)min(integ, 32767.0f);
  d.biasDps100 = (int16_t)min(dBiasMax * 100, 32767.0f);
  d.badSamples = dBad;
  d.readMaxMs = (uint16_t)min(dReadMax / 1000UL, 65535UL);
  d.biasOk = dBiasOk;
  d.active = active;

  uint8_t frame[sizeof(PDiag) + 2];
  frame[0] = HDR_PDIAG;
  memcpy(&frame[1], &d, sizeof(PDiag));
  uint8_t cs = 0;
  for (unsigned i = 1; i <= sizeof(PDiag); i++) cs ^= frame[i];
  frame[sizeof(PDiag) + 1] = cs;
  Serial1.write(frame, sizeof(frame));

  dPkts = dKeepalives = dBad = 0;
  dReadMax = 0;
  dLoopMax = dLateMax = dLateSum = 0;
  dGyroMax = dGyroSum = 0; dAccMin = 99; dAccMax = 0;
}
#endif

void loop() {
  unsigned long loopNow = micros();
  if (active && lastLoopUs != 0 && loopNow - lastLoopUs > dLoopMax) dLoopMax = loopNow - lastLoopUs;
  lastLoopUs = loopNow;

  // Commands and sync tokens. A token is answered immediately so the sample is taken
  // as close as possible to the moment the central sampled its own IMU.
  while (Serial1.available()) {
    uint8_t c = Serial1.read();
    unsigned long tokenUs = micros();
    if (awaitingSeq) {
      awaitingSeq = false;
      if (active) {
        sampleAndReply(c, tokenUs);
        lastTokenMs = millis();
        tokenCount++;
      }
      continue;
    }
    if (c == 'T') { awaitingSeq = true; }
    else if (c == 'S') { lastCmdMs = millis(); dKeepalives++; if (!active) activate(); }
    else if (c == 'X') { active = false; }
  }

#if DIAG
  // Sent between tokens: right after answering one we have ~15 ms before the next.
  if (active && millis() - lastDiagMs >= DIAG_PERIOD_MS) {
    lastDiagMs = millis();
    sendDiag();
    lastLoopUs = micros();
  }
#endif

  if (!active || (millis() - lastCmdMs > CMD_TIMEOUT_MS)) {
    active = false;
    if (millis() - lastBlinkMs >= IDLE_BLINK_MS) {
      lastBlinkMs = millis();
      ledState = !ledState;
      digitalWrite(LED_BUILTIN, ledState);
    }
    return;
  }

  // The watchdogs below judge the SENSOR, so they only run while the central is
  // actually sending tokens (it may still be calibrating, or the link may be down).
  bool tokensFlowing = (millis() - lastTokenMs) <= TOKENS_ACTIVE_MS;
  if (!tokensFlowing) {
    lastGoodMs = millis();
    lastSampleMs = millis();
  }

  if (millis() - lastGoodMs > SENSOR_DEAD_MS) NVIC_SystemReset();

  unsigned long tw = millis();
  if (tw - rateWindowMs >= RATE_WINDOW_MS) {
    // Tokens arrive at 50 Hz. Plenty of tokens but few good samples = degraded sensor.
    if (tokenCount >= 40 && sampleCount < MIN_SAMPLES_PER_WINDOW) reinitIMU(true);
    sampleCount = 0;
    tokenCount = 0;
    rateWindowMs = millis();
  }

  unsigned long nowMs = millis();
  if (nowMs - lastSampleMs > STALL_WARN_MS) {
    digitalWrite(LED_BUILTIN, HIGH);          // SOLID on = sensor stalled
    if (nowMs - lastReinitMs > REINIT_EVERY_MS) reinitIMU(false);
  } else if (nowMs - lastBlinkMs >= HEARTBEAT_MS) {
    lastBlinkMs = nowMs;
    ledState = !ledState;
    digitalWrite(LED_BUILTIN, ledState);
  }
}
