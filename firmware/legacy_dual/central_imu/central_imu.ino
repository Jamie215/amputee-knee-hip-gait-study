/*
 * GAITIMU legacy-dual CENTRAL (thigh)  -- v2: triggered, sequence-matched sampling
 * Board: Arduino Nano 33 BLE Rev2  (onboard BMI270; magnetometer unused)
 *
 * Ported from DualIMU_Goniometer/central_imu. What changed in v2:
 *   - Every 20 ms (50 Hz) this board sends the peripheral a SYNC TOKEN ('T' + a
 *     sequence byte), reads its own IMU at the same moment, then WAITS (up to
 *     SYNC_TIMEOUT_US) for the peripheral's reply carrying the same sequence number.
 *     The two samples are paired by sequence number -- never "thigh now + whatever
 *     shank packet arrived last", which could be up to ~20 ms apart.
 *   - Both boards also stream their bias-corrected raw gyro (rad/s), which the
 *     joint-constraint angle method needs, and each sample's own timestamp.
 * Unchanged: collect-on-demand (runs only while the USB port is open, 'S' keepalive
 * to the peripheral), the handedness fix, the Mahony filter, the one-write line, and
 * the '# CDIAG' / '# PDIAG' diagnostics.
 *
 * PC line (EMIT_D_LINE = 0, default): 'G' + 24 comma-separated fields
 *   G,seq,t_thigh_us,tw,tx,ty,tz,tax,tay,taz,tgx,tgy,tgz,
 *     t_shank_us,sw,sx,sy,sz,sax,say,saz,sgx,sgy,sgz,pair_us
 *   seq         this tick's sequence number (uint16, wraps)
 *   t_thigh_us  central micros() at the middle of its IMU read
 *   tw..tz      thigh Mahony quaternion (w,x,y,z);  tax..taz accel (g);  tgx..tgz gyro (rad/s)
 *   t_shank_us  PERIPHERAL micros() at the middle of its read (its own clock), 0 = no match
 *   s*          shank quaternion / accel / gyro, all 0 when there is no valid match
 *   pair_us     token sent -> matching reply parsed (central clock); 0 = timed out
 *
 * EMIT_D_LINE = 1 emits the old 18-field 'D' line instead (same paired data), so the
 * old knee_gui.py keeps working. Either way BOTH boards must run v2 (the peripheral
 * packet changed: 0xAC, 48 bytes -- see peripheral_imu.ino and docs/protocol.md).
 *
 * Axis note: Arduino_BMI270_BMM150 returns a reflected (left-handed) frame; x of
 * accel AND gyro is negated to restore det +1. DO NOT REMOVE.
 *
 * Wiring (unchanged): Peripheral TX(D1)->Central RX(D0), Central TX(D1)->Peripheral
 * RX(D0), GND<->GND.
 *
 * NOT TESTED ON HARDWARE from the development session: flash both boards and check
 * with `gaitimu record --port <port> --monitor` (see firmware/README.md).
 */

#include "Arduino_BMI270_BMM150.h"

#define EMIT_D_LINE 0   // 1 = legacy 'D' lines for the old GUI
#define FAST_I2C 0      // 1 = 400 kHz IMU bus (shorter reads); verify on the bench first
#if FAST_I2C
#include <Wire.h>
#endif

const float TWO_KP = 2.0f * 0.5f;
const float TWO_KI = 2.0f * 0.02f;
float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
unsigned long lastMicros = 0;

float gyroBias[3] = {0.0f, 0.0f, 0.0f};
const float BIAS_SANITY_DPS = 3.0f;

const float ACC_TRUST_FULL_G = 0.10f;
const float ACC_TRUST_ZERO_G = 0.60f;

// Timing budget per 20 ms tick (measured on v1 hardware): IMU read ~8-11 ms on each
// board, 48-byte reply ~4.2 ms at 115200, one-write line ~1-2 ms. The reply therefore
// lands ~15 ms after the token; 17 ms leaves margin while still fitting the tick.
const unsigned long EMIT_PERIOD_US  = 20000;   // 50 Hz
const unsigned long SYNC_TIMEOUT_US = 17000;
unsigned long lastEmitUs = 0;
uint16_t seq = 0;

#define DIAG 1
const unsigned long DIAG_PERIOD_MS = 1000;

struct __attribute__((packed)) PDiag {   // MUST match peripheral_imu.ino byte for byte
  uint32_t upMs;
  uint16_t pktsSent;
  uint16_t keepalives;
  uint16_t rateReinits;
  uint16_t stallReinits;
  uint16_t beginFails;
  uint16_t lastReinitMs;
  uint32_t loopMaxUs;
  uint32_t sendLateMaxUs;
  uint32_t sendLateAvgUs;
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
const uint8_t HDR_SHANK_V2 = 0xAC;
const uint8_t HDR_PDIAG = 0xAB;
const int SHANK_V2_LEN = 48;
const int PDIAG_FRAME_LEN = sizeof(PDiag) + 2;
PDiag pdiag;
bool pdiagFresh = false;

// Window counters (reset every DIAG_PERIOD_MS).
unsigned long dEmits = 0, dImuMiss = 0, dMatched = 0, dTimeouts = 0, dWrongSeq = 0, dShankBad = 0;
unsigned long dEmitMin = 0xFFFFFFFF, dEmitMax = 0, dEmitSum = 0, dEmitN = 0;
unsigned long dImuMax = 0, dImuSum = 0, dPrintMax = 0, dPrintSum = 0;
unsigned long dPairMax = 0, dPairSum = 0;
unsigned long dFramesOk = 0, dCsFail = 0, dSkipped = 0, dPdiagOk = 0;
int dRxMax = 0;
float dGyroMax = 0, dAccMin = 99, dAccMax = 0;
unsigned long lastEmitTnow = 0, lastDiagMs = 0, lastDiagWriteUs = 0;
bool skipEmitIv = false;

bool collecting = false;
unsigned long lastKeepAliveMs = 0;
const unsigned long KEEPALIVE_MS = 200;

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
  Serial.begin(115200);
  Serial1.begin(115200);
  while (!Serial) { ; }
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  if (!IMU.begin()) {
    Serial.println("ERR,IMU init failed");
    while (1) { ; }
  }
#if FAST_I2C
  Wire1.setClock(400000);
#endif
  Serial.println("# CENTRAL fw: gaitimu-legacy-dual-v2 (token-synced, raw gyro)");
#if EMIT_D_LINE
  Serial.println("# CENTRAL cols: D,t_thigh_us,tw,tx,ty,tz,tax,tay,taz,"
                 "t_shank_recv_us,sw,sx,sy,sz,sax,say,saz,age_us");
#else
  Serial.println("# CENTRAL cols: G,seq,t_thigh_us,tw,tx,ty,tz,tax,tay,taz,tgx,tgy,tgz,"
                 "t_shank_us,sw,sx,sy,sz,sax,say,saz,sgx,sgy,sgz,pair_us");
#endif
  lastMicros = micros();
}

void startCollecting() {
  Serial1.write('S');
  Serial.println("# collecting: calibrating, hold still ~3 s");
  calibrateGyroBias();
  Serial.print("# central gyro bias dps: ");
  Serial.print(gyroBias[0], 3); Serial.print(',');
  Serial.print(gyroBias[1], 3); Serial.print(',');
  Serial.println(gyroBias[2], 3);
  unsigned long t0 = millis();
  while (!IMU.accelerationAvailable() && millis() - t0 < 2000) { ; }
  if (IMU.accelerationAvailable()) {
    float ax, ay, az;
    readAccel(ax, ay, az);
    seedFromAccel(ax, ay, az);
  }
  lastMicros = micros();
  lastEmitUs = micros();
  collecting = true;
  digitalWrite(LED_BUILTIN, HIGH);
}

void stopCollecting() {
  Serial1.write('X');
  collecting = false;
  digitalWrite(LED_BUILTIN, LOW);
}

struct LineBuf : public Print {
  char buf[384];
  size_t len = 0;
  void reset() { len = 0; }
  size_t write(uint8_t c) override {
    if (len >= sizeof(buf)) return 0;
    buf[len++] = (char)c;
    return 1;
  }
  using Print::write;
};
LineBuf line;

// The matched shank sample for the current tick.
struct ShankSample {
  uint8_t  seq;
  uint32_t tUs;        // peripheral clock
  float q[4], a[3], g[3];
  uint8_t  status;
  unsigned long recvUs; // central clock when parsed
};
ShankSample lastShank;
bool shankArrived = false;   // a frame has been parsed since the flag was cleared

uint8_t rxBuf[64];
int rxHave = 0, rxWant = 0;

// Non-blocking: parse every buffered byte; resync on a header, validate the XOR.
void pumpShankStream() {
  int avail = Serial1.available();
  if (avail > dRxMax) dRxMax = avail;
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (rxHave == 0) {
      if (b == HDR_SHANK_V2)   rxWant = SHANK_V2_LEN;
      else if (b == HDR_PDIAG) rxWant = PDIAG_FRAME_LEN;
      else { dSkipped++; continue; }
      rxBuf[0] = b; rxHave = 1;
    } else {
      rxBuf[rxHave++] = b;
      if (rxHave == rxWant) {
        uint8_t cs = 0;
        for (int i = 1; i <= rxWant - 2; i++) cs ^= rxBuf[i];
        if (cs != rxBuf[rxWant - 1]) {
          dCsFail++;
        } else if (rxBuf[0] == HDR_SHANK_V2) {
          lastShank.seq = rxBuf[1];
          memcpy(&lastShank.tUs, &rxBuf[2], 4);
          memcpy(lastShank.q, &rxBuf[6], 16);
          memcpy(lastShank.a, &rxBuf[22], 12);
          memcpy(lastShank.g, &rxBuf[34], 12);
          lastShank.status = rxBuf[46];
          lastShank.recvUs = micros();
          shankArrived = true;
          dFramesOk++;
        } else {
          memcpy(&pdiag, &rxBuf[1], sizeof(PDiag));
          pdiagFresh = true;
          dPdiagOk++;
        }
        rxHave = 0;
      }
    }
  }
}

#if DIAG
char diagBuf[480];
void diagWrite(int n) {
  if (n <= 0) return;
  if (n > (int)sizeof(diagBuf)) n = sizeof(diagBuf);
  unsigned long t0 = micros();
  Serial.write((const uint8_t *)diagBuf, n);
  lastDiagWriteUs = micros() - t0;
  skipEmitIv = true;
}

void diagReport() {
  int n = snprintf(diagBuf, sizeof(diagBuf),
    "# CDIAG up_ms=%lu emits=%lu emit_min_us=%lu emit_avg_us=%lu emit_max_us=%lu"
    " imu_avg_us=%lu imu_max_us=%lu imu_miss=%lu print_avg_us=%lu print_max_us=%lu"
    " diag_write_us=%lu matched=%lu timeouts=%lu wrong_seq=%lu shank_bad=%lu"
    " pair_avg_us=%lu pair_max_us=%lu frames_ok=%lu cs_fail=%lu skipped_bytes=%lu"
    " rx_max=%d pdiag_ok=%lu gyro_max_dps=%d acc_min_mg=%d acc_max_mg=%d integ_dps10=%d\n",
    millis(), dEmits, dEmitN ? dEmitMin : 0, dEmitN ? dEmitSum / dEmitN : 0, dEmitMax,
    dEmits ? dImuSum / dEmits : 0, dImuMax, dImuMiss,
    dEmits ? dPrintSum / dEmits : 0, dPrintMax, lastDiagWriteUs,
    dMatched, dTimeouts, dWrongSeq, dShankBad,
    dMatched ? dPairSum / dMatched : 0, dPairMax,
    dFramesOk, dCsFail, dSkipped, dRxMax, dPdiagOk,
    (int)dGyroMax, (int)(dAccMin * 1000), (int)(dAccMax * 1000),
    (int)(sqrt(integralFBx * integralFBx + integralFBy * integralFBy +
               integralFBz * integralFBz) * RAD_TO_DEG * 10));
  diagWrite(n);
  dEmits = dImuMiss = dMatched = dTimeouts = dWrongSeq = dShankBad = 0;
  dEmitMin = 0xFFFFFFFF; dEmitMax = dEmitSum = dEmitN = 0;
  dImuMax = dImuSum = dPrintMax = dPrintSum = 0;
  dPairMax = dPairSum = 0;
  dFramesOk = dCsFail = dSkipped = dPdiagOk = 0;
  dRxMax = 0;
  dGyroMax = 0; dAccMin = 99; dAccMax = 0;
}

void pdiagReport() {
  const PDiag &p = pdiag;
  int n = snprintf(diagBuf, sizeof(diagBuf),
    "# PDIAG up_ms=%lu active=%u pkts=%u keepalives=%u rate_reinits=%u stall_reinits=%u"
    " begin_fails=%u last_reinit_ms=%u loop_max_us=%lu reply_avg_us=%lu"
    " reply_max_us=%lu gyro_max_dps=%d gyro_avg_dps10=%d acc_min_mg=%d acc_max_mg=%d"
    " integ_dps10=%d bias_dps100=%d bias_ok=%u bad_samples=%u read_max_ms=%u\n",
    (unsigned long)p.upMs, p.active, p.pktsSent, p.keepalives, p.rateReinits,
    p.stallReinits, p.beginFails, p.lastReinitMs, (unsigned long)p.loopMaxUs,
    (unsigned long)p.sendLateAvgUs, (unsigned long)p.sendLateMaxUs,
    p.gyroMaxDps, p.gyroAvgDps10, p.accMinMg, p.accMaxMg, p.integDps10,
    p.biasDps100, p.biasOk, p.badSamples, p.readMaxMs);
  diagWrite(n);
}
#endif

void printVec(const float *v, int n, int digits) {
  for (int i = 0; i < n; i++) { line.print(v[i], digits); line.print(','); }
}
void printZeros(int n) {
  for (int i = 0; i < n; i++) { line.print(0); line.print(','); }
}

void loop() {
  bool hostOpen = static_cast<bool>(Serial);
  if (!hostOpen) {
    if (collecting) stopCollecting();
    return;
  }
  if (!collecting) startCollecting();

  if (millis() - lastKeepAliveMs >= KEEPALIVE_MS) {
    lastKeepAliveMs = millis();
    Serial1.write('S');
  }

  pumpShankStream();   // drain diag frames / stray bytes between ticks

  unsigned long tnow = micros();
  if (tnow - lastEmitUs < EMIT_PERIOD_US) {
#if DIAG
    if (pdiagFresh) { pdiagFresh = false; pdiagReport(); }
    if (millis() - lastDiagMs >= DIAG_PERIOD_MS) { lastDiagMs = millis(); diagReport(); }
#endif
    return;
  }
  lastEmitUs += EMIT_PERIOD_US;
  if (tnow - lastEmitUs >= EMIT_PERIOD_US) lastEmitUs = tnow;   // fell behind: resync

  dEmits++;
  if (lastEmitTnow != 0 && !skipEmitIv) {
    unsigned long iv = tnow - lastEmitTnow;
    if (iv < dEmitMin) dEmitMin = iv;
    if (iv > dEmitMax) dEmitMax = iv;
    dEmitSum += iv; dEmitN++;
  }
  lastEmitTnow = tnow;
  skipEmitIv = false;

  // 1. Token: ask the peripheral to sample NOW, tagged with this tick's sequence.
  seq++;
  uint8_t seqLow = (uint8_t)(seq & 0xFF);
  shankArrived = false;
  unsigned long tToken = micros();
  uint8_t tok[2] = {'T', seqLow};
  Serial1.write(tok, 2);

  // 2. Sample this board's IMU at the same moment.
  float ta[3] = {0, 0, 0}, tg[3] = {0, 0, 0};
  unsigned long imu0 = micros();
  bool thighOk = IMU.accelerationAvailable() && IMU.gyroscopeAvailable();
  readAccel(ta[0], ta[1], ta[2]);
  float gdx, gdy, gdz;
  readGyro(gdx, gdy, gdz);
  unsigned long imu1 = micros();
  unsigned long tThigh = imu0 + (imu1 - imu0) / 2;   // middle of the read
  gdx -= gyroBias[0]; gdy -= gyroBias[1]; gdz -= gyroBias[2];
  tg[0] = gdx * DEG_TO_RAD; tg[1] = gdy * DEG_TO_RAD; tg[2] = gdz * DEG_TO_RAD;
  if (thighOk) {
    float dt = (tThigh - lastMicros) * 1e-6f;
    lastMicros = tThigh;
    if (dt <= 0 || dt > 0.5f) dt = 1.0f / 50.0f;
    mahonyUpdate(tg[0], tg[1], tg[2], ta[0], ta[1], ta[2], dt);
    float gm = sqrt(gdx * gdx + gdy * gdy + gdz * gdz);
    float am = sqrt(ta[0] * ta[0] + ta[1] * ta[1] + ta[2] * ta[2]);
    if (gm > dGyroMax) dGyroMax = gm;
    if (am < dAccMin) dAccMin = am;
    if (am > dAccMax) dAccMax = am;
  } else {
    dImuMiss++;
  }
  unsigned long imuUs = imu1 - imu0;
  if (imuUs > dImuMax) dImuMax = imuUs;
  dImuSum += imuUs;

  // 3. Wait for the reply carrying THIS sequence number (or time out).
  bool matched = false;
  while (micros() - tToken < SYNC_TIMEOUT_US) {
    pumpShankStream();
    if (shankArrived) {
      shankArrived = false;
      if (lastShank.seq == seqLow) { matched = true; break; }
      dWrongSeq++;                              // a late reply for an older tick: ignore
    }
  }
  unsigned long pairUs = matched ? (lastShank.recvUs - tToken) : 0;
  bool shankValid = matched && lastShank.status == 1;
  if (matched) {
    dMatched++;
    dPairSum += pairUs;
    if (pairUs > dPairMax) dPairMax = pairUs;
    if (!shankValid) dShankBad++;
  } else {
    dTimeouts++;
  }

  // 4. One line, one write.
  unsigned long pr0 = micros();
  line.reset();
#if EMIT_D_LINE
  line.print("D,");
  line.print(tThigh); line.print(',');
  line.print(q0, 4); line.print(','); line.print(q1, 4); line.print(',');
  line.print(q2, 4); line.print(','); line.print(q3, 4); line.print(',');
  printVec(ta, 3, 4);
  if (shankValid) {
    line.print(lastShank.recvUs); line.print(',');
    printVec(lastShank.q, 4, 4);
    printVec(lastShank.a, 3, 4);
    line.println(micros() - lastShank.recvUs);
  } else {
    printZeros(8);
    line.println(0);
  }
#else
  line.print("G,");
  line.print(seq); line.print(',');
  line.print(tThigh); line.print(',');
  line.print(q0, 5); line.print(','); line.print(q1, 5); line.print(',');
  line.print(q2, 5); line.print(','); line.print(q3, 5); line.print(',');
  printVec(ta, 3, 5);
  printVec(tg, 3, 5);
  if (shankValid) {
    line.print(lastShank.tUs); line.print(',');
    printVec(lastShank.q, 4, 5);
    printVec(lastShank.a, 3, 5);
    printVec(lastShank.g, 3, 5);
  } else {
    printZeros(11);
  }
  line.println(pairUs);
#endif
  Serial.write((const uint8_t *)line.buf, line.len);
  unsigned long prUs = micros() - pr0;
  if (prUs > dPrintMax) dPrintMax = prUs;
  dPrintSum += prUs;
}
