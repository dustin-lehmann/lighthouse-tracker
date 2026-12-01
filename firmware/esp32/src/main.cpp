/*
 * main.cpp (converted from tracker_esp32.ino)
 *
 *  UART <-> USB bridge + WiFi survey receiver + web dashboard for the Vive tracker.
 *
 *  - Parses the STM32's framed messages on Serial1 (RX=IO6, TX=IO5) and prints
 *    them to USB: text (Debug/Init/LogStatus) verbatim, binary Sample/Status
 *    decoded into readable lines, anything else hex-dumped.
 *  - Bidirectional: forwards raw bytes USB -> Serial1, so a host on USB can send
 *    config frames (SetBaseB / SetWorldA) straight through to the STM32.
 *  - WiFi: listens for the PC's base-station survey (UDP/JSON, broadcast by
 *    calibration_app.py, schema "vive-lighthouse-survey/1") and relays it to the
 *    STM32 as SetWorldA(0x21) = base A in world, SetBaseB(0x20) = base B in
 *    base-A frame. The survey is identical for every robot, so we just consume
 *    the broadcast; re-sending each datagram is harmless and configures an
 *    STM32 that booted late.
 *  - Web dashboard at http://<esp-ip>/ : whether the survey is arriving, the
 *    STM32's reported pose, a 3x3 m top-down map (dot + body axes), and a
 *    scrollable log of STM32 (DBG/INIT/STATUS) + ESP internal messages.
 *    Needs the ArduinoJson library (Library Manager: "ArduinoJson", v7).
 *  - Tracking quality shown on the WS2812b RGB LED (IO12).
 *  - Binary stream: MsgSweep (one per V1 cycle, ~120/s) plus MsgBaseCal and
 *    MsgStatus are forwarded UNCHANGED as raw frames over UDP to SWEEP_PORT
 *    (several frames per datagram, ~every 10 ms) -- see software/sweep_logger.py.
 *    A PC registers itself by sending any datagram to SURVEY_PORT; until then the
 *    stream is broadcast.
 *
 *  Frame: 0xAA 0x55 | type | len_lo len_hi | payload | crc8(poly 0x07 over type..payload)
 *  (Must match firmware/communication/messages.h)
 */

#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoJson.h>

// ---- WiFi / survey reception ----------------------------------------------
// static const char *WIFI_SSID = "bilbonet";
// static const char *WIFI_PASS = "bilbobeutlin";
static const char *WIFI_SSID = "LighthouseAP";
static const char *WIFI_PASS = "MEjaqECc";
static const char *MDNS_HOST = "tracker";         // dashboard at http://tracker.local/
static const uint16_t SURVEY_PORT = 8051;         // must match viz_config.yaml network.port
static const uint16_t ANGLES_PORT = 8052;         // raw bearings forwarded here (PC solver listens)
static const uint16_t SWEEP_PORT  = 8054;         // binary frames (MsgSweep/BaseCal/Status) for the logger
static const float TESTBED_M = 3.0f;              // map extent (square, metres)
static WiFiUDP g_udp;
static bool g_udpReady = false;
static WebServer g_http(80);
static uint8_t g_udpBuf[1024];

static const int UART_RX_PIN = 6;   // <- STM32 USART1 TX (PA9)
static const int UART_TX_PIN = 5;   // -> STM32 USART1 RX (PA10)
static const uint32_t LINK_BAUD = 921600, USB_BAUD = 115200;   // link: must match STM32 USART1

static const int RGB_PIN  = 12;     // WS2812b data
static const uint8_t RGB_MAX = 40;  // brightness cap (WS2812b at full is blinding)
static const uint32_t SMP_PRINT_MS = 1000; // terminal Sample print throttle (0 = off)

enum : uint8_t {
  MSG_DEBUG = 0x01, MSG_INIT = 0x02, MSG_LOGSTATUS = 0x03,
  MSG_SAMPLE = 0x10, MSG_STATUS = 0x11, MSG_ANGLES = 0x12, MSG_BASECAL = 0x13, MSG_SWEEP = 0x14,
  MSG_SET_BASEB = 0x20, MSG_SET_WORLDA = 0x21,
};
static const uint8_t FRAME_SYNC0 = 0xAA, FRAME_SYNC1 = 0x55;

#pragma pack(push, 1)
struct MsgVec3 { float x, y, z; };
struct MsgQuat { float w, x, y, z; };
struct MsgSample {
  uint32_t t_ms; MsgVec3 pos; MsgQuat quat;
  uint8_t nA, nB; uint16_t rms_mdeg; uint16_t flags;
  uint8_t watch, seenA, seenB, _pad;   // per-sensor (diode) bitmasks, bit i = sensor i
};
struct MsgPose { MsgQuat q; MsgVec3 t; };
struct MsgStatus {
  uint32_t uptime_ms, baseA_id, baseB_id; MsgPose baseB_in_A;
  uint8_t flags, convention; uint16_t _rsv; uint32_t edge_drops, tx_drops;
};
struct MsgAngles {
  uint32_t t_ms, serialA, serialB;
  float aA0[5], aA1[5], aB0[5], aB1[5];
  uint8_t haveA, haveB; uint16_t _pad;
};
// One base station's OOTX factory calibration (mirrors messages.h MsgBaseCal, 48 B).
struct MsgBaseCal {
  uint32_t serial; uint16_t fw_version; uint8_t mode, role;   // role 0=A 1=B 0xFF=none
  float phase[2], tilt[2], curve[2], gibphase[2], gibmag[2];
};
// One V1 cycle: one base (role), one rotor (axis), raw timing per diode (mirrors MsgSweep, 44 B).
struct MsgSweep {
  uint32_t t_sync, serial; uint8_t role, axis, valid, flags;
  uint32_t dt[5]; uint16_t width[5]; uint16_t seq;
};
#pragma pack(pop)

// Keep these mirrors locked to tracker_stm32/firmware/communication/messages.h.
static_assert(sizeof(MsgSample) == 42, "MsgSample wire layout mismatch");
static_assert(sizeof(MsgStatus) == 52, "MsgStatus wire layout mismatch");
static_assert(sizeof(MsgAngles) == 96, "MsgAngles wire layout mismatch");
static_assert(sizeof(MsgBaseCal) == 48, "MsgBaseCal wire layout mismatch");
static_assert(sizeof(MsgSweep) == 44, "MsgSweep wire layout mismatch");

static const size_t MAX_PAYLOAD = 256;
enum PState { WAIT0, WAIT1, GTYPE, GLEN0, GLEN1, GPAY, GCRC };
static PState pst = WAIT0;
static uint8_t fType, fCrc, fPay[MAX_PAYLOAD];
static uint16_t fLen, fIdx;
static uint32_t goodFrames = 0, crcErr = 0;

// Latest decoded telemetry. Written from the UART event task, read in loop() and
// the web handlers (also loop context); seq counters flag "new data" without locks.
static MsgSample g_sample; static bool g_haveSample = false; static uint32_t g_lastSampleMs = 0;
static MsgStatus g_status; static bool g_haveStatus = false; static uint32_t g_lastStatusMs = 0;
static MsgAngles g_angles; static volatile uint32_t g_anglesSeq = 0; static uint32_t g_lastAnglesMs = 0;
static volatile uint32_t g_sampleSeq = 0, g_statusSeq = 0;
static const int CAL_SLOTS = 4;                            // latest calibration per base serial
static MsgBaseCal g_cal[CAL_SLOTS]; static volatile uint32_t g_calSeq[CAL_SLOTS] = { 0 };
static volatile uint32_t g_calLastMs[CAL_SLOTS] = { 0 };
static IPAddress g_pcIP; static bool g_havePC = false;   // captured from the survey sender

// Last survey relayed to the STM32 (written + read in loop context only).
static uint32_t g_surveyCount = 0, g_lastSurveyMs = 0;
static float g_lastA_q[4], g_lastA_t[3], g_lastB_q[4], g_lastB_t[3];
static bool g_haveB = false;

// Binary frame ring (UART event task -> loop -> UDP). Holds WHOLE frames only:
// the producer publishes the head after a complete frame, so the consumer never
// sees a partial one. Single producer / single consumer, possibly on two cores.
static uint8_t g_bin[4096];
static volatile uint16_t g_binHead = 0, g_binTail = 0;
static volatile uint32_t g_binDropped = 0, g_sweepCount = 0;
static void binPushFrame(uint8_t type, const uint8_t *pay, uint16_t len, uint8_t crc) {
  const uint16_t N = sizeof(g_bin), need = (uint16_t)(len + 6);
  const uint16_t head = g_binHead, tail = g_binTail;
  const uint16_t freeB = (uint16_t)((tail + N - head - 1) % N);
  if (need > freeB) { g_binDropped++; return; }
  const uint8_t hdr[5] = { 0xAA, 0x55, type, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
  uint16_t h = head;
  for (int i = 0; i < 5; i++) { g_bin[h] = hdr[i]; h = (uint16_t)((h + 1) % N); }
  for (uint16_t i = 0; i < len; i++) { g_bin[h] = pay[i]; h = (uint16_t)((h + 1) % N); }
  g_bin[h] = crc; h = (uint16_t)((h + 1) % N);
  __sync_synchronize();              // frame bytes visible before the new head
  g_binHead = h;
}

// Text-log ring buffer: the RX callback (small stack) must NOT printf, so it
// queues text bytes here and loop() drains them.
static char g_txt[2048];
static volatile uint16_t g_txtHead = 0, g_txtTail = 0;
static volatile uint32_t g_txtDropped = 0;
static void txtPush(const uint8_t *d, int n) {
  for (int i = 0; i < n; i++) {
    uint16_t nx = (uint16_t)((g_txtHead + 1) % sizeof(g_txt));
    if (nx == g_txtTail) { g_txtDropped++; return; }
    g_txt[g_txtHead] = (char)d[i];
    g_txtHead = nx;
  }
}
static void txtStr(const char *s) { txtPush((const uint8_t *)s, (int)strlen(s)); }

// Web log ring buffer: written ONLY from loop context (single writer -> no locks),
// read by the /log handler (also loop). Holds recent USB-mirrored output for the UI.
static char g_web[4096];
static uint16_t g_webHead = 0;
static bool g_webFull = false;
static void webPutc(char c) {
  g_web[g_webHead] = c;
  g_webHead = (uint16_t)((g_webHead + 1) % sizeof(g_web));
  if (g_webHead == 0) g_webFull = true;
}
// Mirror a string to BOTH USB and the web log. loop context only.
static void emit(const char *s) { while (*s) { Serial.write((uint8_t)*s); webPutc(*s); s++; } }

// ---- WS2812b RGB LED -------------------------------------------------------
static void setLed(uint8_t r, uint8_t g, uint8_t b) { neopixelWrite(RGB_PIN, r, g, b); }

// LED reflects the number of TRIANGULABLE diodes: those with a complete bearing
// from BOTH bases (haveA & haveB) — i.e. the ones the host can actually use.
// No fresh angles -> dim blue "breathing" so you can see the bridge is alive.
//   0 = red, 1 = orange, 2 = yellow, 3+ = green (3+ also gives orientation).
static void updateLed() {
  uint32_t now = millis();
  bool fresh = (g_anglesSeq != 0) && (now - g_lastAnglesMs < 600);
  if (!fresh) {
    float ph = (now % 2000) / 2000.0f;            // 2 s period
    uint8_t b = (uint8_t)((0.5f - 0.5f * cosf(ph * 2.0f * (float)PI)) * 18.0f);
    setLed(0, 0, b);
    return;
  }
  int n = __builtin_popcount((g_angles.haveA & g_angles.haveB) & 0x1F);  // diodes seeing BOTH bases (0..5)
  switch (n) {
    case 0:  setLed(RGB_MAX, 0, 0); break;                 // red:    none
    case 1:  setLed(RGB_MAX, RGB_MAX / 4, 0); break;       // orange: 1
    case 2:  setLed(RGB_MAX / 2, RGB_MAX / 2, 0); break;   // yellow: 2
    default: { uint8_t g = (uint8_t)min((int)RGB_MAX, RGB_MAX / 2 + (n - 2) * RGB_MAX / 6);
               setLed(0, g, 0); } break;                   // green:  3+ (brighter with more)
  }
}

static inline uint8_t crc8u(uint8_t c, uint8_t b) {
  c ^= b; for (uint8_t i = 0; i < 8; i++) c = (c & 0x80) ? (c << 1) ^ 0x07 : c << 1; return c;
}

static const char *qual(uint16_t flags) {
  switch ((flags >> 6) & 3) { case 0: return "LOST"; case 1: return "WEAK"; case 2: return "TRACK"; default: return "BAD"; }
}

// ---- WiFi survey -> STM32 -------------------------------------------------
// Build + send one framed MsgPose (0xAA55 | type | len | <7f w,x,y,z,tx,ty,tz | crc8)
// to the STM32 over Serial1. Same wire format the USB passthrough already carries.
static void sendPoseFrame(uint8_t type, const float q[4], const float t[3]) {
  uint8_t pay[28];
  memcpy(pay, q, 16);        // quat w,x,y,z
  memcpy(pay + 16, t, 12);   // pos  tx,ty,tz
  const uint8_t len_lo = 28, len_hi = 0;
  uint8_t crc = 0;
  crc = crc8u(crc, type); crc = crc8u(crc, len_lo); crc = crc8u(crc, len_hi);
  for (int i = 0; i < 28; i++) crc = crc8u(crc, pay[i]);
  const uint8_t hdr[5] = {FRAME_SYNC0, FRAME_SYNC1, type, len_lo, len_hi};
  Serial1.write(hdr, 5);
  Serial1.write(pay, 28);
  Serial1.write(crc);
}

// Pull {quat_wxyz:[4], pos_xyz:[3]} out of a JSON pose object into q/t.
static bool readPose(JsonVariantConst o, float q[4], float t[3]) {
  if (o.isNull()) return false;
  JsonArrayConst qa = o["quat_wxyz"], ta = o["pos_xyz"];
  if (qa.size() != 4 || ta.size() != 3) return false;
  for (int i = 0; i < 4; i++) q[i] = qa[i];
  for (int i = 0; i < 3; i++) t[i] = ta[i];
  return true;
}

// Consume one survey datagram (if any) and relay the base poses to the STM32.
static void pollSurvey() {
  if (!g_udpReady) return;
  int n = g_udp.parsePacket();
  if (n <= 0) return;
  g_pcIP = g_udp.remoteIP(); g_havePC = true;   // remember the PC, to send angles back
  int len = g_udp.read(g_udpBuf, sizeof(g_udpBuf) - 1);
  if (len <= 0) return;
  g_udpBuf[len] = 0;
  JsonDocument doc;
  if (deserializeJson(doc, g_udpBuf, len)) { emit("[ESP] survey JSON parse error\n"); return; }
  if (strcmp(doc["schema"] | "", "vive-lighthouse-survey/1") != 0) return;
  float q[4], t[3];
  bool gotA = readPose(doc["base_A"]["in_world"], q, t);
  if (gotA) { memcpy(g_lastA_q, q, 16); memcpy(g_lastA_t, t, 12); sendPoseFrame(MSG_SET_WORLDA, q, t); }
  bool gotB = readPose(doc["base_B"]["in_A"], q, t);
  if (gotB) { memcpy(g_lastB_q, q, 16); memcpy(g_lastB_t, t, 12); g_haveB = true; sendPoseFrame(MSG_SET_BASEB, q, t); }
  if (gotA) {
    g_lastSurveyMs = millis();
    if (++g_surveyCount == 1) emit("[ESP] first survey received -> SetWorldA/SetBaseB forwarded\n");
  }
}

// Forward the latest raw bearings to the PC solver as JSON/UDP (rate-capped).
// Sent to whoever last published the survey (else broadcast) on ANGLES_PORT.
static void forwardAngles() {
  static uint32_t lastSeq = 0, lastMs = 0;
  if (WiFi.status() != WL_CONNECTED) return;
  if (g_anglesSeq == lastSeq) return;
  if (millis() - lastMs < 20) return;            // ~50 Hz cap
  lastMs = millis(); lastSeq = g_anglesSeq;
  MsgAngles a = g_angles;                          // snapshot (vs. event task)
  JsonDocument d;
  d["schema"] = "vive-tracker-angles/1";
  d["t"] = a.t_ms;
  char hx[9];
  snprintf(hx, sizeof(hx), "%08lX", (unsigned long)a.serialA); d["serialA"] = hx;
  snprintf(hx, sizeof(hx), "%08lX", (unsigned long)a.serialB); d["serialB"] = hx;
  d["haveA"] = a.haveA; d["haveB"] = a.haveB;
  JsonArray jA0 = d["aA0"].to<JsonArray>(), jA1 = d["aA1"].to<JsonArray>();
  JsonArray jB0 = d["aB0"].to<JsonArray>(), jB1 = d["aB1"].to<JsonArray>();
  for (int i = 0; i < 5; i++) { jA0.add(a.aA0[i]); jA1.add(a.aA1[i]); jB0.add(a.aB0[i]); jB1.add(a.aB1[i]); }
  String out; serializeJson(d, out);
  IPAddress dst = g_havePC ? g_pcIP : IPAddress(255, 255, 255, 255);
  g_udp.beginPacket(dst, ANGLES_PORT);
  g_udp.write((const uint8_t *)out.c_str(), out.length());
  g_udp.endPacket();
}

// Forward each base's OOTX factory calibration to the PC solver as JSON/UDP, so
// the host uses the values the base stations broadcast instead of a hardcoded
// per-serial table. Same destination/port as the angles.
static void forwardBaseCal() {
  static uint32_t lastSeq[CAL_SLOTS] = { 0 };
  if (WiFi.status() != WL_CONNECTED) return;
  for (int k = 0; k < CAL_SLOTS; k++) {
    if (g_calSeq[k] == lastSeq[k]) continue;
    lastSeq[k] = g_calSeq[k];
    MsgBaseCal c = g_cal[k];                       // snapshot (vs. event task)
    JsonDocument d;
    d["schema"] = "vive-tracker-basecal/1";
    char hx[9]; snprintf(hx, sizeof(hx), "%08lX", (unsigned long)c.serial); d["serial"] = hx;
    d["fw"] = c.fw_version; d["mode"] = c.mode;
    if (c.role == 0) d["role"] = "A"; else if (c.role == 1) d["role"] = "B";
    JsonArray ph = d["phase"].to<JsonArray>(), ti = d["tilt"].to<JsonArray>(), cu = d["curve"].to<JsonArray>();
    JsonArray gp = d["gibpha"].to<JsonArray>(), gm = d["gibmag"].to<JsonArray>();
    for (int r = 0; r < 2; r++) { ph.add(c.phase[r]); ti.add(c.tilt[r]); cu.add(c.curve[r]); gp.add(c.gibphase[r]); gm.add(c.gibmag[r]); }
    String out; serializeJson(d, out);
    IPAddress dst = g_havePC ? g_pcIP : IPAddress(255, 255, 255, 255);
    g_udp.beginPacket(dst, ANGLES_PORT);
    g_udp.write((const uint8_t *)out.c_str(), out.length());
    g_udp.endPacket();
  }
}

// Forward the binary frame ring to the PC (SWEEP_PORT): whole frames, up to
// ~1400 B per datagram, at least every 10 ms while data is pending.
static void forwardBinary() {
  static uint32_t lastMs = 0;
  static uint8_t pkt[1400];
  const uint16_t N = sizeof(g_bin);
  if (!g_udpReady || WiFi.status() != WL_CONNECTED) { g_binTail = g_binHead; return; }  // no link: drop
  const uint16_t head = g_binHead;
  __sync_synchronize();
  const uint16_t avail = (uint16_t)((head + N - g_binTail) % N);
  if (avail == 0 || (avail < 1000 && millis() - lastMs < 10)) return;
  uint16_t t = g_binTail, n = 0;
  while (t != head) {                               // copy whole frames only
    const uint16_t flen = (uint16_t)(g_bin[(t + 3) % N] | (g_bin[(t + 4) % N] << 8)) + 6;
    if (n + flen > sizeof(pkt)) break;
    for (uint16_t i = 0; i < flen; i++) pkt[n++] = g_bin[(t + i) % N];
    t = (uint16_t)((t + flen) % N);
  }
  g_binTail = t;
  lastMs = millis();
  if (n == 0) return;
  IPAddress dst = g_havePC ? g_pcIP : IPAddress(255, 255, 255, 255);
  g_udp.beginPacket(dst, SWEEP_PORT);
  g_udp.write(pkt, n);
  g_udp.endPacket();
}

// Bring UDP + the web server up when WiFi connects, drop them when the link is
// lost, and nudge a reconnect periodically. Non-blocking; auto-reconnect does the rest.
static void wifiTick() {
  static bool netUp = false;
  static uint32_t lastTry = 0;
  bool conn = WiFi.status() == WL_CONNECTED;
  if (conn && !netUp) {
    g_udpReady = g_udp.begin(SURVEY_PORT);
    g_http.begin();
    if (MDNS.begin(MDNS_HOST)) MDNS.addService("http", "tcp", 80);  // http://tracker.local/
    netUp = true;
    char line[128];
    snprintf(line, sizeof(line), "[ESP] wifi connected %s -- dashboard http://%s.local/ (or http://%s/)  survey UDP :%u\n",
             WiFi.localIP().toString().c_str(), MDNS_HOST, WiFi.localIP().toString().c_str(), SURVEY_PORT);
    emit(line);
    if (!g_udpReady) emit("[ESP] failed to bind survey UDP port 8051\n");
  } else if (!conn && netUp) {
    if (g_udpReady) g_udp.stop();
    g_udpReady = false;
    g_http.stop(); MDNS.end(); netUp = false; emit("[ESP] wifi link lost\n");
  }
  if (!conn && millis() - lastTry > 5000) { lastTry = millis(); WiFi.reconnect(); }
}

// Runs in the UART event task (small stack): ONLY store/queue, never printf.
static void handleFrame() {
  goodFrames++;
  if (fType == MSG_DEBUG || fType == MSG_INIT || fType == MSG_LOGSTATUS) {
    const char *tag = (fType == MSG_INIT) ? "[INIT] " : (fType == MSG_LOGSTATUS) ? "[STATUS] " : "[DBG] ";
    txtStr(tag); txtPush(fPay, fLen); txtStr("\n");
  } else if (fType == MSG_SAMPLE &&
             (fLen == sizeof(MsgSample) || fLen == sizeof(MsgSample) - 4)) {
    // Accept old (38 B, no diode masks) and new (42 B) Sample. Zero first so the
    // diode bitmasks read 0 ("off") when talking to an un-updated STM32.
    memset(&g_sample, 0, sizeof(g_sample));
    memcpy(&g_sample, fPay, fLen);
    g_haveSample = true; g_lastSampleMs = millis(); g_sampleSeq++;
  } else if (fType == MSG_STATUS && fLen == sizeof(MsgStatus)) {
    binPushFrame(fType, fPay, fLen, fCrc);
    memcpy(&g_status, fPay, sizeof(g_status));
    g_haveStatus = true; g_lastStatusMs = millis(); g_statusSeq++;
  } else if (fType == MSG_ANGLES && fLen == sizeof(MsgAngles)) {
    memcpy(&g_angles, fPay, sizeof(g_angles)); g_anglesSeq++; g_lastAnglesMs = millis();
  } else if (fType == MSG_SWEEP && fLen == sizeof(MsgSweep)) {
    g_sweepCount++;
    binPushFrame(fType, fPay, fLen, fCrc);
  } else if (fType == MSG_BASECAL && fLen == sizeof(MsgBaseCal)) {
    binPushFrame(fType, fPay, fLen, fCrc);
    uint32_t sn; memcpy(&sn, fPay, sizeof(sn));
    int k = 0;                                        // same serial, else first empty, else slot 0
    for (int i = 0; i < CAL_SLOTS; i++) { if (g_cal[i].serial == sn) { k = i; break; } if (g_cal[i].serial == 0) { k = i; break; } }
    memcpy(&g_cal[k], fPay, sizeof(MsgBaseCal)); g_calLastMs[k] = millis(); g_calSeq[k]++;
  } else {
    txtStr("[unhandled frame]\n");
  }
}

// Runs in loop() (large stack): all formatted/float output happens here. Mirrors
// STM32 text + a decoded Status line to USB and the web log.
static void flushOutput() {
  while (g_txtTail != g_txtHead) {     // drain event-task text -> USB + web
    char c = g_txt[g_txtTail];
    Serial.write((uint8_t)c); webPutc(c);
    g_txtTail = (uint16_t)((g_txtTail + 1) % sizeof(g_txt));
  }
  if (g_txtDropped) {
    char b[48]; snprintf(b, sizeof(b), "[ESP] ..%lu log bytes dropped..\n", (unsigned long)g_txtDropped);
    emit(b); g_txtDropped = 0;
  }

  static uint32_t lastSampleSeq = 0, lastP = 0;
  if (SMP_PRINT_MS && g_sampleSeq != lastSampleSeq && millis() - lastP >= SMP_PRINT_MS) { // throttle sample print (USB only)
    lastP = millis(); lastSampleSeq = g_sampleSeq;
    MsgSample s = g_sample; // snapshot (avoids tearing vs. the event task)
    Serial.printf("[SMP] %s pos %.3f %.3f %.3f  q %.3f %.3f %.3f %.3f  nA=%u nB=%u rms=%umd %s\n",
      (s.flags & (1 << 5)) ? "WORLD" : "baseA",
      s.pos.x, s.pos.y, s.pos.z, s.quat.w, s.quat.x, s.quat.y, s.quat.z,
      s.nA, s.nB, s.rms_mdeg, qual(s.flags));
  }

  static uint32_t lastStatusSeq = 0;
  if (g_statusSeq != lastStatusSeq) {
    lastStatusSeq = g_statusSeq;
    MsgStatus st = g_status; // snapshot
    static uint32_t lastSweeps = 0, lastSweepMs = 0;
    const uint32_t sw = g_sweepCount, ms = millis();
    const unsigned long rate = (ms > lastSweepMs) ? (unsigned long)((sw - lastSweeps) * 1000UL / (ms - lastSweepMs)) : 0;
    lastSweeps = sw; lastSweepMs = ms;
    char b[200];
    snprintf(b, sizeof(b), "[STAT] A=%08lX B=%08lX conv=%u flags=0x%02X edrop=%lu txdrop=%lu up=%lus sweeps=%lu/s bindrop=%lu\n",
      (unsigned long)st.baseA_id, (unsigned long)st.baseB_id, st.convention, st.flags,
      (unsigned long)st.edge_drops, (unsigned long)st.tx_drops, (unsigned long)(st.uptime_ms / 1000),
      rate, (unsigned long)g_binDropped);
    emit(b);
  }
}

static void parseByte(uint8_t b) {
  switch (pst) {
    case WAIT0: if (b == FRAME_SYNC0) pst = WAIT1; break;
    case WAIT1: pst = (b == FRAME_SYNC1) ? GTYPE : (b == FRAME_SYNC0 ? WAIT1 : WAIT0); break;
    case GTYPE: fType = b; fCrc = crc8u(0, b); pst = GLEN0; break;
    case GLEN0: fLen = b; fCrc = crc8u(fCrc, b); pst = GLEN1; break;
    case GLEN1: fLen |= (uint16_t)b << 8; fCrc = crc8u(fCrc, b); fIdx = 0;
                pst = (fLen > MAX_PAYLOAD) ? WAIT0 : (fLen == 0 ? GCRC : GPAY); break;
    case GPAY:  fPay[fIdx++] = b; fCrc = crc8u(fCrc, b); if (fIdx >= fLen) pst = GCRC; break;
    case GCRC:  if (b == fCrc) handleFrame();
                else { crcErr++; txtStr("[CRC FAIL]\n"); }
                pst = WAIT0; break;
  }
}

// Event-task callback: fires when the UART driver has data (RX FIFO threshold)
// or after an RX idle timeout (the ESP32's IDLE-line equivalent). Receiving is
// done by the driver ISR; here we just drain the ring buffer into the parser.
// Runs in the UART event task, not loop() -- a busy web server can't starve it.
static void onUartRx() {
  while (Serial1.available()) parseByte((uint8_t)Serial1.read());
}

// ---- web dashboard --------------------------------------------------------
static const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Vive Tracker</title><style>
:root{color-scheme:dark}*{box-sizing:border-box}
html,body{height:100%;margin:0}
body{background:#0d1117;color:#c9d1d9;font-family:ui-monospace,Menlo,Consolas,monospace;
     font-size:13px;display:flex;flex-direction:column}
header{display:flex;align-items:center;gap:14px;padding:10px 16px;background:#161b22;border-bottom:1px solid #30363d;flex-wrap:wrap}
header h1{font-size:14px;margin:0;letter-spacing:.5px}
.sp{flex:1}.meta{font-size:11px;color:#8b949e}
.badges{display:flex;gap:10px;padding:10px 16px;flex-wrap:wrap}
.badge{font-size:12px;font-weight:700;padding:5px 11px;border-radius:18px;border:1px solid #30363d;background:#21262d;color:#9da7b1}
.b-ok{background:#0f5132;color:#3fb950;border-color:#238636}
.b-warn{background:#3d2c12;color:#d29922;border-color:#9e6a03}
.b-bad{background:#3d1f24;color:#f85149;border-color:#6e2530}
.b-info{background:#0d2b45;color:#58a6ff;border-color:#1f6feb}
main{display:flex;gap:14px;padding:0 16px;flex-wrap:wrap}
.card{background:#0f141a;border:1px solid #30363d;border-radius:8px;padding:12px;flex:1;min-width:280px}
.card h2{font-size:11px;text-transform:uppercase;letter-spacing:.6px;color:#7d8794;margin:0 0 8px;border-bottom:1px solid #21262d;padding-bottom:5px}
.card h2 button{float:right;background:#21262d;color:#c9d1d9;border:1px solid #30363d;border-radius:4px;padding:2px 7px;font:inherit;font-size:10px;cursor:pointer}
table{border-collapse:collapse;width:100%;font-size:12px}
td{padding:2px 4px}td.k{color:#8b949e;white-space:nowrap}td.v{text-align:right;color:#e6edf3;font-weight:600}
canvas{width:100%;height:auto;display:block;background:#0a0e13;border-radius:6px}
.logwrap{padding:12px 16px 16px;flex:1;display:flex;flex-direction:column;min-height:220px}
.logwrap h2{font-size:11px;text-transform:uppercase;letter-spacing:.6px;color:#7d8794;margin:0 0 6px}
#log{flex:1;overflow:auto;background:#0a0e13;border:1px solid #30363d;border-radius:8px;padding:8px 10px;
     white-space:pre-wrap;word-break:break-word;font-size:11.5px;line-height:1.5;min-height:180px}
.ln{display:block}.dbg{color:#9da7b1}.init{color:#58a6ff}.stat{color:#3fb950}.esp{color:#d29922}.err{color:#f85149}
</style></head><body>
<header><h1>VIVE TRACKER</h1>
  <span id="conn" class="badge b-bad">offline</span>
  <span class="sp"></span>
  <span class="meta" id="meta">ip … · rssi … · up …</span>
</header>
<div class="badges">
  <span id="bBases" class="badge">bases …</span>
  <span id="bTrack" class="badge">track …</span>
  <span id="bFrame" class="badge">frame …</span>
</div>
<main>
  <div class="card"><h2>Tracker overview</h2>
    <table><tbody id="pose"></tbody></table></div>
  <div class="card"><h2>OOTX base stations</h2>
    <table><tbody id="ootx"></tbody></table></div>
  <div class="card" style="flex:0 0 auto"><h2>Diodes (tracker body)</h2>
    <canvas id="diodes" width="200" height="200"></canvas>
    <div class="meta" id="diodeLegend" style="margin-top:6px"></div></div>
  <div class="card" style="flex:0 0 auto"><h2>Base A angle view <button onclick="zeroAngles()">Zero here</button></h2>
    <canvas id="baseA" width="320" height="320"></canvas></div>
  <div class="card" style="flex:0 0 auto"><h2>Base B angle view <button onclick="zeroAngles()">Zero here</button></h2>
    <canvas id="baseB" width="320" height="320"></canvas></div>
</main>
<div class="logwrap"><h2>Log (STM32 + ESP)</h2><div id="log"></div></div>
<script>
const $=id=>document.getElementById(id);
const R2D=180/Math.PI;
let angleZero=null;
function esc(s){return s.replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/>/g,"&gt;");}
function fix(v,n){return (v==null||isNaN(v))?"—":(+v).toFixed(n);}
function popcnt(v){let n=0;for(v>>>=0;v;v>>>=1)n+=v&1;return n;}
function row(k,v){return `<tr><td class="k">${k}</td><td class="v">${v}</td></tr>`;}
function setBadge(el,txt,cls){el.textContent=txt;el.className="badge "+cls;}
function quatToR(q){let[w,x,y,z]=q;const n=Math.hypot(w,x,y,z)||1;w/=n;x/=n;y/=n;z/=n;
  return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
          [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];}
function euler(q){const R=quatToR(q);
  const yaw=Math.atan2(R[1][0],R[0][0]),pitch=Math.asin(-Math.max(-1,Math.min(1,R[2][0]))),roll=Math.atan2(R[2][1],R[2][2]);
  return [yaw*R2D,pitch*R2D,roll*R2D];}

function zeroAngles(){if(!window.latestAngles||!window.latestAngles.have)return;const a=window.latestAngles;
  angleZero={A0:a.A0.slice(),A1:a.A1.slice(),B0:a.B0.slice(),B1:a.B1.slice()};}
function drawBaseView(id,a,base){const cv=$(id),g=cv.getContext("2d"),W=cv.width,H=cv.height,P=30;
  const rawX=a.have?a[base+"0"]:[],rawY=a.have?a[base+"1"]:[];
  const vals=rawX.map((v,i)=>[(v-(angleZero?angleZero[base+"0"][i]:0))*R2D,
                              (rawY[i]-(angleZero?angleZero[base+"1"][i]:0))*R2D]);
  const peak=vals.length?Math.max(...vals.flatMap(v=>v.map(Math.abs))):0;
  const range=angleZero?Math.max(1,Math.min(60,Math.ceil(peak/2)*2)):60;
  g.clearRect(0,0,W,H);const X=v=>P+(v+range)/(2*range)*(W-2*P),Y=v=>H-P-(v+range)/(2*range)*(H-2*P);
  g.strokeStyle="#1c2530";g.lineWidth=1;
  for(let n=-2;n<=2;n++){const d=n*range/2;g.beginPath();g.moveTo(X(d),Y(-range));g.lineTo(X(d),Y(range));g.stroke();
    g.beginPath();g.moveTo(X(-range),Y(d));g.lineTo(X(range),Y(d));g.stroke();}
  g.strokeStyle="#56606b";g.beginPath();g.moveTo(X(-range),Y(0));g.lineTo(X(range),Y(0));
  g.moveTo(X(0),Y(-range));g.lineTo(X(0),Y(range));g.stroke();
  g.fillStyle="#8b949e";g.font="10px monospace";g.fillText((angleZero?"Δ":"")+"axis 0 →",W-82,Y(0)-5);g.fillText((angleZero?"Δ":"")+"axis 1 ↑",X(0)+5,13);
  g.fillText(`±${range.toFixed(range<10?1:0)}°`,6,H-8);
  if(!a.have){g.fillText("waiting for bearings",W/2-58,H/2);return;}
  const mask=base==="A"?a.haveA:a.haveB;
  for(let i=0;i<5;i++){const valid=(mask>>i)&1,px=X(vals[i][0]),py=Y(vals[i][1]);
    g.fillStyle=valid?"#3fb950":"#6e7681";g.beginPath();g.arc(px,py,8,0,7);g.fill();
    g.fillStyle="#0d1117";g.font="bold 9px monospace";g.textAlign="center";g.textBaseline="middle";g.fillText("S"+i,px,py);}
  g.textAlign="left";g.textBaseline="alphabetic";
}

const DI_BOTH="#3fb950",DI_A="#39d0d8",DI_B="#d29922",DI_NONE="#6e7681";
const SENSORS=[[26,0],[0,26],[0,-26],[-26,0],[0,0]];   // body-frame mm, index = sensor
function drawDiodes(a){const cv=$("diodes"),g=cv.getContext("2d"),W=cv.width,H=cv.height;
  g.clearRect(0,0,W,H);const cx=W/2,cy=H/2,sc=(Math.min(W,H)/2-24)/30;
  g.strokeStyle="#21262d";g.lineWidth=2;g.beginPath();
  g.moveTo(cx-26*sc,cy);g.lineTo(cx+26*sc,cy);g.moveTo(cx,cy-26*sc);g.lineTo(cx,cy+26*sc);g.stroke();
  const live=a&&a.have&&a.ageMs<800;
  for(let i=0;i<5;i++){const X=cx+SENSORS[i][0]*sc,Y=cy-SENSORS[i][1]*sc;let col=DI_NONE;
    if(live){const seenA=(a.haveA>>i)&1,seenB=(a.haveB>>i)&1;
      col=(seenA&&seenB)?DI_BOTH:seenA?DI_A:seenB?DI_B:DI_NONE;}
    g.fillStyle=col;g.beginPath();g.arc(X,Y,11,0,7);g.fill();
    g.fillStyle="#0d1117";g.font="bold 10px monospace";g.textAlign="center";g.textBaseline="middle";g.fillText("S"+i,X,Y);}
  g.textAlign="left";g.textBaseline="alphabetic";}
function diodeLegend(){return [["complete A+B",DI_BOTH],["complete A",DI_A],["complete B",DI_B],["no complete bearing",DI_NONE]]
  .map(([t,c])=>`<span style="color:${c}">●</span> ${t}`).join("&nbsp; ");}

function render(d){
  $("meta").textContent=`ip ${d.esp.ip} · rssi ${d.esp.rssi} dBm · up ${d.esp.uptime}s`;
  // badges
  const nBases=(d.ootx.A?1:0)+(d.ootx.B?1:0);
  setBadge($("bBases"),`OOTX bases: ${nBases}/2`,nBases===2?"b-ok":nBases?"b-warn":"b-bad");
  const s=d.sample,a=d.angles;
  window.latestAngles=a;
  if(!a.have)setBadge($("bTrack"),"angles: no data","b-bad");
  else if(a.ageMs>=800)setBadge($("bTrack"),"angles: stale","b-warn");
  else setBadge($("bTrack"),`angles: live · ${popcnt(a.haveA&a.haveB)} both`,"b-ok");
  setBadge($("bFrame"),"STM32: "+(d.status.have?"connected":"no status"),d.status.have?"b-info":"b-bad");
  // pose table
  let p="";
  if(s.have){
    p+=row("mode",s.single?"single-diode · position only":"6-DoF pose");
    p+=row("pos x / y / z",`${fix(s.pos[0],3)} / ${fix(s.pos[1],3)} / ${fix(s.pos[2],3)} m`);
    if(!s.single){const e=euler(s.quat);
      p+=row("quat w x y z",`${s.quat.map(v=>fix(v,3)).join(" ")}`);
      p+=row("yaw / pitch / roll",`${fix(e[0],1)} / ${fix(e[1],1)} / ${fix(e[2],1)} °`);}
    p+=row("sensors A / B",`${s.nA} / ${s.nB}`);
    p+= s.single ? row("ray gap",`${s.rms} mm`) : row("residual RMS",`${fix(s.rms/1000,2)} °`);
    p+=row("flags",`0x${(s.flags>>>0).toString(16)}`);
    p+=row("sample age",`${s.ageMs} ms`);
  }else p+=row("pose","calculated on PC");
  if(a.have){
    const deg=v=>fix(v*R2D,3)+"°";
    p+=row("base A / B serial",`${a.serialA} / ${a.serialB}`);
    p+=row("complete sensors A / B",`${popcnt(a.haveA)} / ${popcnt(a.haveB)}`);
    for(let i=0;i<5;i++){
      const va=(a.haveA>>i)&1,vb=(a.haveB>>i)&1;
      p+=row(`S${i} base A ax0 / ax1`,va?`${deg(a.A0[i])} / ${deg(a.A1[i])}`:"incomplete");
      p+=row(`S${i} base B ax0 / ax1`,vb?`${deg(a.B0[i])} / ${deg(a.B1[i])}`:"incomplete");
    }
    p+=row("angle age",`${a.ageMs} ms`);
  }else p+=row("S0 angles","waiting for bearings …");
  if(d.status.have){const st=d.status;
    p+=row("base A / B id",`${st.baseA} / ${st.baseB}`);
    p+=row("convention",st.conv);
    p+=row("edge / tx drops",`${st.edrops} / ${st.txdrops}`);
    p+=row("STM32 uptime",`${st.uptime}s`);}
  $("pose").innerHTML=p;
  // OOTX factory calibration received optically by the STM32.
  let o="";
  for(const role of ["A","B"]){const b=d.ootx[role];
    if(!b){o+=row(`base ${role}`,"waiting for OOTX frame …");continue;}
    o+=row(`base ${role} serial`,b.serial);
    o+=row(`base ${role} firmware / mode`,`${b.fw} / ${b.mode}`);
    o+=row(`base ${role} frame age`,`${b.ageMs} ms`);
    for(const k of ["phase","tilt","curve","gibphase","gibmag"])
      o+=row(`${role} ${k} r0 / r1`,`${fix(b[k][0],6)} / ${fix(b[k][1],6)}`);
  }
  $("ootx").innerHTML=o;
  drawBaseView("baseA",a,"A");
  drawBaseView("baseB",a,"B");
  drawDiodes(a);
}
$("diodeLegend").innerHTML=diodeLegend();

let connOk=false;
async function tick(){try{const d=await(await fetch("/data")).json();render(d);
    if(!connOk){connOk=true;setBadge($("conn"),"online","b-ok");}
  }catch(e){if(connOk){connOk=false;}setBadge($("conn"),"offline","b-bad");}}
async function tickLog(){try{const t=await(await fetch("/log")).text();
    const pre=$("log"),atBottom=pre.scrollHeight-pre.scrollTop-pre.clientHeight<40;
    pre.innerHTML=t.split("\n").map(l=>{let c="ln";
      if(l.startsWith("[DBG]"))c="ln dbg";else if(l.startsWith("[INIT]"))c="ln init";
      else if(l.startsWith("[STATUS]")||l.startsWith("[STAT]"))c="ln stat";
      else if(l.startsWith("[ESP]"))c="ln esp";
      else if(l.indexOf("CRC")>=0||l.indexOf("FAIL")>=0||l.indexOf("error")>=0||l.indexOf("unhandled")>=0)c="ln err";
      return `<span class="${c}">${esc(l)}</span>`;}).join("\n");
    if(atBottom)pre.scrollTop=pre.scrollHeight;
  }catch(e){}}
setInterval(tick,250);setInterval(tickLog,700);tick();tickLog();
</script></body></html>)HTML";

static void handleRoot() { g_http.send_P(200, "text/html", PAGE); }

static void handleData() {
  uint32_t now = millis();
  MsgSample s = g_sample;   // snapshots (avoid tearing vs. the event task)
  MsgStatus st = g_status;
  JsonDocument d;
  JsonObject esp = d["esp"].to<JsonObject>();
  esp["ip"] = WiFi.localIP().toString();
  esp["rssi"] = WiFi.RSSI();
  esp["uptime"] = now / 1000;

  JsonObject sv = d["survey"].to<JsonObject>();
  sv["have"] = g_surveyCount > 0;
  sv["count"] = g_surveyCount;
  sv["ageMs"] = g_surveyCount ? (long)(now >= g_lastSurveyMs ? now - g_lastSurveyMs : 0) : -1;
  if (g_surveyCount) {
    JsonObject a = sv["A"].to<JsonObject>();
    JsonArray aq = a["q"].to<JsonArray>(); for (int i = 0; i < 4; i++) aq.add(g_lastA_q[i]);
    JsonArray at = a["t"].to<JsonArray>(); for (int i = 0; i < 3; i++) at.add(g_lastA_t[i]);
    if (g_haveB) {
      JsonObject b = sv["B"].to<JsonObject>();
      JsonArray bq = b["q"].to<JsonArray>(); for (int i = 0; i < 4; i++) bq.add(g_lastB_q[i]);
      JsonArray bt = b["t"].to<JsonArray>(); for (int i = 0; i < 3; i++) bt.add(g_lastB_t[i]);
    }
  }

  JsonObject sm = d["sample"].to<JsonObject>();
  sm["have"] = g_haveSample;
  if (g_haveSample) {
    sm["ageMs"] = (long)(now >= g_lastSampleMs ? now - g_lastSampleMs : 0);
    sm["world"] = (bool)(s.flags & (1 << 5));
    sm["qual"] = (s.flags >> 6) & 3;
    JsonArray pos = sm["pos"].to<JsonArray>(); pos.add(s.pos.x); pos.add(s.pos.y); pos.add(s.pos.z);
    JsonArray q = sm["quat"].to<JsonArray>(); q.add(s.quat.w); q.add(s.quat.x); q.add(s.quat.y); q.add(s.quat.z);
    sm["nA"] = s.nA; sm["nB"] = s.nB; sm["rms"] = s.rms_mdeg; sm["flags"] = s.flags;
    sm["single"] = (s.flags & (1u << 8)) != 0;   // FLAG_SINGLE_DIODE: position-only
    sm["watch"] = s.watch; sm["seenA"] = s.seenA; sm["seenB"] = s.seenB;
  }

  MsgAngles angles = g_angles; // snapshot (avoid tearing vs. the UART event task)
  JsonObject aj = d["angles"].to<JsonObject>();
  aj["have"] = g_anglesSeq != 0;
  if (g_anglesSeq != 0) {
    aj["ageMs"] = (long)(now >= g_lastAnglesMs ? now - g_lastAnglesMs : 0);
    char serial[9];
    snprintf(serial, sizeof(serial), "%08lX", (unsigned long)angles.serialA); aj["serialA"] = serial;
    snprintf(serial, sizeof(serial), "%08lX", (unsigned long)angles.serialB); aj["serialB"] = serial;
    aj["haveA"] = angles.haveA;
    aj["haveB"] = angles.haveB;
    aj["validA"] = (angles.haveA & 1u) != 0;
    aj["validB"] = (angles.haveB & 1u) != 0;
    JsonArray aa = aj["A"].to<JsonArray>(); aa.add(angles.aA0[0]); aa.add(angles.aA1[0]);
    JsonArray ab = aj["B"].to<JsonArray>(); ab.add(angles.aB0[0]); ab.add(angles.aB1[0]);
    JsonArray a0 = aj["A0"].to<JsonArray>(), a1 = aj["A1"].to<JsonArray>();
    JsonArray b0 = aj["B0"].to<JsonArray>(), b1 = aj["B1"].to<JsonArray>();
    for (int i = 0; i < 5; i++) {
      a0.add(angles.aA0[i]); a1.add(angles.aA1[i]);
      b0.add(angles.aB0[i]); b1.add(angles.aB1[i]);
    }
  }

  JsonObject ootx = d["ootx"].to<JsonObject>();
  for (int k = 0; k < CAL_SLOTS; k++) {
    uint32_t seq = g_calSeq[k];
    if (seq == 0) continue;
    MsgBaseCal c = g_cal[k];
    if (seq != g_calSeq[k] || c.role > 1) continue; // skip a concurrent update or unknown role
    JsonObject b = ootx[c.role == 0 ? "A" : "B"].to<JsonObject>();
    char serial[9]; snprintf(serial, sizeof(serial), "%08lX", (unsigned long)c.serial); b["serial"] = serial;
    char fw[7]; snprintf(fw, sizeof(fw), "0x%04X", c.fw_version); b["fw"] = fw;
    b["mode"] = c.mode;
    b["ageMs"] = (long)(now >= g_calLastMs[k] ? now - g_calLastMs[k] : 0);
    JsonArray ph = b["phase"].to<JsonArray>(), ti = b["tilt"].to<JsonArray>();
    JsonArray cu = b["curve"].to<JsonArray>(), gp = b["gibphase"].to<JsonArray>();
    JsonArray gm = b["gibmag"].to<JsonArray>();
    for (int r = 0; r < 2; r++) { ph.add(c.phase[r]); ti.add(c.tilt[r]); cu.add(c.curve[r]); gp.add(c.gibphase[r]); gm.add(c.gibmag[r]); }
  }

  JsonObject stj = d["status"].to<JsonObject>();
  stj["have"] = g_haveStatus;
  if (g_haveStatus) {
    char hex[9];
    snprintf(hex, sizeof(hex), "%08lX", (unsigned long)st.baseA_id); stj["baseA"] = hex;
    snprintf(hex, sizeof(hex), "%08lX", (unsigned long)st.baseB_id); stj["baseB"] = hex;
    stj["conv"] = st.convention;
    stj["edrops"] = st.edge_drops; stj["txdrops"] = st.tx_drops; stj["uptime"] = st.uptime_ms / 1000;
  }

  String out; serializeJson(d, out);
  g_http.send(200, "application/json", out);
}

static void handleLog() {
  String out; out.reserve(sizeof(g_web) + 1);
  if (g_webFull) for (uint16_t i = g_webHead; i < sizeof(g_web); i++) out += g_web[i];
  for (uint16_t i = 0; i < g_webHead; i++) out += g_web[i];
  g_http.send(200, "text/plain", out);
}

void setup() {
  Serial.begin(USB_BAUD);
  Serial1.setRxBufferSize(1024);   // must precede begin(); absorbs loop/web-server jitter
  Serial1.begin(LINK_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  Serial1.setRxTimeout(2);         // fire onReceive after ~2 idle byte-times (idle-line)
  Serial1.onReceive(onUartRx);     // interrupt/event-driven RX, no polling needed
  setLed(0, 0, RGB_MAX);  // blue while waiting for the first sample

  WiFi.mode(WIFI_STA);            // station; survey reception + web dashboard
  WiFi.setHostname(MDNS_HOST);    // DHCP hostname; mDNS started in wifiTick on connect
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);  // non-blocking; wifiTick() brings UDP + HTTP + mDNS up on connect
  g_http.on("/", handleRoot);
  g_http.on("/data", handleData);
  g_http.on("/log", handleLog);

  delay(200);
  Serial.println("\n===== Vive Tracker bridge + dashboard =====");
  Serial.printf(" link Serial1 RX=IO%d TX=IO%d @%lu 8N1 (event-driven); USB host->STM32 passthrough on\n",
                UART_RX_PIN, UART_TX_PIN, LINK_BAUD);
  Serial.printf(" WiFi STA \"%s\" -> survey UDP :%u -> SetWorldA/SetBaseB; dashboard http://%s.local/\n", WIFI_SSID, SURVEY_PORT, MDNS_HOST);
  Serial.printf(" binary frames (MsgSweep/BaseCal/Status) -> UDP :%u\n", SWEEP_PORT);
  Serial.printf(" RGB IO%d: diodes seeing BOTH bases -> blue=idle red=0 orange=1 yellow=2 green=3+\n", RGB_PIN);
}

void loop() {
  // RX/parse happens in onUartRx() (event task). loop() does printing,
  // USB<->STM32 forwarding, the network, and the LED.
  flushOutput();
  while (Serial.available()) Serial1.write((uint8_t)Serial.read()); // USB host -> STM32 (raw frames)
  wifiTick();             // keep WiFi/UDP/HTTP up
  pollSurvey();           // network survey -> SetWorldA/SetBaseB -> STM32
  forwardAngles();        // raw bearings -> PC solver (UDP)
  forwardBaseCal();       // OOTX factory calibration -> PC solver (UDP)
  forwardBinary();        // MsgSweep/BaseCal/Status raw frames -> logger (UDP)
  g_http.handleClient();  // serve the dashboard

  static uint32_t lastLed = 0;
  if (millis() - lastLed >= 30) { lastLed = millis(); updateLed(); }
}
