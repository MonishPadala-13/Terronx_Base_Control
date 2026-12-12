// Teensy 4.1 - 4 motor velocity control (PID + acceleration ramp)
// Commanded from the Jetson over UART (Serial8: RX8 = pin 34, TX8 = pin 35)
// and/or from a laptop over USB serial (for tuning / debugging).
//
// M0 front-left  : IG45 50 RPM  (6500 counts/rev at output shaft)
// M1 front-right : IG45 50 RPM  (6500 counts/rev)
// M2 rear-left   : IG45 100 RPM (3484 counts/rev)
// M3 rear-right  : IG45 100 RPM (3484 counts/rev)
//
// Wiring: Jetson pin 8 (TX) -> Teensy pin 34 (RX8), Jetson pin 10 (RX) -> Teensy pin 35 (TX8), common GND.
//
// Commands (115200, newline terminated) - positive rpm = wheel forward:
//   30 30 60 60         set M0 M1 M2 M3 targets (same as "s 30 30 60 60")
//   m <i> <rpm>         set one motor (i = 0..3)
//   f <rpm>             front pair (M0, M1)
//   b <rpm>             back pair  (M2, M3)
//   x                   ramp all motors down to 0
//   e                   EMERGENCY stop (instant, no ramp)
//   c                   clear faults
//   kp|ki|kd <v>        set gain for all motors, or "kp <i> <v>" for one
//   acc <v>             ramp rate in rpm/s for all motors, or "acc <i> <v>"
//   ?                   print settings
//
// Every 50 ms it prints:  D,ms, then per motor: target, ramped_setpoint, actual_rpm, duty
// Replies/telemetry go to the port the last command came from.
// Lines starting with '#' are messages.
//
// Failsafes:
//   - Jetson link: if commands came from the UART and none arrive for LINK_TIMEOUT_MS -> ramp to stop
//   - USB console: if commands came from USB and the port is closed -> ramp to stop

#include <Encoder.h>

const int NM = 4;

// ---------------- pins ----------------
const uint8_t PWM_PIN[NM] = {2, 9, 24, 28};
const uint8_t DIR_PIN[NM] = {3, 10, 25, 29};
const uint8_t ENC_A[NM]   = {4, 11, 36, 30};
const uint8_t ENC_B[NM]   = {5, 12, 37, 31};

// ---------------- motor data (from datasheets) ----------------
const float CPR[NM]        = {6500, 6500, 3484, 3484};   // quadrature counts per output-shaft rev
const float NOLOAD_RPM[NM] = {56, 56, 104, 104};         // output rpm at 12 V, no load
const float MAX_RPM[NM]    = {50, 50, 100, 100};         // commanded rpm is clamped to +/- this

// Flip these if a wheel spins the wrong way (DIR_INV) or the printed
// actual rpm has the wrong sign (ENC_INV). Right side assumed mirrored.
const bool DIR_INV[NM] = {false, true, false, true};
const bool ENC_INV[NM] = {false, true, false, true};

// ---------------- tunables ----------------
const float    PWM_FREQ_HZ = 20000;       // lower to 10000 if your driver does not like 20 kHz
const int      PWM_BITS    = 12;
const int      PWM_MAX     = (1 << PWM_BITS) - 1;
const uint32_t CTRL_US     = 20000;       // 50 Hz control loop
const uint32_t PRINT_MS    = 50;          // 20 Hz telemetry
const float    RPM_FILTER  = 0.4f;        // 0..1, lower = smoother but laggier

// Jetson UART link
const uint32_t JETSON_BAUD     = 115200;
const uint32_t LINK_TIMEOUT_MS = 500;     // no command from the Jetson for this long -> ramp to stop

// Errors are normalised by NOLOAD_RPM, so one set of gains is a sane start for both motor types.
// Output = feedforward (setpoint/no-load rpm) + Kp*e + Ki*integral(e) - Kd*d(rpm)/dt
float Kp[NM]  = {0.8f, 0.8f, 0.8f, 0.8f};
float Ki[NM]  = {3.0f, 3.0f, 3.0f, 3.0f};
float Kd[NM]  = {0.0f, 0.0f, 0.0f, 0.0f};
float ACC[NM] = {15.0f, 15.0f, 15.0f, 15.0f};   // rpm per second (0 -> 50 rpm in ~3.3 s)

// ---------------- state ----------------
Encoder* enc[NM];
long  lastCount[NM] = {0};
float target[NM] = {0}, sp[NM] = {0}, rpmMeas[NM] = {0}, rpmPrev[NM] = {0};
float duty[NM] = {0}, integ[NM] = {0}, faultMs[NM] = {0};
bool  fault[NM] = {false};
uint32_t lastCtl = 0, lastPrint = 0;

// Jetson link state
Print*   io = &Serial;          // where replies/telemetry go (the port the last command came from)
bool     fromUart = false;
uint32_t lastUartCmdMs = 0;
char     uartTx[512], uartRx[256];

// ---------------- helpers ----------------
void drive(int i, float u) {
  if (u > 1.0f) u = 1.0f;
  if (u < -1.0f) u = -1.0f;
  duty[i] = u;
  bool fwd = (u >= 0.0f);
  digitalWrite(DIR_PIN[i], (fwd != DIR_INV[i]) ? HIGH : LOW);
  analogWrite(PWM_PIN[i], (int)(fabsf(u) * PWM_MAX + 0.5f));
}

void setTarget(int i, float v) {
  if (v > MAX_RPM[i])  { v = MAX_RPM[i];  io->printf("# M%d clamped to %.0f\n", i, v); }
  if (v < -MAX_RPM[i]) { v = -MAX_RPM[i]; io->printf("# M%d clamped to %.0f\n", i, v); }
  target[i] = v;
}

void printTargets() {
  io->printf("# target %.1f %.1f %.1f %.1f\n", target[0], target[1], target[2], target[3]);
}

void printSettings() {
  for (int i = 0; i < NM; i++)
    io->printf("# M%d kp=%.3f ki=%.3f kd=%.3f acc=%.1f rpm/s max=%.0f%s\n",
               i, Kp[i], Ki[i], Kd[i], ACC[i], MAX_RPM[i], fault[i] ? " FAULT" : "");
}

void setParam(float* arr, int n, char** tok, const char* name) {
  if (n == 2) {
    for (int i = 0; i < NM; i++) arr[i] = atof(tok[1]);
  } else if (n == 3) {
    int i = atoi(tok[1]);
    if (i >= 0 && i < NM) arr[i] = atof(tok[2]);
  } else {
    io->printf("# usage: %s <value>  or  %s <motor> <value>\n", name, name);
    return;
  }
  printSettings();
}

void handleLine(char* line) {
  char* tok[6];
  int n = 0;
  for (char* t = strtok(line, " ,\t"); t && n < 6; t = strtok(NULL, " ,\t")) tok[n++] = t;
  if (!n) return;
  const char* c = tok[0];

  bool numeric = (isdigit(c[0]) || c[0] == '-' || c[0] == '.');
  if ((!strcmp(c, "s") && n >= 5) || (numeric && n == 4)) {
    int off = numeric ? 0 : 1;
    for (int i = 0; i < NM; i++) setTarget(i, atof(tok[i + off]));
    printTargets();
  } else if (!strcmp(c, "m") && n >= 3) {
    int i = atoi(tok[1]);
    if (i >= 0 && i < NM) { setTarget(i, atof(tok[2])); printTargets(); }
  } else if (!strcmp(c, "f") && n >= 2) {
    setTarget(0, atof(tok[1])); setTarget(1, atof(tok[1])); printTargets();
  } else if (!strcmp(c, "b") && n >= 2) {
    setTarget(2, atof(tok[1])); setTarget(3, atof(tok[1])); printTargets();
  } else if (!strcmp(c, "x")) {
    for (int i = 0; i < NM; i++) target[i] = 0;
    io->println("# ramping to stop");
  } else if (!strcmp(c, "e")) {
    for (int i = 0; i < NM; i++) { target[i] = 0; sp[i] = 0; integ[i] = 0; drive(i, 0); }
    io->println("# EMERGENCY STOP");
  } else if (!strcmp(c, "c")) {
    for (int i = 0; i < NM; i++) { fault[i] = false; faultMs[i] = 0; integ[i] = 0; }
    io->println("# faults cleared");
  } else if (!strcmp(c, "kp")) {
    setParam(Kp, n, tok, "kp");
  } else if (!strcmp(c, "ki")) {
    setParam(Ki, n, tok, "ki");
  } else if (!strcmp(c, "kd")) {
    setParam(Kd, n, tok, "kd");
  } else if (!strcmp(c, "acc")) {
    setParam(ACC, n, tok, "acc");
  } else if (!strcmp(c, "?")) {
    printSettings(); printTargets();
  } else {
    io->println("# unknown command. Try: 30 30 60 60 | m i rpm | f rpm | b rpm | x | e | c | kp ki kd acc | ?");
  }
}

// read one port, split into lines, hand each line to handleLine()
void pollPort(Stream& port, char* buf, uint8_t& len, bool uart) {
  while (port.available()) {
    char ch = port.read();
    if (ch == '\n' || ch == '\r') {
      if (len) {
        buf[len] = 0;
        io = uart ? (Print*)&Serial8 : (Print*)&Serial;
        fromUart = uart;
        if (uart) lastUartCmdMs = millis();
        handleLine(buf);
        len = 0;
      }
    } else if (len < 63) {
      buf[len++] = ch;
    }
  }
}

void readSerial() {
  static char usbBuf[64], uartBuf[64];
  static uint8_t usbLen = 0, uartLen = 0;
  pollPort(Serial,  usbBuf,  usbLen,  false);
  pollPort(Serial8, uartBuf, uartLen, true);
}

// ---------------- control loop ----------------
void control(float dt) {
  for (int i = 0; i < NM; i++) {
    // 1) ramp the setpoint toward the target (same limit going up and down)
    float maxStep = ACC[i] * dt;
    float d = target[i] - sp[i];
    if (d > maxStep) sp[i] += maxStep;
    else if (d < -maxStep) sp[i] -= maxStep;
    else sp[i] = target[i];

    // 2) measure speed
    long cnt = enc[i]->read();
    long dc = cnt - lastCount[i];
    lastCount[i] = cnt;
    if (ENC_INV[i]) dc = -dc;
    float raw = ((float)dc / CPR[i]) * 60.0f / dt;
    rpmMeas[i] += RPM_FILTER * (raw - rpmMeas[i]);

    if (fault[i]) { drive(i, 0); integ[i] = 0; continue; }

    // 3) at rest: output off, integrator cleared (no creeping)
    if (target[i] == 0.0f && fabsf(sp[i]) < 0.01f) {
      integ[i] = 0;
      rpmPrev[i] = rpmMeas[i];
      drive(i, 0);
      faultMs[i] = 0;
      continue;
    }

    // 4) PID with feedforward, anti-windup
    float e    = (sp[i] - rpmMeas[i]) / NOLOAD_RPM[i];
    float ff   = sp[i] / NOLOAD_RPM[i];
    float dRpm = (rpmMeas[i] - rpmPrev[i]) / NOLOAD_RPM[i] / dt;
    rpmPrev[i] = rpmMeas[i];

    float u = ff + Kp[i] * e + Ki[i] * integ[i] - Kd[i] * dRpm;
    bool saturated = (u > 1.0f && e > 0) || (u < -1.0f && e < 0);
    if (!saturated) integ[i] += e * dt;
    if (Ki[i] > 1e-6f) {
      float lim = 0.5f / Ki[i];                 // integral term limited to +/-0.5 duty
      if (integ[i] > lim) integ[i] = lim;
      if (integ[i] < -lim) integ[i] = -lim;
    }
    u = ff + Kp[i] * e + Ki[i] * integ[i] - Kd[i] * dRpm;
    drive(i, u);

    // 5) runaway / stall guard (wrong encoder sign, unplugged encoder, jammed wheel)
    float sgn = (sp[i] >= 0) ? 1.0f : -1.0f;
    if (fabsf(sp[i]) > 5.0f && fabsf(duty[i]) >= 0.95f && rpmMeas[i] * sgn < 0.2f * fabsf(sp[i]))
      faultMs[i] += dt * 1000.0f;
    else
      faultMs[i] = 0;
    if (faultMs[i] > 1500.0f) {
      fault[i] = true;
      drive(i, 0);
      io->printf("# FAULT M%d: full power but no matching speed (check ENC_INV / encoder wiring / jam). Send 'c' to clear\n", i);
    }
  }
}

void printStatus() {
  io->printf("D,%lu", (unsigned long)millis());
  for (int i = 0; i < NM; i++)
    io->printf(",%.1f,%.1f,%.1f,%.3f", target[i], sp[i], rpmMeas[i], duty[i]);
  io->println();
}

void setup() {
  Serial.begin(115200);
  Serial8.addMemoryForWrite(uartTx, sizeof(uartTx));   // bigger TX buffer so printing never stalls the PID loop
  Serial8.addMemoryForRead(uartRx, sizeof(uartRx));
  Serial8.begin(JETSON_BAUD);

  analogWriteResolution(PWM_BITS);
  for (int i = 0; i < NM; i++) {
    pinMode(DIR_PIN[i], OUTPUT);
    pinMode(PWM_PIN[i], OUTPUT);
    analogWriteFrequency(PWM_PIN[i], PWM_FREQ_HZ);
    analogWrite(PWM_PIN[i], 0);
    enc[i] = new Encoder(ENC_A[i], ENC_B[i]);
    enc[i]->write(0);
  }
  lastCtl = micros();
}

void loop() {
  readSerial();

  // failsafe: Jetson link lost -> ramp to stop; USB console closed -> ramp to stop
  if (fromUart) {
    if (millis() - lastUartCmdMs > LINK_TIMEOUT_MS)
      for (int i = 0; i < NM; i++) target[i] = 0;
  } else if (!Serial) {
    for (int i = 0; i < NM; i++) target[i] = 0;
  }

  uint32_t now = micros();
  if ((uint32_t)(now - lastCtl) >= CTRL_US) {
    lastCtl += CTRL_US;
    control(CTRL_US * 1e-6f);
  }

  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    printStatus();
  }
}
