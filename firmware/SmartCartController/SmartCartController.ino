// Arduino-ESP32 3.x. Configuration and controller are in the adjacent headers.
// See REFERENCES.md for API/example links. No external Arduino libraries needed.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_system.h>
#include <driver/gpio.h>
#include "Control.h"

Cart::Controller control;
WiFiUDP udp;
bool pwmOK = false, udpOK = false;
uint32_t bootID = 0, sessionID = 0, lastSeq = 0, lastFrame = 0, lastCommand = 0;
uint32_t lastControl = 0, lastTelemetry = 0, lastReconnect = 0, lastSense = 0;
IPAddress peerIP;
uint16_t peerPort = 0;

struct Token {
  uint32_t value = 0, born = 0;
};

Token tokens[5];
unsigned tokenIndex = 0;
bool sessionStopped = false;
uint32_t testStarted = 0;
int testSide = 0;  // 3=left,4=right,5=both; never extends when KEEP packets arrive.

portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t countL = 0, countR = 0, badL = 0, badR = 0;
volatile uint8_t phaseL = 0, phaseR = 0;
DRAM_ATTR int8_t decodeTable[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void ARDUINO_ISR_ATTR leftEdge() {
  uint8_t next =
      (gpio_get_level((gpio_num_t)Cfg::ENC_L_A) << 1) | gpio_get_level((gpio_num_t)Cfg::ENC_L_B);

  portENTER_CRITICAL_ISR(&encMux);
  if ((phaseL ^ next) == 3) {
    ++badL;
  }
  countL += decodeTable[(phaseL << 2) | next];
  phaseL = next;
  portEXIT_CRITICAL_ISR(&encMux);
}

void ARDUINO_ISR_ATTR rightEdge() {
  uint8_t next =
      (gpio_get_level((gpio_num_t)Cfg::ENC_R_A) << 1) | gpio_get_level((gpio_num_t)Cfg::ENC_R_B);

  portENTER_CRITICAL_ISR(&encMux);
  if ((phaseR ^ next) == 3) {
    ++badR;
  }
  countR += decodeTable[(phaseR << 2) | next];
  phaseR = next;
  portEXIT_CRITICAL_ISR(&encMux);
}

portMUX_TYPE echoMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool echoPending = false, echoRose = false, echoReady = false;
volatile uint32_t echoStart = 0, echoWidth = 0;

void ARDUINO_ISR_ATTR echoEdge() {
  uint32_t now = micros();
  int level = gpio_get_level((gpio_num_t)Cfg::ECHO);

  portENTER_CRITICAL_ISR(&echoMux);
  if (echoPending) {
    if (level) {
      echoStart = now;
      echoRose = true;
    } else if (echoRose) {
      echoWidth = now - echoStart;
      echoReady = true;
      echoPending = false;
      echoRose = false;
    }
  }
  portEXIT_CRITICAL_ISR(&echoMux);
}

uint32_t sentPulseAt = 0, oldL = 0, oldR = 0, oldBadL = 0, oldBadR = 0;
uint32_t ticksL = 0, ticksR = 0, errorsL = 0, errorsR = 0;
float speedL = 0, speedR = 0;

void motors() {
  if (pwmOK) {
    ledcWrite(Cfg::PWM_L, control.pwmL);
    ledcWrite(Cfg::PWM_R, control.pwmR);
  }
}

void stop(const char* why) {
  testSide = 0;
  control.stop(why, millis());
  motors();
}

void fault(const char* why) {
  testSide = 0;
  control.trip(why);
  motors();
}

bool moving() {
  return control.mode == Cart::Mode::FOLLOW || control.mode == Cart::Mode::PAUSE || testSide;
}

const char* modeName() {
  switch (control.mode) {
    case Cart::Mode::FOLLOW:
      return "FOLLOW";
    case Cart::Mode::PAUSE:
      return "PAUSE";
    case Cart::Mode::FAULT:
      return "FAULT";
    case Cart::Mode::TEST:
      return "TEST";
    default:
      return "DISARMED";
  }
}

void rangeTask(uint32_t now) {
  uint32_t width = 0;
  bool ready = false, pending = false, timedOut = false;
  portENTER_CRITICAL(&echoMux);
  ready = echoReady;
  if (ready) {
    width = echoWidth;
    echoReady = false;
  } else if (echoPending && uint32_t(micros() - sentPulseAt) > 25000) {
    echoPending = false;
    echoRose = false;
    timedOut = true;
  }
  pending = echoPending;
  portEXIT_CRITICAL(&echoMux);

  if (ready) {
    float d = width * 0.000343f / 2;
    control.distance(d, d >= 0.02f && d <= 4.0f, now);
  }

  if (timedOut) {
    control.distance(-1, false, now);
  }

  if (!pending && now - lastSense >= Cfg::SENSE_MS) {
    lastSense = now;
    if (digitalRead(Cfg::ECHO) == HIGH) {
      control.distance(-1, false, now);
      return;
    }
    portENTER_CRITICAL(&echoMux);
    echoPending = true;
    echoRose = false;
    echoReady = false;
    portEXIT_CRITICAL(&echoMux);

    sentPulseAt = micros();
    digitalWrite(Cfg::TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(Cfg::TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(Cfg::TRIG, LOW);
  }
}

bool validNonce(uint32_t nonce, uint32_t now) {
  for (const auto& t : tokens) {
    if (t.value && t.value == nonce && now - t.born <= Cfg::NONCE_TTL_MS) {
      return true;
    }
  }
  return false;
}

void telemetry(uint32_t now) {
  if (!sessionID || !peerPort || !udpOK) {
    return;
  }
  tokenIndex = (tokenIndex + 1) % 5;
  tokens[tokenIndex] = {esp_random() | 1u, now};

  char msg[512];
  snprintf(msg, sizeof msg,
           "SC6 %lu %lu %lu %lu %s %s %d "
           "%.3f %.3f %.3f %.3f %.3f %.3f "
           "%d %d %ld %ld %lu %lu "
           "%.3f %lu %lu %.0f %.0f %s\n",
           (unsigned long)bootID, (unsigned long)tokens[tokenIndex].value,
           (unsigned long)sessionID, (unsigned long)lastSeq,
           modeName(), control.reason, Cart::configurationValid() ? 1 : 0,
           control.rangeValid ? control.range : -1.0f,
           control.rangeValid ? control.rawRange : -1.0f,
           speedL, speedR, control.targetL, control.targetR,
           control.pwmL, control.pwmR,
           (long)(int32_t)ticksL, (long)(int32_t)ticksR,
           (unsigned long)errorsL, (unsigned long)errorsR,
           control.offset, (unsigned long)control.turnAgeMs, (unsigned long)control.turnIdleMs,
           control.boostWaitL, control.boostWaitR, control.assistState);

  udp.beginPacket(peerIP, peerPort);
  udp.write((const uint8_t*)msg, strlen(msg));
  udp.endPacket();
}

void receive(uint32_t now) {
  for (int budget = 0; budget < 12; ++budget) {
    int size = udp.parsePacket();
    if (!size) {
      break;
    }

    char msg[192], extra;
    int n = udp.read(msg, sizeof(msg) - 1);
    if (n <= 0 || size >= int(sizeof(msg))) {
      continue;
    }
    msg[n] = '\0';

    unsigned long incomingSession = 0;
    if (sscanf(msg, "HELLO %lu %c", &incomingSession, &extra) == 1 && incomingSession) {
      bool same =
          sessionID == incomingSession && peerIP == udp.remoteIP() && peerPort == udp.remotePort();
      if (same || !moving()) {
        if (!same) {
          stop("NEW_SESSION");
          sessionID = incomingSession;
          peerIP = udp.remoteIP();
          peerPort = udp.remotePort();
          lastSeq = lastFrame = 0;
          sessionStopped = false;
          for (auto& t : tokens) {
            t = {0, 0};
          }
        }
        telemetry(now);
      }
      continue;
    }

    if (!sessionID || udp.remoteIP() != peerIP || udp.remotePort() != peerPort) {
      continue;
    }

    unsigned long boot, nonce, session, seq, frame, epoch, age;
    int command;
    float offset;
    int fields = sscanf(msg, "CMD %lu %lu %lu %lu %lu %d %lu %f %lu %c", &boot, &nonce, &session,
                        &seq, &frame, &command, &epoch, &offset, &age, &extra);
    (void)epoch;

    if (fields != 9 || boot != bootID || session != sessionID || seq <= lastSeq) {
      continue;
    }
    if (command < 0 || command > 8 || !std::isfinite(offset) || offset < -1 || offset > 1) {
      continue;
    }

    lastSeq = seq;
    if (command == 0) {
      stop("REMOTE_STOP");
      sessionStopped = true;
      continue;
    }

    if (command == 1) {
      testSide = 0;
      control.pause();
      lastCommand = now;
      continue;
    }

    if (!validNonce(nonce, now) || age > Cfg::MAX_FRAME_AGE_MS) {
      if (moving()) {
        fault("STALE_COMMAND");
      }
      continue;
    }

    if (command == 7) {
      // Defense in depth: even an older laptop must remove drive before reset.
      if (testSide || control.pwmL != 0 || control.pwmR != 0) {
        stop("RESET_STOP");
        sessionStopped = true;
      } else {
        control.clear();
        sessionStopped = true;
      }
      continue;
    }

    if (!sessionStopped || control.fault) {
      continue;
    }

    if (command == 8) {
      // Reference the last accepted real observation. Never create/replay FOLLOW.
      // trackingBrake() has an independent 150ms deadline which repeats cannot reset.
      if (frame != 0 && frame == lastFrame && control.trackingBrake(now)) {
        lastCommand = now;
      }
      continue;
    }

    if (command == 2) {
      if (frame <= lastFrame) {
        continue;  // Repeating a frame never refreshes the watchdog.
      }
      lastFrame = frame;
      if (control.follow(offset, now, static_cast<uint32_t>(age))) {
        lastCommand = now;
      }
    } else if (command >= 3 && command <= 5) {
      if (!moving()) {
        control.zero();
        control.mode = Cart::Mode::TEST;
        control.reason = "LIFTED_TEST";
        testSide = command;
        testStarted = now;
        lastCommand = now;
      }
    } else if (command == 6 && testSide) {
      lastCommand = now;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(Cfg::PWM_L, OUTPUT);
  pinMode(Cfg::PWM_R, OUTPUT);
  digitalWrite(Cfg::PWM_L, LOW);
  digitalWrite(Cfg::PWM_R, LOW);

  pinMode(Cfg::DIR_L, OUTPUT);
  pinMode(Cfg::DIR_R, OUTPUT);
  digitalWrite(Cfg::DIR_L, Cfg::FWD_L);
  digitalWrite(Cfg::DIR_R, Cfg::FWD_R);

  pinMode(Cfg::OE, OUTPUT);
  digitalWrite(Cfg::OE, HIGH);

  bool l = ledcAttach(Cfg::PWM_L, 10000, 8), r = ledcAttach(Cfg::PWM_R, 10000, 8);
  if (!l || !r) {
    if (l) {
      ledcWrite(Cfg::PWM_L, 0);
    }
    if (r) {
      ledcWrite(Cfg::PWM_R, 0);
    }
    Serial.println("PWM FAILURE");
    return;
  }

  pwmOK = true;
  motors();

  pinMode(Cfg::TRIG, OUTPUT);
  digitalWrite(Cfg::TRIG, LOW);
  pinMode(Cfg::ECHO, INPUT);
  for (int pin : {Cfg::ENC_L_A, Cfg::ENC_L_B, Cfg::ENC_R_A, Cfg::ENC_R_B}) {
    pinMode(pin, INPUT);
  }

  digitalWrite(Cfg::OE, LOW);

  phaseL = (digitalRead(Cfg::ENC_L_A) << 1) | digitalRead(Cfg::ENC_L_B);
  phaseR = (digitalRead(Cfg::ENC_R_A) << 1) | digitalRead(Cfg::ENC_R_B);

  attachInterrupt(digitalPinToInterrupt(Cfg::ENC_L_A), leftEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Cfg::ENC_L_B), leftEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Cfg::ENC_R_A), rightEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Cfg::ENC_R_B), rightEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Cfg::ECHO), echoEdge, CHANGE);

  bootID = esp_random() | 1u;

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  if (!WiFi.config(IPAddress(192, 168, 4, 20), IPAddress(192, 168, 4, 1),
                   IPAddress(255, 255, 255, 0))) {
    fault("IP_CONFIG");
    return;
  }

  WiFi.begin(Cfg::SSID, Cfg::PASSWORD);
  lastControl = millis();

  Serial.println("SC6 STABILITY-1 ready; main IP 192.168.4.20; camera AP ESP32-CAM-MB.");
  Serial.println(Cart::configurationValid()
                     ? "Encoder calibration enabled. Use matching SC6 Python files."
                     : "CALIBRATION REQUIRED: following locked.");
}

void loop() {
  if (!pwmOK) {
    delay(10);
    return;
  }

  uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    if (moving()) {
      fault("WIFI_LOST");
    }
    if (udpOK) {
      udp.stop();
      udpOK = false;
      sessionID = 0;
      sessionStopped = false;
    }
    if (now - lastReconnect >= 5000) {
      lastReconnect = now;
      WiFi.reconnect();
    }
  } else {
    if (!udpOK) {
      udpOK = udp.begin(Cfg::PORT);
    }
    if (udpOK) {
      receive(now);
    }
  }

  now = millis();
  if (moving() && now - lastCommand >= Cfg::COMMAND_TIMEOUT_MS) {
    fault("COMMAND_TIMEOUT");
  }

  rangeTask(now);

  if (now - lastControl >= Cfg::CONTROL_MS) {
    float dt = (now - lastControl) / 1000.0f;
    lastControl = now;
    portENTER_CRITICAL(&encMux);
    ticksL = countL;
    ticksR = countR;
    errorsL = badL;
    errorsR = badR;
    portEXIT_CRITICAL(&encMux);

    int32_t dl = (int32_t)(ticksL - oldL), dr = (int32_t)(ticksR - oldR);
    oldL = ticksL;
    oldR = ticksR;

    if (moving() && dt > 0.08f) {
      fault("CONTROL_OVERRUN");
    }

    if (Cart::configurationValid()) {
      float circumference = 3.14159265f * Cfg::WHEEL_DIAMETER_M;
      float l = dl * Cfg::ENCODER_SIGN_L * circumference / Cfg::COUNTS_PER_REV_L / dt;
      float r = dr * Cfg::ENCODER_SIGN_R * circumference / Cfg::COUNTS_PER_REV_R / dt;
      speedL = 0.65f * speedL + 0.35f * l;
      speedR = 0.65f * speedR + 0.35f * r;
      control.speeds(speedL, speedR);
    }

    if (control.mode == Cart::Mode::FOLLOW && (errorsL - oldBadL > 12 || errorsR - oldBadR > 12)) {
      fault("ENCODER_NOISE");
    }
    oldBadL = errorsL;
    oldBadR = errorsR;

    if (testSide) {
      uint32_t elapsed = now - testStarted;
      if (elapsed >= Cfg::TEST_MS) {
        stop("TEST_DONE");
      } else {
        float fraction =
            std::min(1.0f, std::min(elapsed / 500.0f, (Cfg::TEST_MS - elapsed) / 500.0f));
        float smooth = fraction * fraction * (3 - 2 * fraction);
        int pwm = int(Cfg::TEST_PWM * smooth);
        control.pwmL = (testSide == 3 || testSide == 5) ? pwm : 0;
        control.pwmR = (testSide == 4 || testSide == 5) ? pwm : 0;
      }
    } else {
      control.tick(now, dt);
    }

    motors();
  }

  if (now - lastTelemetry >= 100) {
    lastTelemetry = now;
    telemetry(now);
  }

  delay(1);
}
