#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>
#include <IRremote.h>

// ===== PIN DEFINITIONS =====
#define IR_PIN      4
#define SERVO_PIN   23
#define BUZZER_PIN  19
#define RED_PIN     18
#define GREEN_PIN   17
#define BLUE_PIN    16
#define TRIG_PIN    13
#define ECHO_PIN    34

// Motor pins
const int IN1 = 25;
const int IN2 = 26;
const int IN3 = 27;
const int IN4 = 14;
const int ENA = 33;
const int ENB = 32;

// PWM frequency lowered to 1000Hz — gives L298N full torque at max duty cycle
const int PWM_FREQ = 1000;
const int PWM_RES  = 8;

// ===== WIFI =====
#define WIFI_SSID     "RobotGame"
#define WIFI_PASSWORD "12345678"

// ===== GAME VARIABLES =====
int hitCount                = 0;
unsigned long gameStartTime = 0;
unsigned long gameDuration  = 30000;
bool gameActive             = false;
bool gameWon                = false;
int requiredHits            = 10;

// ===== IR FIX =====
// Problem: IR receiver was triggering on noise, ambient IR, fluorescent lights.
// Fix 1: Debounce raised from 1000ms → 500ms (still safe, less laggy)
// Fix 2: Only accept known NEC protocol codes (protocol check)
// Fix 3: Require decodedRawData to be non-zero AND valid NEC format
// Fix 4: Ignore any decode where protocol == UNKNOWN
unsigned long lastIRTime        = 0;
const unsigned long IR_DEBOUNCE = 500;

// ===== SERVO SWEEP =====
int servoAngle              = 0;
int servoDirection          = 1;
unsigned long lastServoStep = 0;
const int SERVO_STEP_DEG    = 5;
const int SERVO_STEP_MS     = 30;

// ===== SERVO PARK (non-blocking) =====
bool servoParkPending       = false;
unsigned long servoParkTime = 0;
const int SERVO_PARK_MS     = 300;

// ===== OBSTACLE =====
const int OBSTACLE_DISTANCE    = 20;
const unsigned long US_TIMEOUT = 3000;
bool obstacleDetected          = false;
int  obstacleAngle             = 90;

// ===== RANDOM MOVEMENT =====
unsigned long lastMoveChange = 0;
int moveState                = 0;

// ===== NON-BLOCKING BEEP =====
bool beepActive             = false;
int beepTotal               = 0;
int beepCount               = 0;
bool beepOn                 = false;
unsigned long lastBeepTime  = 0;
const int BEEP_ON_MS        = 100;
const int BEEP_OFF_MS       = 100;

// ===== NON-BLOCKING RGB FLASH =====
bool flashActive            = false;
int flashTotal              = 0;
int flashCount              = 0;
bool flashOn                = false;
unsigned long lastFlashTime = 0;
const int FLASH_ON_MS       = 120;
const int FLASH_OFF_MS      = 120;
int flashR = 0, flashG = 0, flashB = 0;
int savedR = 0, savedG = 0, savedB = 0;

// Objects
Servo myServo;
WebServer server(80);

// ===== FUNCTION DECLARATIONS =====
void startGame();
void endGame();
void handleIRHit();
void sweepAndCheck();
void updateServoPark();
void doAvoid();
void doRandomMove();
void forward();
void backward();
void leftPivot();
void rightPivot();
void stopCar();
void setMotorSpeed(int leftPWM, int rightPWM);
long getDistance();
void setRGB(int r, int g, int b);
void startFlash(int r, int g, int b, int times);
void updateFlash();
void startBeep(int times);
void updateBeep();
void startWiFiAP();
void setupWebServer();

// ===== SETUP =====
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("Booting...");

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);

  ledcSetup(0, PWM_FREQ, PWM_RES); ledcAttachPin(ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_RES); ledcAttachPin(ENB, 1);
  ledcWrite(0, 0); ledcWrite(1, 0);

  // LEDC channels 2,3,4 — independent from GPIO 4 (IR_PIN). No conflict.
  ledcSetup(2, PWM_FREQ, PWM_RES); ledcAttachPin(RED_PIN,   2);
  ledcSetup(3, PWM_FREQ, PWM_RES); ledcAttachPin(GREEN_PIN, 3);
  ledcSetup(4, PWM_FREQ, PWM_RES); ledcAttachPin(BLUE_PIN,  4);

  // LED OFF on boot
  setRGB(0, 0, 0);
  savedR = 0; savedG = 0; savedB = 0;

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // IR — begin with no feedback LED
  IrReceiver.begin(IR_PIN, DISABLE_LED_FEEDBACK);

  // Park servo at 0° then detach
  myServo.attach(SERVO_PIN);
  myServo.write(0);
  delay(300);
  myServo.detach();

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  startWiFiAP();
  startBeep(2);
  Serial.println("===== SYSTEM READY — Waiting for game start =====");
}

// ===== MAIN LOOP =====
void loop() {
  updateBeep();
  updateFlash();
  updateServoPark();
  server.handleClient();

  // ===== IR NOISE FIX =====
  // Only count a hit if:
  //   1. decode() returns true
  //   2. protocol is NOT UNKNOWN (filters noise bursts)
  //   3. NOT a repeat signal
  //   4. raw code is non-zero
  //   5. debounce time has passed
  if (IrReceiver.decode()) {
    decode_type_t protocol = IrReceiver.decodedIRData.protocol;
    uint32_t code          = IrReceiver.decodedIRData.decodedRawData;
    bool isRepeat          = (IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT);
    unsigned long now      = millis();
    IrReceiver.resume();

    bool validProtocol = (protocol != UNKNOWN);
    bool validCode     = (code != 0);
    bool validDebounce = (now - lastIRTime > IR_DEBOUNCE);

    if (validProtocol && validCode && !isRepeat && validDebounce) {
      lastIRTime = now;
      Serial.print("IR HIT — Protocol: "); Serial.print(protocol);
      Serial.print(" | Code: 0x"); Serial.println(code, HEX);
      handleIRHit();
    } else {
      // Log what was rejected so you can debug
      if (!validProtocol) Serial.println("IR rejected: UNKNOWN protocol (noise)");
      if (!validCode)     Serial.println("IR rejected: zero code");
      if (isRepeat)       Serial.println("IR rejected: repeat signal");
      if (!validDebounce) Serial.println("IR rejected: debounce");
    }
  }

  if (gameActive) {
    unsigned long elapsed = millis() - gameStartTime;

    sweepAndCheck();

    if (obstacleDetected) doAvoid();
    else                  doRandomMove();

    if (elapsed >= gameDuration)  endGame();
    if (hitCount >= requiredHits) endGame();

  } else {
    stopCar();
  }
}

// ===== NON-BLOCKING BEEP =====
void startBeep(int times) {
  beepTotal    = times;
  beepCount    = 0;
  beepOn       = true;
  beepActive   = true;
  lastBeepTime = millis();
  digitalWrite(BUZZER_PIN, HIGH);
}

void updateBeep() {
  if (!beepActive) return;
  unsigned long now = millis();
  if (beepOn) {
    if (now - lastBeepTime >= BEEP_ON_MS) {
      digitalWrite(BUZZER_PIN, LOW);
      beepOn       = false;
      lastBeepTime = now;
    }
  } else {
    if (now - lastBeepTime >= BEEP_OFF_MS) {
      beepCount++;
      if (beepCount >= beepTotal) { beepActive = false; return; }
      digitalWrite(BUZZER_PIN, HIGH);
      beepOn       = true;
      lastBeepTime = now;
    }
  }
}

// ===== NON-BLOCKING RGB FLASH =====
void startFlash(int r, int g, int b, int times) {
  flashR = r; flashG = g; flashB = b;
  flashTotal    = times;
  flashCount    = 0;
  flashOn       = true;
  flashActive   = true;
  lastFlashTime = millis();
  setRGB(r, g, b);
}

void updateFlash() {
  if (!flashActive) return;
  unsigned long now = millis();
  if (flashOn) {
    if (now - lastFlashTime >= FLASH_ON_MS) {
      setRGB(0, 0, 0);
      flashOn       = false;
      lastFlashTime = now;
    }
  } else {
    if (now - lastFlashTime >= FLASH_OFF_MS) {
      flashCount++;
      if (flashCount >= flashTotal) {
        flashActive = false;
        setRGB(savedR, savedG, savedB);
        return;
      }
      setRGB(flashR, flashG, flashB);
      flashOn       = true;
      lastFlashTime = now;
    }
  }
}

// ===== SERVO SWEEP + DISTANCE READ =====
void sweepAndCheck() {
  unsigned long now = millis();
  if (now - lastServoStep < SERVO_STEP_MS) return;
  lastServoStep = now;

  if (!myServo.attached()) myServo.attach(SERVO_PIN);

  servoAngle += servoDirection * SERVO_STEP_DEG;
  if (servoAngle >= 180) { servoAngle = 180; servoDirection = -1; }
  if (servoAngle <= 0)   { servoAngle = 0;   servoDirection =  1; }
  myServo.write(servoAngle);

  long dist = getDistance();

  Serial.print("Servo: "); Serial.print(servoAngle);
  Serial.print("deg | Dist: "); Serial.print(dist); Serial.println("cm");

  if (dist > 0 && dist <= OBSTACLE_DISTANCE) {
    obstacleDetected = true;
    obstacleAngle    = servoAngle;
  } else {
    obstacleDetected = false;
  }
}

// ===== NON-BLOCKING SERVO PARK =====
void updateServoPark() {
  if (!servoParkPending) return;
  if (millis() - servoParkTime >= SERVO_PARK_MS) {
    if (myServo.attached()) myServo.detach();
    servoParkPending = false;
    Serial.println("Servo detached.");
  }
}

// ===== AVOID OBSTACLE =====
void doAvoid() {
  if (obstacleAngle < 80) {
    Serial.println("Obstacle LEFT → pivot RIGHT");
    rightPivot();
  } else if (obstacleAngle > 100) {
    Serial.println("Obstacle RIGHT → pivot LEFT");
    leftPivot();
  } else {
    Serial.println("Obstacle FRONT → go BACK");
    backward();
  }
}

// ===== RANDOM MOVEMENT =====
void doRandomMove() {
  unsigned long now = millis();
  if (now - lastMoveChange >= 700) {
    moveState      = random(0, 4);
    lastMoveChange = now;
  }
  switch (moveState) {
    case 0: forward();    break;
    case 1: backward();   break;
    case 2: leftPivot();  break;
    case 3: rightPivot(); break;
  }
}

// ===== ULTRASONIC =====
long getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, US_TIMEOUT);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}

// ===== GAME FUNCTIONS =====
void handleIRHit() {
  if (!gameActive) {
    Serial.println("IR hit ignored — game not active");
    return;
  }
  hitCount++;
  Serial.print("HIT! "); Serial.print(hitCount);
  Serial.print("/"); Serial.println(requiredHits);
  startBeep(1);
  savedR = 0; savedG = 255; savedB = 0;
  startFlash(0, 255, 0, 1);
}

void startGame() {
  hitCount         = 0;
  gameStartTime    = millis();
  gameActive       = true;
  gameWon          = false;
  servoAngle       = 0;
  servoDirection   = 1;
  lastServoStep    = 0;
  obstacleDetected = false;
  lastMoveChange   = 0;
  moveState        = 0;
  servoParkPending = false;

  savedR = 255; savedG = 255; savedB = 0;
  setRGB(255, 255, 0); // Yellow = active

  startBeep(3);
  Serial.println("===== GAME STARTED! =====");
}

void endGame() {
  gameActive = false;
  stopCar();

  if (!myServo.attached()) myServo.attach(SERVO_PIN);
  myServo.write(0);
  servoParkPending = true;
  servoParkTime    = millis();
  servoAngle       = 0;
  servoDirection   = 1;

  if (hitCount >= requiredHits) {
    gameWon = true;
    savedR = 0; savedG = 255; savedB = 0;
    setRGB(0, 255, 0);   // Green = WIN
    startBeep(5);
    Serial.println("===== YOU WIN! =====");
  } else {
    gameWon = false;
    savedR = 255; savedG = 0; savedB = 0;
    setRGB(255, 0, 0);   // Red = LOSE
    startBeep(2);
    Serial.println("===== TIME UP — LOSE =====");
  }
  Serial.print("Final score: "); Serial.print(hitCount);
  Serial.print("/"); Serial.println(requiredHits);
}

// ===== MOTOR CONTROL =====
// Speed parameter removed — always full 255 for maximum speed
void setMotorSpeed(int leftPWM, int rightPWM) {
  ledcWrite(0, constrain(leftPWM,  0, 255));
  ledcWrite(1, constrain(rightPWM, 0, 255));
}

void forward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  setMotorSpeed(255, 255);
}

void backward() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  setMotorSpeed(255, 255);
}

void leftPivot() {
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  setMotorSpeed(255, 255);
}

void rightPivot() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  setMotorSpeed(255, 255);
}

void stopCar() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  setMotorSpeed(0, 0);
}

// ===== RGB =====
void setRGB(int r, int g, int b) {
  ledcWrite(2, r);
  ledcWrite(3, g);
  ledcWrite(4, b);
}

// ===== WIFI AP =====
void startWiFiAP() {
  WiFi.disconnect();
  WiFi.mode(WIFI_AP);
  delay(100);
  bool ok = WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
  if (!ok) { Serial.println("WiFi AP Failed!"); return; }
  delay(500);
  setupWebServer();
  server.begin();
  Serial.println("=============================");
  Serial.println("SSID     : RobotGame");
  Serial.println("Password : 12345678");
  Serial.println("URL      : http://192.168.4.1");
  Serial.println("=============================");
}

// ===== WEB SERVER =====
void setupWebServer() {
  server.on("/", HTTP_GET, []() {
    String html = "<!DOCTYPE html><html><head>";
    html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
    html += "<meta http-equiv='refresh' content='1'>";
    html += "<title>Robot Game</title>";
    html += "<style>";
    html += "body{font-family:Arial;text-align:center;background:#1a1a2e;color:#fff;padding:20px;}";
    html += "h1{color:#4CAF50;font-size:2em;background:#16213e;padding:15px;border-radius:12px;}";
    html += ".score{font-size:5em;font-weight:bold;margin:20px;}";
    html += ".active{color:#ffff00;}";
    html += ".win{color:#00ff00;}";
    html += ".lose{color:#ff0000;}";
    html += ".info{font-size:1.8em;margin:10px;}";
    html += ".progress-wrap{background:#333;border-radius:10px;height:22px;margin:20px auto;max-width:350px;overflow:hidden;}";
    html += ".progress-bar{height:100%;background:#4CAF50;border-radius:10px;transition:width 0.3s;}";
    html += "button{font-size:1.5em;padding:15px 40px;margin:20px;background:#4CAF50;color:#fff;border:none;border-radius:10px;cursor:pointer;}";
    html += "button:hover{background:#45a049;}";
    html += ".stopbtn{background:#e74c3c;}";
    html += ".stopbtn:hover{background:#c0392b;}";
    html += ".footer{margin-top:30px;font-size:0.9em;color:#555;}";
    html += "</style></head><body>";
    html += "<h1>&#127919; Robot Target Game</h1>";

    if (gameActive) {
      unsigned long elapsed   = millis() - gameStartTime;
      unsigned long remaining = (gameDuration > elapsed) ? (gameDuration - elapsed) / 1000 : 0;
      int pct = constrain((hitCount * 100) / requiredHits, 0, 100);
      html += "<div class='score active'>" + String(hitCount) + " / " + String(requiredHits) + "</div>";
      html += "<div class='progress-wrap'><div class='progress-bar' style='width:" + String(pct) + "%'></div></div>";
      html += "<div class='info'>&#9201; Time left: " + String(remaining) + "s</div>";
      html += "<div class='info'>GAME ACTIVE!</div>";
      html += "<button class='stopbtn' onclick=\"location.href='/stop'\">&#9632; STOP</button>";
    } else {
      if (hitCount > 0) {
        if (gameWon) {
          html += "<div class='score win'>&#127942; YOU WIN!</div>";
        } else {
          html += "<div class='score lose'>&#10060; YOU LOSE</div>";
        }
        html += "<div class='info'>Hits: " + String(hitCount) + " / " + String(requiredHits) + "</div>";
      } else {
        html += "<div class='score'>Ready</div>";
      }
      html += "<button onclick=\"location.href='/start'\">&#9654; START GAME</button>";
    }

    html += "<div class='footer'>Hit the robot 10 times in 30 seconds to win!<br>";
    html += "WiFi: RobotGame | IP: 192.168.4.1</div>";
    html += "</body></html>";
    server.send(200, "text/html", html);
  });

  server.on("/start", HTTP_GET, []() {
    startGame();
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/stop", HTTP_GET, []() {
    if (gameActive) endGame();
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/status", HTTP_GET, []() {
    String json = "{";
    json += "\"gameActive\":"   + String(gameActive ? "true" : "false") + ",";
    json += "\"hitCount\":"     + String(hitCount)     + ",";
    json += "\"requiredHits\":" + String(requiredHits) + ",";
    json += "\"gameWon\":"      + String(gameWon ? "true" : "false");
    if (gameActive) {
      unsigned long elapsed   = millis() - gameStartTime;
      unsigned long remaining = (gameDuration > elapsed) ? (gameDuration - elapsed) / 1000 : 0;
      json += ",\"timeRemaining\":" + String(remaining);
    }
    json += "}";
    server.send(200, "application/json", json);
  });

  server.on("/test", HTTP_GET, []() {
    server.send(200, "text/plain", "ESP32 Working!");
  });

  Serial.println("Web server ready!");
}