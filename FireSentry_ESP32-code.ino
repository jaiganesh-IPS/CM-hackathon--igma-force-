// ============================================
//   🔥 FireSentry — ESP32 Arduino Code v2.0
//   Autonomous Fire Detection & Suppression
//   Features: PWM Speed Control, Buzzer Alert,
//   Auto-Reverse, Fire Counter, OLED Animations
// ============================================

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <WebSocketsServer.h>

// ─── WiFi Credentials ───────────────────────
const char* ssid     = "YOUR_WIFI_NAME";
const char* password = "YOUR_WIFI_PASSWORD";

// ─── OLED ────────────────────────────────────
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ─── WebSocket (port 81) ─────────────────────
WebSocketsServer webSocket(81);

// ─── Pin Definitions ─────────────────────────
#define FLAME_PIN    34   // Flame sensor digital out
#define LM35_PIN     35   // LM35 analog out
#define TRIG_PIN      5   // HC-SR04 Trigger
#define ECHO_PIN     18   // HC-SR04 Echo
#define IN1          26   // L298N motor control
#define IN2          27
#define IN3          14
#define IN4          12
#define ENA          25   // PWM speed left motor
#define ENB          33   // PWM speed right motor
#define RELAY_PIN     4   // Water pump relay
#define BUZZER_PIN   32   // Buzzer for fire alert

// ─── PWM Config ──────────────────────────────
#define PWM_FREQ     1000
#define PWM_RES         8   // 8-bit: 0-255
#define PWM_CH_A        0
#define PWM_CH_B        1
#define SPEED_NORMAL  180   // 0-255
#define SPEED_TURN    140

// ─── Constants ───────────────────────────────
#define OBSTACLE_DIST  20   // cm - obstacle threshold
#define FIRE_TEMP      50.0 // °C - fire trigger temp
#define PUMP_DURATION 3000  // ms - spray duration
#define GRID_SIZE      10

// ─── State Machine ───────────────────────────
enum RobotState { PATROLLING, OBSTACLE_AVOID, FIRE_DETECTED, SUPPRESSING, RETURNING };
RobotState currentState = PATROLLING;

// ─── Variables ───────────────────────────────
int   posX       = 0;
int   posY       = 0;
int   fireCount  = 0;
float temperature = 0;
long  distance    = 100;
unsigned long pumpStartTime = 0;
unsigned long lastSendTime  = 0;
unsigned long loopCount     = 0;
int   patrolDir  = 1;   // 1 = forward, -1 = backward

// ─── Startup ─────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== FireSentry v2.0 Booting ===");

  // Motor pins
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  // PWM channels for speed control
  ledcSetup(PWM_CH_A, PWM_FREQ, PWM_RES);
  ledcSetup(PWM_CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENA, PWM_CH_A);
  ledcAttachPin(ENB, PWM_CH_B);
  ledcWrite(PWM_CH_A, 0);
  ledcWrite(PWM_CH_B, 0);

  // Sensor + relay pins
  pinMode(FLAME_PIN, INPUT);
  pinMode(TRIG_PIN,  OUTPUT);
  pinMode(ECHO_PIN,  INPUT);
  pinMode(RELAY_PIN, OUTPUT); digitalWrite(RELAY_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);

  // OLED init
  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED not found!");
  } else {
    showBootAnimation();
  }

  // WiFi connect
  showOLED_Connecting();
  WiFi.begin(ssid, password);
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500); Serial.print("."); attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi Connected! IP: " + WiFi.localIP().toString());
    webSocket.begin();
    webSocket.onEvent(webSocketEvent);
    showOLED_IP(WiFi.localIP().toString());
  } else {
    Serial.println("\nWiFi FAILED — running offline");
    showOLED_Offline();
  }

  beep(2, 100); // ready beep
  delay(1500);
}

// ─── Main Loop ───────────────────────────────
void loop() {
  webSocket.loop();
  loopCount++;

  temperature = readTemperature();
  distance    = readDistance();
  bool flameSensor = (digitalRead(FLAME_PIN) == LOW);
  bool tempAlarm   = (temperature > FIRE_TEMP);

  // State transitions
  switch (currentState) {

    case PATROLLING:
      if (flameSensor || tempAlarm) {
        currentState = FIRE_DETECTED;
        fireCount++;
        Serial.println(">>> FIRE DETECTED! Count=" + String(fireCount));
        beep(3, 200);
      } else if (distance < OBSTACLE_DIST) {
        currentState = OBSTACLE_AVOID;
      } else {
        doPatrol();
      }
      break;

    case OBSTACLE_AVOID:
      stopMotors();
      delay(300);
      moveBackward(400);
      turnRight(600);
      currentState = PATROLLING;
      break;

    case FIRE_DETECTED:
      stopMotors();
      activatePump();
      pumpStartTime = millis();
      currentState  = SUPPRESSING;
      break;

    case SUPPRESSING:
      if (millis() - pumpStartTime >= PUMP_DURATION) {
        deactivatePump();
        delay(800);
        currentState = PATROLLING;
        Serial.println(">>> Fire suppressed. Resuming patrol.");
      }
      break;

    default:
      currentState = PATROLLING;
  }

  // Update OLED every 300ms
  if (loopCount % 3 == 0) {
    updateOLED(flameSensor || tempAlarm, temperature, distance);
  }

  // Send WebSocket data every 500ms
  if (millis() - lastSendTime > 500) {
    String stateStr = stateToString(currentState);
    sendData(stateStr, posX, posY, temperature, distance, fireCount);
    lastSendTime = millis();
  }

  delay(100);
}

// ─── Motor Control ───────────────────────────
void setSpeed(int left, int right) {
  ledcWrite(PWM_CH_A, left);
  ledcWrite(PWM_CH_B, right);
}

void moveForward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  setSpeed(SPEED_NORMAL, SPEED_NORMAL);
  posY += patrolDir;
}

void moveBackward(int ms) {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  setSpeed(SPEED_NORMAL, SPEED_NORMAL);
  delay(ms);
  stopMotors();
}

void turnRight(int ms) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  setSpeed(SPEED_TURN, SPEED_TURN);
  delay(ms);
  stopMotors();
  posX++;
}

void turnLeft(int ms) {
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  setSpeed(SPEED_TURN, SPEED_TURN);
  delay(ms);
  stopMotors();
  posX--;
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  setSpeed(0, 0);
}

// ─── Patrol Logic (snake grid pattern) ───────
void doPatrol() {
  if (posY >= GRID_SIZE - 1 || posY <= 0) {
    patrolDir = -patrolDir;
    turnRight(700);
    delay(200);
    moveForward();
    delay(400);
    turnRight(700);
  } else {
    moveForward();
  }
}

// ─── Pump Control ────────────────────────────
void activatePump()   { digitalWrite(RELAY_PIN, HIGH); Serial.println("Pump ON"); }
void deactivatePump() { digitalWrite(RELAY_PIN, LOW);  Serial.println("Pump OFF"); }

// ─── Buzzer ──────────────────────────────────
void beep(int times, int ms) {
  for (int i = 0; i < times; i++) {
    digitalWrite(BUZZER_PIN, HIGH); delay(ms);
    digitalWrite(BUZZER_PIN, LOW);  delay(ms);
  }
}

// ─── Sensors ─────────────────────────────────
float readTemperature() {
  int   raw  = analogRead(LM35_PIN);
  float volt = (raw / 4095.0) * 3.3;
  return volt * 100.0;
}

long readDistance() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long dur = pulseIn(ECHO_PIN, HIGH, 30000);
  return (dur == 0) ? 999 : dur * 0.034 / 2;
}

// ─── WebSocket ───────────────────────────────
void webSocketEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  if (type == WStype_CONNECTED) {
    Serial.println("Dashboard connected: client " + String(num));
    beep(1, 80);
  }
}

void sendData(String state, int x, int y, float temp, long dist, int fires) {
  String json = "{\"state\":\"" + state +
                "\",\"x\":"    + x +
                ",\"y\":"      + y +
                ",\"temp\":"   + String(temp, 1) +
                ",\"dist\":"   + dist +
                ",\"fires\":"  + fires + "}";
  webSocket.broadcastTXT(json);
}

String stateToString(RobotState s) {
  switch (s) {
    case PATROLLING:     return "PATROLLING";
    case OBSTACLE_AVOID: return "OBSTACLE";
    case FIRE_DETECTED:  return "FIRE";
    case SUPPRESSING:    return "SUPPRESSING";
    default:             return "IDLE";
  }
}

// ─── OLED Screens ────────────────────────────
void showBootAnimation() {
  display.clearDisplay();
  for (int i = 0; i <= 128; i += 8) {
    display.clearDisplay();
    display.drawRect(0, 20, i, 10, WHITE);
    display.fillRect(0, 20, i, 10, WHITE);
    display.setTextSize(1); display.setTextColor(WHITE);
    display.setCursor(30, 40); display.println("FireSentry v2.0");
    display.display(); delay(30);
  }
  display.clearDisplay();
  display.setTextSize(2); display.setTextColor(WHITE);
  display.setCursor(8, 20); display.println("FireSentry");
  display.setTextSize(1);
  display.setCursor(38, 50); display.println("v2.0 Ready");
  display.display(); delay(1500);
}

void showOLED_Connecting() {
  display.clearDisplay();
  display.setTextSize(1); display.setTextColor(WHITE);
  display.setCursor(20, 10); display.println("Connecting WiFi");
  display.setCursor(30, 28); display.println("Please wait...");
  display.display();
}

void showOLED_IP(String ip) {
  display.clearDisplay();
  display.setTextSize(1); display.setTextColor(WHITE);
  display.setCursor(10, 0);  display.println("WiFi Connected!");
  display.drawLine(0, 11, 128, 11, WHITE);
  display.setCursor(0, 16);  display.println("Open Chrome:");
  display.setCursor(0, 28);  display.println(ip);
  display.setCursor(0, 40);  display.println("Port :81");
  display.drawLine(0, 52, 128, 52, WHITE);
  display.setCursor(20, 56); display.println("FireSentry Ready");
  display.display();
}

void showOLED_Offline() {
  display.clearDisplay();
  display.setTextSize(1); display.setTextColor(WHITE);
  display.setCursor(10, 10); display.println("WiFi FAILED");
  display.setCursor(5,  28); display.println("Running Offline");
  display.display();
}

void updateOLED(bool fire, float temp, long dist) {
  display.clearDisplay();
  display.setTextColor(WHITE);

  if (fire) {
    // Fire screen — flashing alert
    display.setTextSize(2);
    display.setCursor(10, 4);  display.println("!! FIRE !!");
    display.setTextSize(1);
    display.setCursor(0, 30);  display.print("Temp: "); display.print(temp,1); display.println(" C");
    display.setCursor(0, 42);  display.print("Fires: "); display.println(fireCount);
    display.drawRect(0, 0, 128, 64, WHITE);
    display.drawRect(2, 2, 124, 60, WHITE);
  } else {
    // Normal patrol screen
    display.setTextSize(1);
    display.setCursor(22, 0); display.println("** FIRESENTRY **");
    display.drawLine(0, 10, 128, 10, WHITE);

    display.setCursor(0, 14);
    display.print("Temp : "); display.print(temp, 1); display.println(" C");

    display.setCursor(0, 25);
    display.print("Dist : "); display.print(dist); display.println(" cm");

    display.setCursor(0, 36);
    display.print("Pos  : X="); display.print(posX);
    display.print(" Y=");       display.println(posY);

    display.setCursor(0, 47);
    display.print("Fires: "); display.println(fireCount);

    display.drawLine(0, 55, 128, 55, WHITE);
    display.setCursor(8, 57);

    String st = stateToString(currentState);
    display.println(st);
  }
  display.display();
}
