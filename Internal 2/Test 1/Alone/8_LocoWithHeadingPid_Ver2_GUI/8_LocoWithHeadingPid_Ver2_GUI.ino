#include <Bluepad32.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <WiFi.h>
#include <WebServer.h>

ControllerPtr myController = nullptr;

// I2C bus with BNO055 : Wire
#define BNO_ADDR 0x28
Adafruit_BNO055 bno = Adafruit_BNO055(55, BNO_ADDR, &Wire);
const int BNO_SDA = 21;
const int BNO_SCL = 22;

// ----HEADING PID VARIABLES ---
float targetHeading = 0.0;
float robotHeading = 0.0;
float headingOffset = 0.0;

float headingError = 0.0;
float headingKp = 1.50; 
float headingKi = 0.0001;
float headingKd = 0.15;

float headingIntegral = 0.0;
float prevHeadingError = 0.0;
unsigned long prevHeadingTime = 0;

// Motor pins
const int DIR_FL = 5; const int PWM_FL = 16;
const int DIR_FR = 23; const int PWM_FR = 19;
const int DIR_BL = 12; const int PWM_BL = 4;
const int DIR_BR = 13; const int PWM_BR = 18;

const float MAX_PWM = 130.0;
const float DEADZONE = 55.0; // Reverted to your 55.0 preference

bool wasTranslating = false;
unsigned long lastOptionTime = 0;
unsigned long lastButtonTime = 0;
unsigned long lastRXTime = 0;

// ==========================================
// WEB SERVER HTML & HANDLERS (The GUI)
// ==========================================
WebServer server(80);

const char tuning_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: sans-serif; text-align: center; background: #1a1a1a; color: white; padding: 20px; }
    .card { background: #333; padding: 20px; border-radius: 15px; max-width: 400px; margin: auto; box-shadow: 0 4px 8px rgba(0,0,0,0.5); }
    input { font-size: 18px; width: 80px; padding: 8px; margin: 10px; border-radius: 5px; border: none; text-align: center; }
    button { font-size: 18px; padding: 10px 20px; border-radius: 5px; border: none; background: #00ffcc; color: black; font-weight: bold; cursor: pointer; }
    .stat { font-size: 20px; color: #00ffcc; font-weight: bold; margin: 10px 0; }
    .label { color: #888; font-size: 14px; text-transform: uppercase; }
  </style>
</head>
<body>
  <h2>Robot PID Tuner</h2>
  <div class="card">
    <div class="label">Heading Data</div>
    <div class="stat">Target: <span id="t">0</span> | Actual: <span id="a">0</span></div>
    <div class="stat" style="color:#ff3366">Error: <span id="e">0</span></div>
    <hr style="border:0; border-top:1px solid #444;">
    <div style="margin: 15px 0;">
      Kp: <input type="number" id="kp" step="0.1"><button onclick="send('setKp','kp')">SET</button><br>
      Current: <span id="kpv" class="stat">0</span>
    </div>
    <div style="margin: 15px 0;">
      Ki: <input type="number" id="ki" step="0.0001"><button onclick="send('setKi','ki')">SET</button><br>
      Current: <span id="kiv" class="stat">0</span>
    </div>
    <div style="margin: 15px 0;">
      Kd: <input type="number" id="kd" step="0.01"><button onclick="send('setKd','kd')">SET</button><br>
      Current: <span id="kdv" class="stat">0</span>
    </div>
  </div>
  <script>
    function send(param, id) {
      let val = document.getElementById(id).value;
      if(val) fetch(`/tune?${param}=${val}`);
    }
    setInterval(() => {
      fetch('/data').then(r => r.json()).then(d => {
        document.getElementById('t').innerText = d.t.toFixed(1);
        document.getElementById('a').innerText = d.a.toFixed(1);
        document.getElementById('e').innerText = d.e.toFixed(1);
        document.getElementById('kpv').innerText = d.kp.toFixed(2);
        document.getElementById('kiv').innerText = d.ki.toFixed(4);
        document.getElementById('kdv').innerText = d.kd.toFixed(3);
      });
    }, 250);
  </script>
</body>
</html>
)rawliteral";

void handleData() {
  String json = "{\"t\":" + String(targetHeading) + ",\"a\":" + String(robotHeading) + ",\"e\":" + String(headingError);
  json += ",\"kp\":" + String(headingKp) + ",\"ki\":" + String(headingKi, 4) + ",\"kd\":" + String(headingKd, 3) + "}";
  server.send(200, "application/json", json);
}

void handleTune() {
  if (server.hasArg("setKp")) headingKp = server.arg("setKp").toFloat();
  if (server.hasArg("setKi")) headingKi = server.arg("setKi").toFloat();
  if (server.hasArg("setKd")) headingKd = server.arg("setKd").toFloat();
  server.send(200, "text/plain", "OK");
}

// ==========================================
// YOUR ORIGINAL CODE (UNCHANGED)
// ==========================================

struct Motor{
  int dirPin, pwmPin;
  bool isInverted;

  Motor (int dir, int pwm, bool inverted){
    dirPin = dir;
    pwmPin = pwm;
    isInverted = inverted;
  }

  void begin(){
    pinMode(dirPin, OUTPUT);
    pinMode(pwmPin, OUTPUT);
    driveMotor(0);
  }

  void driveMotor(int pwm){
    if (pwm > MAX_PWM) pwm = MAX_PWM;
    if (pwm < -MAX_PWM) pwm = -MAX_PWM;

    if (pwm > 0 && pwm < DEADZONE) pwm = DEADZONE;
    if (pwm < 0 && pwm > -DEADZONE) pwm = -DEADZONE;

    if (pwm >= 0){
      digitalWrite(dirPin, isInverted ? LOW : HIGH);
      analogWrite(pwmPin, pwm);
    }
    else{
      digitalWrite(dirPin, isInverted ? HIGH : LOW);
      analogWrite(pwmPin, abs(pwm));
    }
  }
};

Motor mFL(DIR_FL, PWM_FL, false);
Motor mFR(DIR_FR, PWM_FR, true);
Motor mBL(DIR_BL, PWM_BL, true);
Motor mBR(DIR_BR, PWM_BR, false);

void readBNO(){
  sensors_event_t event;
  bno.getEvent(&event);

  robotHeading = event.orientation.x - headingOffset;
  if (robotHeading > 180.0) robotHeading -= 360.0;
  if (robotHeading < -180.0) robotHeading += 360.0;
}

float headingPID(){
  unsigned long currentHeadingTime = millis();
  float headingdt = (currentHeadingTime - prevHeadingTime) / 1000.0;
  
  static float rotPWM = 0.0;

  if (headingdt >= 0.02){
    readBNO();
    headingError = targetHeading - robotHeading;

    if (headingError > 180.0) headingError -= 360.0;
    if (headingError < -180.0) headingError += 360.0;

    if (abs(headingError) < 1.5){
      headingError = 0;
      rotPWM = 0;
      headingIntegral = 0;
      prevHeadingError = 0;
      prevHeadingTime = currentHeadingTime;
      return 0;
    }

    headingIntegral += (headingError * headingdt);
    if (headingIntegral > 500) headingIntegral = 500;
    if (headingIntegral < -500) headingIntegral = -500;

    rotPWM = ((headingKp * headingError) + (headingKi * headingIntegral) + (headingKd * ((headingError - prevHeadingError) / headingdt)));
    
    prevHeadingError = headingError;
    prevHeadingTime = currentHeadingTime;
  }
  return rotPWM;
}

void locomotion(ControllerPtr ctl){
  if (ctl && ctl->isConnected()){
    float LY = -ctl->axisY();
    float LX = ctl->axisX();
    float RX = ctl->axisRX();

    if (millis() - lastOptionTime >= 500){
      if(ctl->miscButtons() & 0x04){
        sensors_event_t event;
        bno.getEvent(&event);
        headingOffset = event.orientation.x;
        targetHeading = 0;
        headingIntegral = 0;
        lastOptionTime = millis();

        LY = 0; LX = 0; RX = 0;
      }
    }

    if (millis() - lastButtonTime >= 500){
      if(ctl->b()) {targetHeading = 0; lastButtonTime = millis(); }
      if(ctl->y()) {targetHeading = 90; lastButtonTime = millis(); }
      if(ctl->x()) {targetHeading = 180; lastButtonTime = millis(); }
      if(ctl->a()) {targetHeading = -90; lastButtonTime = millis(); }
    }

    if (abs(LY) < DEADZONE) LY = 0;
    if (abs(LX) < DEADZONE) LX = 0;
    if (abs(RX) < DEADZONE) RX = 0;

    readBNO();

    float fwd = (LY / 512.0) * MAX_PWM;
    float str = (LX / 512.0) * MAX_PWM;
    
    
    bool isTranslating = (abs(LY) > 0 || abs(LX) > 0);

    if (!isTranslating && wasTranslating){
      headingIntegral = 0;
    }
    wasTranslating = isTranslating;

    if (millis() - lastRXTime >= 20){
      if (abs(RX) > 0){
        if (RX > 0) targetHeading += 1.5;
        if (RX < 0) targetHeading -= 1.5;

        if (targetHeading > 180.0) targetHeading -= 360.0;
        if (targetHeading < -180.0) targetHeading += 360.0;

        lastRXTime = millis();
      }
    }

    float rot = headingPID();
    if(rot > MAX_PWM) rot = MAX_PWM;
    if(rot < -MAX_PWM) rot = -MAX_PWM;

    float targetFL = fwd + str + rot;
    float targetFR = fwd - str - rot;
    float targetBL = fwd - str + rot;
    float targetBR = fwd + str - rot;

    float maxPWM = max(abs(targetFL), max(abs(targetFR), max(abs(targetBL), abs(targetBR))));
    if (maxPWM > MAX_PWM){
      targetFL = (targetFL / maxPWM) * MAX_PWM;
      targetFR = (targetFR / maxPWM) * MAX_PWM;
      targetBL = ((targetBL / maxPWM) * MAX_PWM) * 0.6;
      targetBR = (targetBR / maxPWM) * MAX_PWM;
    }

    mFL.driveMotor((int)targetFL);
    mFR.driveMotor((int)targetFR);
    mBL.driveMotor((int)targetBL);
    mBR.driveMotor((int)targetBR);

    Serial.printf("RX: %.0f | rotPWM: %.0f | targetHeading: %.0f | robotHeading: %.0f\n", RX, rot, targetHeading, robotHeading);
  }
  else{
    mFL.driveMotor(0); mFR.driveMotor(0); mBL.driveMotor(0); mBR.driveMotor(0);
  }
}

void onConnectedController(ControllerPtr ctl){ myController = ctl; ctl->setColorLED(255, 50, 255); }
void onDisconnectedController(ControllerPtr ctl){ myController = nullptr; }

void setup() {
  Serial.begin(115200);

  // --- WiFi Setup ---
  WiFi.softAP("Robocon_Tuner", "12345678");
  server.on("/", [](){ server.send(200, "text/html", tuning_html); });
  server.on("/data", handleData);
  server.on("/tune", handleTune);
  server.begin();

  Wire.begin(BNO_SDA, BNO_SCL, 400000);
  if(!bno.begin()){ 
    Serial.println("No BNO found.");
    while (1);
  }
  bno.setExtCrystalUse(true);

  mFL.begin(); mFR.begin(); mBL.begin(); mBR.begin();
  BP32.setup(&onConnectedController, &onDisconnectedController);
}

void loop() {
  BP32.update();
  server.handleClient(); // This keeps the GUI running
  locomotion(myController);
  delay(10);
}