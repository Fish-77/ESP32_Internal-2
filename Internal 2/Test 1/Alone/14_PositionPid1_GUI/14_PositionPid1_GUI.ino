#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <math.h>
#include <driver/pcnt.h>

// ==========================================
// WIFI & WEB GUI SETUP
// ==========================================
WebServer server(80);

const char* html_page = R"HTML(
<!DOCTYPE html>
<html>
<head>
  <title>Robocon PID Tuner</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; text-align: center; background: #121212; color: #ffffff; }
    .container { display: flex; flex-wrap: wrap; justify-content: center; }
    .card { background: #1e1e1e; border: 1px solid #333; padding: 20px; margin: 10px; border-radius: 8px; width: 250px; }
    .telemetry { width: 100%; max-width: 540px; }
    .data-row { display: flex; justify-content: space-between; font-size: 1.2em; margin: 10px 0; font-family: monospace; }
    input { width: 90px; padding: 5px; background: #333; color: #fff; border: 1px solid #555; text-align: center; }
    button { padding: 5px 15px; margin-left: 5px; background: #007bff; color: white; border: none; border-radius: 3px; cursor: pointer; }
    button:hover { background: #0056b3; }
    .btn-reset { background: #dc3545; padding: 15px 30px; font-size: 1.2em; font-weight: bold; width: 100%; max-width: 540px; margin-top: 15px;}
    .btn-reset:hover { background: #a71d2a; }
  </style>
</head>
<body>
  <h2>Holonomic PID Tuner</h2>
  
  <div class="container">
    <div class="card telemetry">
      <h3 style="margin-top:0;">Live Telemetry</h3>
      <div class="data-row"><span>Target X: <span id="tx">0.000</span></span><span>Global X: <span id="gx" style="color:#00ff88">0.000</span></span></div>
      <div class="data-row"><span>Target Y: <span id="ty">0.000</span></span><span>Global Y: <span id="gy" style="color:#00ff88">0.000</span></span></div>
    </div>
  </div>

  <div class="container">
    <div class="card">
      <h3>X-Axis (Strafe)</h3>
      <p>Kp: <input type="number" step="0.0001" id="xkp" value="100.0000"><button onclick="send('XKP', 'xkp')">Set</button></p>
      <p>Ki: <input type="number" step="0.0001" id="xki" value="0.0000"><button onclick="send('XKI', 'xki')">Set</button></p>
      <p>Kd: <input type="number" step="0.0001" id="xkd" value="0.0000"><button onclick="send('XKD', 'xkd')">Set</button></p>
      <hr>
      <p>Target X: <input type="number" step="0.0001" id="tgtx" value="0.0000"><button onclick="send('TX', 'tgtx')">Go</button></p>
    </div>

    <div class="card">
      <h3>Y-Axis (Drive)</h3>
      <p>Kp: <input type="number" step="0.0001" id="ykp" value="100.0000"><button onclick="send('YKP', 'ykp')">Set</button></p>
      <p>Ki: <input type="number" step="0.0001" id="yki" value="0.0000"><button onclick="send('YKI', 'yki')">Set</button></p>
      <p>Kd: <input type="number" step="0.0001" id="ykd" value="0.0000"><button onclick="send('YKD', 'ykd')">Set</button></p>
      <hr>
      <p>Target Y: <input type="number" step="0.0001" id="tgty" value="0.0000"><button onclick="send('TY', 'tgty')">Go</button></p>
    </div>
  </div>

  <button class="btn-reset" onclick="fetch('/reset')">EMERGENCY RESET</button>

  <script>
    function send(cmd, id) {
      let val = document.getElementById(id).value;
      fetch(`/set?cmd=${cmd}&val=${val}`);
    }
    setInterval(() => {
      fetch('/telemetry').then(r => r.json()).then(data => {
        document.getElementById('gx').innerText = data.gx.toFixed(3);
        document.getElementById('gy').innerText = data.gy.toFixed(3);
        document.getElementById('tx').innerText = data.tx.toFixed(3);
        document.getElementById('ty').innerText = data.ty.toFixed(3);
      }).catch(e => console.log("Waiting..."));
    }, 100); 
  </script>
</body>
</html>
)HTML";


// ==========================================
// HARDWARE GLOBALS
// ==========================================
#define BNO_ADDR 0x28
Adafruit_BNO055 bno = Adafruit_BNO055(55, BNO_ADDR, &Wire);
const int BNO_SDA = 33;
const int BNO_SCL = 32;

// XY encoder setup
const int ENC_X_A = 34; const int ENC_X_B = 35;
const int ENC_Y_A = 36; const int ENC_Y_B = 39; 

const float WHEEL_DIA_M = 0.0564; 
const float TPR = 2000.0;
const float M_PER_TICK = (M_PI * WHEEL_DIA_M) / TPR;
const float TRACK_RAD_X = 0.1205; 
const float TRACK_RAD_Y = 0.1200; 

// Motor pins
const int DIR_FL = 5; const int PWM_FL = 16;
const int DIR_FR = 23; const int PWM_FR = 19;
const int DIR_BL = 12; const int PWM_BL = 4;
const int DIR_BR = 13; const int PWM_BR = 18;

const float MAX_PWM = 130.0;
const float DEADZONE_Head = 30;

// ==========================================
// KINEMATIC GLOBALS
// ==========================================
float targetHeading = 0.0;
float robotHeading = 0.0;
float headingOffset = 0.0;
float headingError = 0.0;
float headingKp = 1.50, headingKi = 0.0001, headingKd = 0.15;
float headingIntegral = 0.0, prevHeadingError = 0.0;
unsigned long prevHeadingTime = 0;

float globalX = 0.0, globalY = 0.0;
float prevHeadingRad = 0.0, headingRad = 0.0, delHeadingRad = 0.0;

float targetX = 0.0, targetY = 0.0;  
float Xkp = 100.0, Xki = 0.0, Xkd = 0.0; 
float Ykp = 100.0, Yki = 0.0, Ykd = 0.0; 

float XPosIntegral = 0.0, YPosIntegral = 0.0;
float prevErrorX = 0.0, prevErrorY = 0.0;
unsigned long prevPosTime = 0;

float forPWM = 0.0, strPWM = 0.0;

// ==========================================
// MOTOR STRUCT
// ==========================================
struct Motor{
  int dirPin, pwmPin;
  bool isInverted;

  Motor (int dir, int pwm, bool inverted){
    dirPin = dir; pwmPin = pwm; isInverted = inverted;
  }

  void begin(){
    pinMode(dirPin, OUTPUT); pinMode(pwmPin, OUTPUT); driveMotor(0);
  }

  void driveMotor(int pwm){
    if (pwm > MAX_PWM) pwm = MAX_PWM;
    if (pwm < -MAX_PWM) pwm = -MAX_PWM;
    
    // Applying Deadzone for motors so they don't stall at low PWM
    if (pwm > 0 && pwm < DEADZONE_Head) pwm = DEADZONE_Head;
    if (pwm < 0 && pwm > -DEADZONE_Head) pwm = -DEADZONE_Head;

    if (pwm >= 0){
      digitalWrite(dirPin, isInverted ? LOW : HIGH);
      analogWrite(pwmPin, pwm);
    } else {
      digitalWrite(dirPin, isInverted ? HIGH : LOW);
      analogWrite(pwmPin, abs(pwm));
    }
  }
};

Motor mFL(DIR_FL, PWM_FL, false);
Motor mFR(DIR_FR, PWM_FR, true);
Motor mBL(DIR_BL, PWM_BL, true);
Motor mBR(DIR_BR, PWM_BR, false);

// ==========================================
// UNIFIED RESET
// ==========================================
void resetSystem() {
  sensors_event_t event;
  bno.getEvent(&event);
  headingOffset = event.orientation.x;
  
  targetHeading = 0.0; robotHeading = 0.0;
  headingIntegral = 0.0; prevHeadingError = 0.0;
  
  globalX = 0.0; globalY = 0.0;
  targetX = 0.0; targetY = 0.0;
  headingRad = 0.0; prevHeadingRad = 0.0;
  
  XPosIntegral = 0.0; YPosIntegral = 0.0;
  prevErrorX = 0.0; prevErrorY = 0.0;
  
  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_1);
  
  forPWM = 0; strPWM = 0;
  Serial.println("SYSTEM ZEROED");
}

// ==========================================
// WIFI SERVER ENDPOINTS
// ==========================================
void setupWiFi() {
  WiFi.softAP("Robocon_Bot", "12345678");
  
  server.on("/", []() { server.send(200, "text/html", html_page); });

  server.on("/telemetry", []() {
    char json[100];
    sprintf(json, "{\"gx\":%.3f, \"gy\":%.3f, \"tx\":%.3f, \"ty\":%.3f}", globalX, globalY, targetX, targetY);
    server.send(200, "application/json", json);
  });

  server.on("/set", []() {
    if (server.hasArg("cmd") && server.hasArg("val")) {
      String cmd = server.arg("cmd");
      float val = server.arg("val").toFloat();
      
      if (cmd == "XKP") Xkp = val;
      else if (cmd == "XKI") Xki = val;
      else if (cmd == "XKD") Xkd = val;
      else if (cmd == "YKP") Ykp = val;
      else if (cmd == "YKI") Yki = val;
      else if (cmd == "YKD") Ykd = val;
      else if (cmd == "TX") targetX = val;
      else if (cmd == "TY") targetY = val;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/reset", []() {
    resetSystem(); 
    server.send(200, "text/plain", "RESET_OK");
  });

  server.begin();
  Serial.println("GUI Started: 192.168.4.1");
}

// ==========================================
// SENSORS & PID MATH
// ==========================================
void setupEncoder(pcnt_unit_t unit, int pinA, int pinB){
  pcnt_config_t pcnt_cfg = {};
  pcnt_cfg.pulse_gpio_num = pinA; pcnt_cfg.ctrl_gpio_num = pinB;
  pcnt_cfg.channel = PCNT_CHANNEL_0; pcnt_cfg.unit = unit;
  pcnt_cfg.pos_mode = PCNT_COUNT_INC; pcnt_cfg.neg_mode = PCNT_COUNT_DEC;
  pcnt_cfg.lctrl_mode = PCNT_MODE_REVERSE; pcnt_cfg.hctrl_mode = PCNT_MODE_KEEP;
  pcnt_cfg.counter_h_lim = 30000; pcnt_cfg.counter_l_lim = -30000;
  pcnt_unit_config(&pcnt_cfg);
  pcnt_counter_pause(unit); pcnt_counter_clear(unit); pcnt_counter_resume(unit);
}

void readBNO(){
  sensors_event_t event;
  bool success = bno.getEvent(&event);
  if(success){
    robotHeading = event.orientation.x - headingOffset;
    if (robotHeading > 180.0) robotHeading -= 360.0;
    if (robotHeading < -180.0) robotHeading += 360.0;
  }
}

float headingPID(){
  unsigned long currentHeadingTime = millis();
  float headingdt = (currentHeadingTime - prevHeadingTime) / 1000.0;
  static float rotPWM = 0.0;

  if (headingdt >= 0.02){
    headingError = targetHeading - robotHeading;
    if (headingError > 180.0) headingError -= 360.0;
    if (headingError < -180.0) headingError += 360.0;

    if (abs(headingError) < 1.5){
      headingError = 0; rotPWM = 0; headingIntegral = 0;
      prevHeadingError = 0; prevHeadingTime = currentHeadingTime;
      return 0;
    }

    headingIntegral += (headingError * headingdt);
    if (headingIntegral > 500) headingIntegral = 500;
    if (headingIntegral < -500) headingIntegral = -500;

    rotPWM = ((headingKp * headingError) + (headingKi * headingIntegral) + (headingKd * ((headingError - prevHeadingError) / headingdt)));
    prevHeadingError = headingError; prevHeadingTime = currentHeadingTime;
  }
  return rotPWM;
}

void updateGlobal(){
  headingRad = -robotHeading * (M_PI / 180.0); 
  delHeadingRad = headingRad - prevHeadingRad;

  if (delHeadingRad > M_PI) delHeadingRad -= 2.0 * M_PI;
  if (delHeadingRad < -M_PI) delHeadingRad += 2.0 * M_PI;

  int16_t rawX = 0, rawY = 0;
  pcnt_get_counter_value(PCNT_UNIT_0, &rawX);
  pcnt_get_counter_value(PCNT_UNIT_1, &rawY);
  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_1);

  float rawlocalX = (rawX * M_PER_TICK);
  float rawlocalY = (rawY * M_PER_TICK);

  float localX = rawlocalX - (TRACK_RAD_X * delHeadingRad);
  float localY = rawlocalY - (TRACK_RAD_Y * delHeadingRad);

  globalX += ((localX * cos(headingRad)) - (localY * sin(headingRad)));
  globalY += ((localX * sin(headingRad)) + (localY * cos(headingRad)));
  prevHeadingRad = headingRad;
}

void positionPID(){
  unsigned long currentPosTime = millis();
  float posdt = (currentPosTime - prevPosTime) / 1000.0;

  if (posdt >= 0.02){
    float errorX_global = targetX - globalX;
    float errorY_global = targetY - globalY;

    float dist = sqrt(errorX_global * errorX_global + errorY_global * errorY_global);
    if (dist <= 0.02){
      forPWM = 0.0; strPWM = 0.0;
      XPosIntegral = 0; YPosIntegral = 0;
      prevPosTime = currentPosTime;
      return;
    }

    float errorX_local = (errorX_global * cos(headingRad)) + (errorY_global * sin(headingRad));
    float errorY_local = -(errorX_global * sin(headingRad)) + (errorY_global * cos(headingRad));

    XPosIntegral += (errorX_local * posdt);
    YPosIntegral += (errorY_local * posdt);

    forPWM = ((Ykp * errorY_local) + (Yki * YPosIntegral) + (Ykd * ((errorY_local - prevErrorY) / posdt)));
    strPWM = ((Xkp * errorX_local) + (Xki * XPosIntegral) + (Xkd * ((errorX_local - prevErrorX) / posdt)));

    prevErrorX = errorX_local; prevErrorY = errorY_local;
    prevPosTime = currentPosTime;
  }
}

// ==========================================
// CORE LOCOMOTION ROUTINE
// ==========================================
void locomotion(){
  // 1. Read Sensors and Update Math
  readBNO();
  updateGlobal();
  positionPID();

  // 2. Base PWM from Autonomous PID
  float fwd = forPWM;
  float str = strPWM;

  float rot = headingPID();
  if(rot > MAX_PWM) rot = MAX_PWM;
  if(rot < -MAX_PWM) rot = -MAX_PWM;

  // 3. Mecanum Mixing
  float targetFL = fwd + str + rot;
  float targetFR = fwd - str - rot;
  float targetBL = fwd - str + rot;
  float targetBR = fwd + str - rot;

  // 4. Normalize if output exceeds max PWM
  float maxPWM = max(abs(targetFL), max(abs(targetFR), max(abs(targetBL), abs(targetBR))));
  if (maxPWM > MAX_PWM){
    targetFL = (targetFL / maxPWM) * MAX_PWM;
    targetFR = (targetFR / maxPWM) * MAX_PWM;
    targetBL = (targetBL / maxPWM) * MAX_PWM;
    targetBR = (targetBR / maxPWM) * MAX_PWM;
  }

  // 5. Send to Hardware
  mFL.driveMotor((int)targetFL);
  mFR.driveMotor((int)targetFR);
  mBL.driveMotor((int)targetBL);
  mBR.driveMotor((int)targetBR);
}


// ==========================================
// ARDUINO SETUP & LOOP
// ==========================================
void setup() {
  Serial.begin(115200);

  setupWiFi(); // Starts the Hotspot and Web Server

  Wire.begin(BNO_SDA, BNO_SCL, 400000);
  Wire.setTimeout(5); // Protection against I2C hanging
  
  if(!bno.begin()){ 
    Serial.println("No BNO found.");
    //while (1);
  }
  bno.setExtCrystalUse(true);

  setupEncoder(PCNT_UNIT_0, ENC_X_A, ENC_X_B);
  setupEncoder(PCNT_UNIT_1, ENC_Y_A, ENC_Y_B);

  mFL.begin(); mFR.begin(); mBL.begin(); mBR.begin();

  Serial.println("System Ready. Waiting for Web GUI Commands...");
}

unsigned long lastLocoTime = 0;

void loop() {
  // 1. Process incoming web requests (Non-blocking)
  server.handleClient();
  
  // 2. Run Math and Motors exactly every 20ms
  if (millis() - lastLocoTime >= 20) {
    locomotion();
    lastLocoTime = millis();
  }
}