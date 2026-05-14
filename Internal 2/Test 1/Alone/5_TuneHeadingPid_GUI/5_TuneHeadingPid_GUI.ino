#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <WiFi.h>
#include <WebServer.h>

// MOTOR PINS
const int DIR_FL = 4; const int PWM_FL = 16;
const int DIR_FR = 14; const int PWM_FR = 27; 
const int DIR_BL = 12; const int PWM_BL = 13;
const int DIR_BR = 5; const int PWM_BR = 17;

const float MAX_PWM = 130.0;
const float DEADZONE = 40;

// BNO object
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire);
const int BNO_SDA = 21;
const int BNO_SCL = 22;

// HEADING PID VARIABLES
float targetHeading = 0.0;
float robotHeading = 0.0;
float headingOffset = 0.0;

float headingError = 0.0;
float headingkp = 1.50;
float headingki = 0.0001;
float headingkd = 0.11;

float headingIntegral = 0.0;
float prevHeadingError = 0.0;
unsigned long prevHeadingTime = 0;

unsigned long lastButtonPress = 0;
unsigned long lastPrintTime = 0;
float lastPIDOutput = 0.0; 

// GUI Display Variables 
float P_term = 1.50;
float I_term = 0.0001;
float D_term = 0.11;

// NEW: Variables to store motor PWM for the GUI
float pwm_FL = 0.0;
float pwm_FR = 0.0;
float pwm_BL = 0.0;
float pwm_BR = 0.0;

// ==========================================
// WEB SERVER HTML & GUI
// ==========================================
WebServer server(80);

const char tuning_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: Arial; text-align: center; background-color: #222; color: white; margin: 0; padding: 10px;}
    .card { background: #333; padding: 15px; margin: 10px auto; border-radius: 10px; max-width: 480px; }
    button { font-size: 18px; padding: 8px 12px; margin: 3px; border-radius: 5px; cursor: pointer; font-weight: bold;}
    .stop-btn { background-color: #ff3333; color: white; width: 80%; padding: 15px; font-size: 24px;}
    .val { font-size: 20px; display: inline-block; width: 90px; }
    input[type=number] { font-size: 16px; width: 80px; padding: 5px; }
    .data-text { font-size: 22px; color: #00ffcc; font-weight: bold; }
    .error-text { font-size: 22px; color: #ff3366; font-weight: bold; }
    .term-text { font-size: 18px; color: #ffaa00; font-weight: bold; }
    .pwm-text { font-size: 18px; color: #e6e6fa; font-weight: bold; display: inline-block; width: 60px;}
    .tune-row { display: flex; align-items: center; justify-content: center; margin-bottom: 8px; }
  </style>
</head>
<body>
  <h2>Heading PID Tuner</h2>
  
  <div class="card">
    <p>Target: <span id="targetVal" class="data-text">0.0</span>&deg; | Actual: <span id="actualVal" class="data-text">0.0</span>&deg;</p>
    <p>Error: <span id="errorVal" class="error-text">0.0</span>&deg;</p>
    <hr>
    <p>P: <span id="pVal" class="term-text">0.0</span> | I: <span id="iVal" class="term-text">0.0</span> | D: <span id="dVal" class="term-text">0.0</span></p>
    <hr>
    <p style="margin: 5px 0; color: #888;">Motor PWM Outputs</p>
    <p style="margin: 5px 0;">FL: <span id="pwmFL" class="pwm-text">0</span> | FR: <span id="pwmFR" class="pwm-text">0</span></p>
    <p style="margin: 5px 0;">BL: <span id="pwmBL" class="pwm-text">0</span> | BR: <span id="pwmBR" class="pwm-text">0</span></p>
    <hr>
    <input type="number" id="newTarget" placeholder="Ex: 90">
    <button onclick="setTarget()">Send Heading</button>
    <br><br>
    <button class="stop-btn" onclick="tune('stop', 1)">STOP / RESET</button>
  </div>

  <div class="card">
    <div class="tune-row">
      Kp: <button onclick="tune('Kp',-0.1)">-</button><span id="kpVal" class="val">0.00</span><button onclick="tune('Kp',0.1)">+</button>
      <input type="number" id="setKpVal" placeholder="Value">
      <button onclick="setDirect('setKp', 'setKpVal')">Set</button>
    </div>
    <div class="tune-row">
      Ki: <button onclick="tune('Ki',-0.001)">-</button><span id="kiVal" class="val">0.0000</span><button onclick="tune('Ki',0.001)">+</button>
      <input type="number" id="setKiVal" placeholder="Value">
      <button onclick="setDirect('setKi', 'setKiVal')">Set</button>
    </div>
    <div class="tune-row">
      Kd: <button onclick="tune('Kd',-0.1)">-</button><span id="kdVal" class="val">0.0000</span><button onclick="tune('Kd',0.1)">+</button>
      <input type="number" id="setKdVal" placeholder="Value">
      <button onclick="setDirect('setKd', 'setKdVal')">Set</button>
    </div>
  </div>

  <script>
    function tune(param, change) { fetch(`/tune?${param}=${change}`); }
    
    function setDirect(param, elemId) {
      let val = document.getElementById(elemId).value;
      if(val !== "") {
        fetch(`/tune?${param}=${val}`);
        document.getElementById(elemId).value = ""; 
      }
    }

    function setTarget() { 
      let t = document.getElementById('newTarget').value; 
      fetch(`/tune?target=${t}`); 
    }

    setInterval(() => {
      fetch('/data').then(res => res.json()).then(data => {
        document.getElementById('targetVal').innerText = data.target.toFixed(1);
        document.getElementById('actualVal').innerText = data.actual.toFixed(1);
        document.getElementById('errorVal').innerText = data.error.toFixed(1);
        
        document.getElementById('pVal').innerText = data.p.toFixed(2);
        document.getElementById('iVal').innerText = data.i.toFixed(2);
        document.getElementById('dVal').innerText = data.d.toFixed(2);
        
        // Update the PWM display
        document.getElementById('pwmFL').innerText = data.pwmFL.toFixed(0);
        document.getElementById('pwmFR').innerText = data.pwmFR.toFixed(0);
        document.getElementById('pwmBL').innerText = data.pwmBL.toFixed(0);
        document.getElementById('pwmBR').innerText = data.pwmBR.toFixed(0);

        document.getElementById('kpVal').innerText = data.kp.toFixed(2);
        document.getElementById('kiVal').innerText = data.ki.toFixed(4);
        document.getElementById('kdVal').innerText = data.kd.toFixed(4);
      });
    }, 150); 
  </script>
</body>
</html>
)rawliteral";

void handleRoot() { server.send(200, "text/html", tuning_html); }

void handleData() {
  String json = "{";
  json += "\"target\":" + String(targetHeading) + ",";
  json += "\"actual\":" + String(robotHeading) + ",";
  json += "\"error\":" + String(headingError) + ","; 
  json += "\"p\":" + String(P_term) + ",";
  json += "\"i\":" + String(I_term) + ",";
  json += "\"d\":" + String(D_term) + ",";
  json += "\"kp\":" + String(headingkp, 2) + ",";
  json += "\"ki\":" + String(headingki, 4) + ",";
  json += "\"kd\":" + String(headingkd, 4) + ","; // Added comma here
  json += "\"pwmFL\":" + String(pwm_FL, 0) + ","; // Added PWM data
  json += "\"pwmFR\":" + String(pwm_FR, 0) + ",";
  json += "\"pwmBL\":" + String(pwm_BL, 0) + ",";
  json += "\"pwmBR\":" + String(pwm_BR, 0);       // No comma on the last item
  json += "}";
  server.send(200, "application/json", json);
}

void handleTune() {
  if (server.hasArg("Kp")) headingkp += server.arg("Kp").toFloat();
  if (server.hasArg("Ki")) headingki += server.arg("Ki").toFloat();
  if (server.hasArg("Kd")) headingkd += server.arg("Kd").toFloat();

  if (server.hasArg("setKp")) headingkp = server.arg("setKp").toFloat();
  if (server.hasArg("setKi")) headingki = server.arg("setKi").toFloat();
  if (server.hasArg("setKd")) headingkd = server.arg("setKd").toFloat();

  if (server.hasArg("target")) {
    targetHeading = server.arg("target").toFloat();
    if (targetHeading > 180.0) targetHeading -= 360.0;
    if (targetHeading < -180.0) targetHeading += 360.0;
  }
  
  if (server.hasArg("stop")) {
    targetHeading = 0.0;
    headingIntegral = 0.0;
    sensors_event_t event;
    bno.getEvent(&event);
    headingOffset = event.orientation.x;
  }

  if (headingkp < 0) headingkp = 0;
  if (headingki < 0) headingki = 0;
  if (headingkd < 0) headingkd = 0;

  server.send(200, "text/plain", "OK");
}

struct Motor {
  int dirPin, pwmPin;
  bool isInverted;

  Motor(int dir, int pwm, bool inverted){
    dirPin = dir;
    pwmPin = pwm;
    isInverted = inverted;
  }

  void begin(){
    pinMode(dirPin, OUTPUT); pinMode(pwmPin, OUTPUT);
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
  if (robotHeading <-180.0) robotHeading += 360.0;
}

float headingPID(){
  unsigned long currentHeadingTime = millis();
  float headingdt = (currentHeadingTime - prevHeadingTime) / 1000.0;

  if (headingdt >= 0.02){
    readBNO();
    headingError = targetHeading - robotHeading;

    if (headingError > 180.0) headingError -= 360.0;
    if (headingError < -180.0) headingError += 360.0;

    if (abs(headingError) < 1.5){
      headingError = 0;
      headingIntegral = 0.0; 
      lastPIDOutput = 0.0;
      P_term = 0; I_term = 0; D_term = 0; // Reset GUI variables
      prevHeadingTime = currentHeadingTime;
      return 0.0;
    }

    headingIntegral += (headingError * headingdt);
    if (headingIntegral > 500) headingIntegral = 500; 
    if (headingIntegral < -500) headingIntegral = -500;
    
    // Calculate terms so the GUI can read them
    P_term = headingkp * headingError;
    I_term = headingki * headingIntegral;
    D_term = headingkd * ((headingError - prevHeadingError) / headingdt);

    prevHeadingError = headingError;
    prevHeadingTime = currentHeadingTime;

    lastPIDOutput = P_term + I_term + D_term;
    return lastPIDOutput;
  }
  
  return lastPIDOutput; 
}

void rotation(){
  float rot = headingPID();
  
  float targetFL = + rot;
  float targetFR = - rot;
  float targetBL = + rot;
  float targetBR = - rot;

  float maxTargetpwm = max(abs(targetFL), max(abs(targetFR), max(abs(targetBL),abs(targetBR))));
  if (maxTargetpwm > MAX_PWM){
    targetFL = (targetFL / maxTargetpwm) * MAX_PWM;
    targetFR = (targetFR / maxTargetpwm) * MAX_PWM;
    targetBL = (targetBL / maxTargetpwm) * MAX_PWM;
    targetBR = (targetBR / maxTargetpwm) * MAX_PWM;
  }

  mFL.driveMotor(targetFL);
  mFR.driveMotor(targetFR);
  mBL.driveMotor(targetBL);
  mBR.driveMotor(targetBR);

  // Update global variables for the Web GUI
  pwm_FL = targetFL;
  pwm_FR = targetFR;
  pwm_BL = targetBL;
  pwm_BR = targetBR;

  // You can still keep the Serial prints if you want!
  Serial.print("FL: "); Serial.print(targetFL); 
  Serial.print(" FR: "); Serial.print(targetFR);
  Serial.print(" BL: "); Serial.print(targetBL);
  Serial.print(" BR: "); Serial.println(targetBR); 
}

void setup() {
  Serial.begin(115200);

  // --- Wi-Fi Setup ---
  WiFi.mode(WIFI_AP);
  WiFi.softAP("Robocon_Heading", "12345678"); // Password must be at least 8 chars
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/tune", handleTune);
  server.begin();

  Wire.begin(BNO_SDA, BNO_SCL, 400000);
  if(!bno.begin()){
    Serial.println("BNO not found!");
    while(1);
  }
  bno.setExtCrystalUse(true);

  mFL.begin();
  mFR.begin();
  mBL.begin();
  mBR.begin();

  Serial.println("System Ready. Connect to 'Robocon_Heading' Wi-Fi to tune.");
}

void loop() {
  server.handleClient(); // Keep the Wi-Fi GUI alive
  rotation();
  delay(10);
}