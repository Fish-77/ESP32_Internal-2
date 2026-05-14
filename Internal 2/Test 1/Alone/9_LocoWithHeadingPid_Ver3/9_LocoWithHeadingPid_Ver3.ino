#include <Bluepad32.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

ControllerPtr myController = nullptr;

// I2C bus with BNO055 : Wire
#define BNO_ADDR 0x28
Adafruit_BNO055 bno = Adafruit_BNO055(55, BNO_ADDR, &Wire);
const int BNO_SDA = 33;
const int BNO_SCL = 32;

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
const float DEADZONE = 55.0; 
const float DEADZONE_Head = 30;
const float DEADZONE_RX = 130;

bool wasTranslating = false;
unsigned long lastOptionTime = 0;
unsigned long lastButtonTime = 0;
unsigned long lastRXTime = 0;

//motor struct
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

    if (pwm > 0 && pwm < DEADZONE_Head) pwm = DEADZONE_Head;
    if (pwm < 0 && pwm > -DEADZONE_Head) pwm = -DEADZONE_Head;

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

    //can comment
    if (millis() - lastButtonTime >= 500){
      if(ctl->b()) {targetHeading = 0; lastButtonTime = millis(); }
      if(ctl->y()) {targetHeading = 90; lastButtonTime = millis(); }
      if(ctl->x()) {targetHeading = 180; lastButtonTime = millis(); }
      if(ctl->a()) {targetHeading = -90; lastButtonTime = millis(); }
    }

    if (abs(LY) < DEADZONE) LY = 0;
    if (abs(LX) < DEADZONE) LX = 0;


    readBNO();

    float fwd = (LY / 512.0) * MAX_PWM;
    float str = (LX / 512.0) * MAX_PWM;
    
    // Anti-Windup Edge Detector
    bool isTranslating = (abs(LY) > 0 || abs(LX) > 0);
    if (!isTranslating && wasTranslating){
      headingIntegral = 0;
    }
    wasTranslating = isTranslating;

    if (millis() - lastRXTime >= 35){ //later cahnge to 20ms
      if (RX > DEADZONE_RX) targetHeading += 1.5; //later change to 0.85 and try
      if (RX < -DEADZONE_RX) targetHeading -= 1.5;

      if (targetHeading > 180.0) targetHeading -= 360.0;
      if (targetHeading < -180.0) targetHeading += 360.0;

      lastRXTime = millis();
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
      targetBL = (targetBL / maxPWM) * MAX_PWM;
      targetBR = (targetBR / maxPWM) * MAX_PWM;
    }

    mFL.driveMotor((int)targetFL);
    mFR.driveMotor((int)targetFR);
    mBL.driveMotor((int)targetBL);
    mBR.driveMotor((int)targetBR);

    //Serial.printf("LX: %.0f | rot: %.0f | Target: %.1f | Actual: %.1f\n", LX, rot, targetHeading, robotHeading);
  }
  else{
    mFL.driveMotor(0);
    mFR.driveMotor(0);
    mBL.driveMotor(0);
    mBR.driveMotor(0); 
  }
}

void onConnectedController(ControllerPtr ctl){
  myController = ctl;
  ctl->setColorLED(255, 50, 255);
  Serial.println("Controller connected!");
}

void onDisconnectedController(ControllerPtr ctl){
  myController = nullptr;
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(BNO_SDA, BNO_SCL, 400000);
  if(!bno.begin()){ 
    Serial.println("No BNO found.");
    //while (1);
  }
  bno.setExtCrystalUse(true);

  mFL.begin();
  mFR.begin();
  mBL.begin();
  mBR.begin();

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.forgetBluetoothKeys();

  Serial.println("BNO connected. Connect controller now.");
}

void loop() {
  BP32.update();
  locomotion(myController);
  delay(10);
}
