
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

//motor pins
const int DIR_FL = 4; const int PWM_FL = 16;// const int ENC_A_FL = 15; const int ENC_B_FL = 16;
const int DIR_FR = 27; const int PWM_FR = 14;// const int ENC_A_FR = 22; const int ENC_B_FR = 23;
const int DIR_BL = 12; const int PWM_BL = 13;// const int  ENC_A_BL = 13; const int ENC_B_BL = 27;
const int DIR_BR = 5; const int PWM_BR = 17;// const int  ENC_A_BR= 17; const int ENC_B_BR = 18;

const float MAX_PWM = 130.0;
const float DEADZONE = 55;

//bno object
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire);
const int BNO_SDA = 21;
const int BNO_SCL = 22;

//heading pid variables
float targetHeading = 0.0;
float robotHeading = 0.0;
float headingOffset = 0.0;

float headingError = 0.0;
float headingkp = 1.0;
float headingki = 0.0;
float headingkd = 0.0;

float headingIntegral = 0.0;
float prevHeadingError = 0.0;
unsigned long prevHeadingTime = 0;

unsigned long lastButtonPress = 0;
unsigned long lastPrintTime = 0;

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

  static float rotPWM = 0.0;

  if (headingdt >= 0.02){
    readBNO();
    headingError = targetHeading - robotHeading;

    if (headingError > 180.0) headingError -= 360.0;
    if (headingError < -180.0) headingError += 360.0;

    if (abs(headingError) < 1.0){
      headingError = 0;
      headingIntegral = 0.0;
      prevHeadingTime = currentHeadingTime;
      return 0.0;
    }

    headingIntegral += (headingError * headingdt);
    if (headingIntegral > 500) headingIntegral = 500;
    if (headingIntegral < -500) headingIntegral = -500;
    
    prevHeadingError = headingError;
    prevHeadingTime = currentHeadingTime;

    rotPWM = ((headingkp * headingError) + (headingki * headingIntegral) + (headingkd * (headingError - prevHeadingError) / headingdt));
    return rotPWM;
  }
  return rotPWM;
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
}

void setup() {
  Serial.begin(115200);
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

  Serial.println("GOGO.");
}

void loop() {
  rotation();
  delay(10);
  
}
