#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

//I2C bus 1 with master esp: Wire
#define LOCOMOTION_ADDR 0x10
const int MAS_SDA = 21;
const int MAS_SCL = 22;

//data struct received from master esp
struct __attribute__((packed)) LocomotionPacket {
  float x, y, rot;
  int bno;
};

//holds data from master
LocomotionPacket loco = {0, 0, 0, 0};
volatile unsigned long lastI2CTime = 0;

//I2C bus 2 with BNO055 : Wire1
#define BNO_ADDR 0x28
Adafruit_BNO055 bno = Adafruit_BNO055(55, BNO_ADDR, &Wire1);
const int BNO_SDA = 33;
const int BNO_SCL = 32;
 
// ----HEADING PID VARIABLES ---
float targetHeading = 0.0;
float robotHeading = 0.0;
float headingOffset = 0.0;

float headingError = 0.0;
float headingKp = 1.5; 
float headingKi = 0.0001;
float headingKd = 0.15;

float headingIntegral = 0.0;
float prevHeadingError = 0.0;
unsigned long prevHeadingTime = 0;

//motor pins
const int DIR_FL = 5; const int PWM_FL = 16;
const int DIR_FR = 23; const int PWM_FR = 19;
const int DIR_BL = 12; const int PWM_BL = 4;
const int DIR_BR = 13; const int PWM_BR = 18;

// const int BLED = 2;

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

  //called in setup func
  void begin(){
    pinMode(dirPin, OUTPUT);
    pinMode(pwmPin, OUTPUT);
    driveMotor(0);
  }

  //called in begin struct function and locomotion funct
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

//create motor objects
Motor mFL(DIR_FL, PWM_FL, false);
Motor mFR(DIR_FR, PWM_FR, true);
Motor mBL(DIR_BL, PWM_BL, true);
Motor mBR(DIR_BR, PWM_BR, false);

//called when recer=ived data from master
void whenReceive(int masterDataBytes){
  if (masterDataBytes == sizeof(LocomotionPacket)){
    //Wire.readBytes(destination, length)
    Wire.readBytes(((uint8_t*)&loco), sizeof(LocomotionPacket));
    lastI2CTime = millis();
  }
  else{
    while (Wire.available()) {Wire.read();}
  }
}

void readBNO(){
  sensors_event_t event;
  bno.getEvent(&event);

  robotHeading = event.orientation.x - headingOffset;
  if (robotHeading > 180.0) robotHeading -= 360.0;
  if (robotHeading < -180.0) robotHeading += 360.0;
}

//heading pid
float headingPID(){
  unsigned long currentHeadingTime = millis();
  float headingdt = (currentHeadingTime - prevHeadingTime) / 1000.0;
  
  static float rotPWM = 0.0;

  if (headingdt >= 0.02){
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

void locomotion(){
  
  if (millis() - lastI2CTime >= 500){
    mFL.driveMotor(0);
    mFR.driveMotor(0);
    mBL.driveMotor(0);
    mBR.driveMotor(0);
    // digitalWrite(BLED, HIGH);
    return;
  }
  // digitalWrite(BLED, LOW);

  noInterrupts();
  float LY = loco.y;
  float LX = loco.x;
  float RX = loco.rot;
  int bnoState = loco.bno;
  interrupts();

  //OPTION : reset Heading
  if (millis() - lastOptionTime >= 500){
    if(bnoState == 1){
      sensors_event_t event;
      bno.getEvent(&event);
      headingOffset = event.orientation.x;
      targetHeading = 0;
      headingIntegral = 0;
      lastOptionTime = millis();

      LY = 0;
      LX = 0;
      RX = 0;
    }
  }

  readBNO();
  
  if (abs(LY) < DEADZONE) LY = 0;
  if (abs(LX) < DEADZONE) LX = 0;

  float fwd = (LY / 512.0) * MAX_PWM;
  float str = (LX / 512.0) * MAX_PWM;
  
  // Anti-Windup Edge Detector
  bool isTranslating = (abs(LY) > 0 || abs(LX) > 0);
  if (!isTranslating && wasTranslating){
    headingIntegral = 0;
  }
  wasTranslating = isTranslating;

  if (millis() - lastRXTime >= 35){
    if (RX > DEADZONE_RX) targetHeading += 1.5;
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

  static unsigned long lastPrintTime = 0;
  if (millis() - lastPrintTime >= 50) {
    Serial.printf("LY: %5.0f | LX: %5.0f | RX: %5.0f | Option: %d\n", LY, LX, RX, bnoState);
    lastPrintTime = millis();
  }
}

void setup() {
  Serial.begin(115200);
  // pinMode(BLED, OUTPUT);
  // digitalWrite(BLED, LOW);

  if(!Wire.begin((uint8_t)LOCOMOTION_ADDR, MAS_SDA, MAS_SCL, 100000)){
    // digitalWrite(BLED, HIGH);
    Serial.println("Master is not connected!");
  }
  Wire.onReceive(whenReceive);

  Wire1.begin(BNO_SDA,BNO_SCL, 400000);
  if(!bno.begin()){
    Serial.println("NO BNO DETECTED!");
    //while (1);
  }
  bno.setExtCrystalUse(true);

  mFL.begin();
  mFR.begin();
  mBL.begin();
  mBR.begin();

  Serial.println("Locomotion ESP32 ready.");
}

void loop() {
  locomotion();
  delay(5);
}
