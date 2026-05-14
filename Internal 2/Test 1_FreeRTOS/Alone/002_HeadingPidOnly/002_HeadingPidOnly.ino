#include <Bluepad32.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

ControllerPtr myController = nullptr;
bool controllerConnected = false;

// I2C bus with BNO055 : Wire
#define BNO_ADDR 0x28
Adafruit_BNO055 bno = Adafruit_BNO055(55, BNO_ADDR, &Wire);
const int BNO_SDA = 33;
const int BNO_SCL = 32;

//motor pins (will change)
const int DIR_FL = 5; const int PWM_FL = 16;
const int DIR_FR = 23; const int PWM_FR = 19;
const int DIR_BL = 12; const int PWM_BL = 4;
const int DIR_BR = 13; const int PWM_BR = 18;

const float MAX_PWM = 130.0;
const float DEADZONE = 55.0;
const float DEADZONE_Head = 30.0;

unsigned long lastOptionTime = 0;
unsigned long lastButtonTime = 0;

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

SemaphoreHandle_t dataMutex;

//share variables
bool share_requestReset = false;
float share_heading = -999.0;

//motor struct
struct Motor{
  int dirPin, pwmPin;
  bool isInverted;

  Motor(int dir, int pwm, bool inverted){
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

Motor mFL(DIR_FL, PWM_FL, false); // to be confirm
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

void onConnectedController(ControllerPtr ctl){
  myController = ctl;
  ctl->setColorLED(204, 200, 255);
  Serial.println("Controller connected!");
}

void onDisconnectedController(ControllerPtr ctl){
  myController = nullptr;
  controllerConnected = false;
}


// ===============================================================================
//          Core 0: Bluepad task
// -------------------------------------------------------------------------------

void BluepadTask(void *para){
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xBluepadFreq = pdMS_TO_TICKS(10);

  while(1){
    BP32.update();

    if (myController && myController->isConnected()){
      if(xSemaphoreTake(dataMutex, pdMS_TO_TICKS(2)) == pdTRUE){

        controllerConnected = (myController && myController->isConnected());

        if (millis() - lastButtonTime >= 500){
          if(myController->b()) {share_heading = 0; lastButtonTime = millis();}        //circle
          else if(myController->y()) {share_heading = 90; lastButtonTime = millis();}  //triangle
          else if(myController->x()) {share_heading = 180; lastButtonTime = millis();} //square
          else if(myController->a()) {share_heading = -90; lastButtonTime = millis();} //cross
        }

        if (millis() - lastOptionTime >= 500){
          if (myController->miscButtons() & 0x04){
            share_requestReset = true;
            lastOptionTime = millis();
          }
        }
        

        xSemaphoreGive(dataMutex);
      }
    }

    vTaskDelayUntil(&xLastWakeTime, xBluepadFreq);
  }

}

// ===============================================================================


// ===============================================================================
//          Core 1: Locomotion task
// -------------------------------------------------------------------------------
void LocomotionTask(void *para){
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xLocoFreq = pdMS_TO_TICKS(20);

  while(1){
    bool requestReset = false;
    float heading = -999.0;

    if(xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE){

      requestReset = share_requestReset;
      share_requestReset = false;

      heading = share_heading;

      xSemaphoreGive(dataMutex);
    }

    if (requestReset){
      sensors_event_t event;
        bno.getEvent(&event);
        headingOffset = event.orientation.x;
        targetHeading = 0;
        headingIntegral = 0;
    }

    if (abs(heading) < 200) targetHeading = heading;

    if (targetHeading > 180.0) targetHeading -= 360.0;
    if (targetHeading < -180.0) targetHeading += 360.0;

    readBNO();

    float rot = headingPID();
    if(rot > MAX_PWM) rot = MAX_PWM;
    if(rot < -MAX_PWM) rot = -MAX_PWM;

    float targetFL = + rot;
    float targetFR = - rot;
    float targetBL = + rot;
    float targetBR = - rot;

    float maxPWM = max(abs(targetFL), max(abs(targetFR), max(abs(targetBL), abs(targetBR))));
    if (maxPWM > MAX_PWM){
      targetFL = (targetFL / maxPWM) * MAX_PWM;
      targetFR = (targetFR / maxPWM) * MAX_PWM;
      targetBL = (targetBL / maxPWM) * MAX_PWM;
      targetBR = (targetBR / maxPWM) * MAX_PWM;
    }

    if (controllerConnected){
      mFL.driveMotor((int)targetFL);
      mFR.driveMotor((int)targetFR);
      mBL.driveMotor((int)targetBL);
      mBR.driveMotor((int)targetBR);
    }else{
      mFL.driveMotor(0);
      mFR.driveMotor(0);
      mBL.driveMotor(0);
      mBR.driveMotor(0);
    }

    //Serial.printf("LX: %.0f | rot: %.0f | Target: %.1f | Actual: %.1f\n", LX, rot, targetHeading, robotHeading);
    
    vTaskDelayUntil(&xLastWakeTime, xLocoFreq);
  }
}

// ===============================================================================



void setup() {
  Serial.begin(115200);

  dataMutex = xSemaphoreCreateMutex();

  Wire.begin(BNO_SDA, BNO_SCL, 400000);
  if (!bno.begin()){
    Serial.println("No BNO found.");
    //while(1);
  }
  bno.setExtCrystalUse(true);

  mFL.begin();
  mFR.begin();
  mBL.begin();
  mBR.begin();

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.forgetBluetoothKeys();

  xTaskCreatePinnedToCore(BluepadTask, "BluepadTask", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(LocomotionTask, "LocoTask", 8192, NULL, 3, NULL, 1);

  Serial.println("Loco ready.");

}

void loop() { vTaskDelete(NULL); }
