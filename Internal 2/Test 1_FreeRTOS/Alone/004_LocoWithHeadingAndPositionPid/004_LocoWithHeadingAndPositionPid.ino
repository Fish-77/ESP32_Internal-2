#include <Bluepad32.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <math.h>
#include <driver/pcnt.h>

ControllerPtr myController = nullptr;
bool controllerConnected = false;

// I2C bus with BNO055 : Wire
#define BNO_ADDR 0x28
Adafruit_BNO055 bno = Adafruit_BNO055(55, BNO_ADDR, &Wire);
const int BNO_SDA = 33;
const int BNO_SCL = 32;

//heading pid var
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

//XY encoder setup
const int ENC_X_A = 34; const int ENC_X_B = 35;
const int ENC_Y_A = 36; const int ENC_Y_B = 39; 

const float WHEEL_DIA_M = 0.0564; 
const float TPR = 2000.0;
const float M_PER_TICK = (M_PI * WHEEL_DIA_M) / TPR;

const float TRACK_RAD_X = 0.1205; //jus tassume, need to change after this
const float TRACK_RAD_Y = 0.1200; 

float globalX = 0.0;
float globalY = 0.0;
float prevHeadingRad = 0.0;
float headingRad = 0.0;
float delHeadingRad = 0.0;

//position pid setup
float forPWM = 0.0, strPWM = 0.0;

float targetX = 0.0, targetY = 0.0;  //global coordinate
float Xkp = 1.0, Xki = 0.0, Xkd = 0.0; //need to tune
float Ykp = 1.0, Yki = 0.0, Ykd = 0.0;  //need to tune

float XPosIntegral = 0.0;
float YPosIntegral = 0.0;
float prevErrorX = 0.0;
float prevErrorY = 0.0;
unsigned long prevPosTime = 0;

//motor pins (will change)
const int DIR_FL = 5; const int PWM_FL = 16;
const int DIR_FR = 23; const int PWM_FR = 19;
const int DIR_BL = 12; const int PWM_BL = 4;
const int DIR_BR = 13; const int PWM_BR = 18;

const float MAX_PWM = 130.0;
const float DEADZONE = 55.0;
const float DEADZONE_Head = 30.0;
const float DEADZONE_RX = 130;

bool wasTranslating = false;
unsigned long lastOptionTime = 0;

SemaphoreHandle_t dataMutex;

//share variables
float share_LY = 0.0;
float share_LX = 0.0;
float share_RX = 0.0;
bool share_requestReset = false;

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

//setup xy encoder
void setupEncoder(pcnt_unit_t unit, int pinA, int pinB){
  pcnt_config_t pcnt_cfg = {};

  pcnt_cfg.pulse_gpio_num = pinA;
  pcnt_cfg.ctrl_gpio_num = pinB;
  pcnt_cfg.channel = PCNT_CHANNEL_0;
  pcnt_cfg.unit = unit;

  pcnt_cfg.pos_mode = PCNT_COUNT_INC;
  pcnt_cfg.neg_mode = PCNT_COUNT_DEC;
  pcnt_cfg.lctrl_mode = PCNT_MODE_REVERSE; //alert that the value must increases with positive axis
  pcnt_cfg.hctrl_mode = PCNT_MODE_KEEP;

  pcnt_cfg.counter_h_lim = 30000;
  pcnt_cfg.counter_l_lim = -30000;

  pcnt_unit_config(&pcnt_cfg);

  // to remove noise
  //pcnt_filter_enable(unit);
  //pcnt_filter_value_set(unit, 10);

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

//get global coordinate of robot
void updateGlobal(){
  headingRad = - robotHeading * (M_PI / 180.0); // since the formula use ccw as positive angle by default but bno is cw positive by default
  delHeadingRad = headingRad - prevHeadingRad;

  if (delHeadingRad > M_PI) delHeadingRad -= 2.0 * M_PI;
  if (delHeadingRad < -M_PI) delHeadingRad += 2.0 * M_PI;

  int16_t rawX = 0;
  int16_t rawY = 0;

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


//position pid here
void positionPID(){
  unsigned long currentPosTime = millis();
  float posdt = (currentPosTime - prevPosTime) / 1000.0;

  if (posdt >= 0.02){
    float errorX_global = targetX - globalX;
    float errorY_global = targetY - globalY;

    float dist = sqrt(errorX_global * errorX_global + errorY_global * errorY_global);

    if (dist <= 0.02){
      forPWM = 0.0;
      strPWM = 0.0;

      XPosIntegral = 0;
      YPosIntegral = 0;
      prevPosTime = currentPosTime;
      return;
    }

    float errorX_local = (errorX_global * cos(headingRad)) + (errorY_global * sin(headingRad));
    float errorY_local = -(errorX_global * sin(headingRad)) + (errorY_global * cos(headingRad));

    //if no i term then delete
    XPosIntegral += (errorX_local * posdt);
    YPosIntegral += (errorY_local * posdt);

    forPWM = ((Ykp * errorY_local) + (Yki * YPosIntegral) + (Ykd * ((errorY_local - prevErrorY) / posdt)));
    strPWM = ((Xkp * errorX_local) + (Xki * XPosIntegral) + (Xkd * ((errorX_local - prevErrorX) / posdt)));

    prevErrorX = errorX_local;
    prevErrorY = errorY_local;
    prevPosTime = currentPosTime;

    // if (forPWM > MAX_PWM) forPWM = MAX_PWM;
    // if (forPWM < -MAX_PWM) forPWM = -MAX_PWM; same as contrain function
    forPWM = constrain(forPWM, -MAX_PWM, MAX_PWM);
    strPWM = constrain(strPWM, -MAX_PWM, MAX_PWM);
  }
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

        share_LY = -myController->axisY();
        share_LX = myController->axisX();
        share_RX = myController->axisRX();
        controllerConnected = (myController && myController->isConnected());

        if (myController->miscButtons() & 0x04){
          share_requestReset = true;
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
    
    if (controllerConnected){

      float LY = 0, LX = 0, RX = 0;
      bool requestReset = false;

      if(xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE){
        LY = share_LY;
        LX = share_LX;
        RX = share_RX;

        requestReset = share_requestReset;
        share_requestReset = false;

        xSemaphoreGive(dataMutex);
      }

      if (millis() - lastOptionTime >= 500){
        if (requestReset){
          sensors_event_t event;
          bno.getEvent(&event);
          headingOffset = event.orientation.x;
          targetHeading = 0;
          headingIntegral = 0;

          LY = 0; LX = 0; RX = 0;

          globalX = 0.0;
          globalY = 0.0;
          
          targetX = 0.0;
          targetY = 0.0;

          XPosIntegral = 0.0;
          YPosIntegral = 0.0;

          headingIntegral = 0.0;
          prevErrorX = 0.0;
          prevErrorY = 0.0;
          prevHeadingError = 0.0;
          prevHeadingRad = 0.0;
          
          pcnt_counter_clear(PCNT_UNIT_0);
          pcnt_counter_clear(PCNT_UNIT_1);

          lastOptionTime = millis();
        }
      }
      

      readBNO();
      updateGlobal();
      positionPID();

      if (abs(LY) < DEADZONE) LY = 0;
      if (abs(LX) < DEADZONE) LX = 0;

      bool isTranslating = (abs(LY) > 0 || abs(LX) > 0);
      if (!isTranslating && wasTranslating){
        headingIntegral = 0;
      }
      wasTranslating = isTranslating;

      if (RX > DEADZONE_RX) targetHeading += 0.85;
      if (RX < -DEADZONE_RX) targetHeading -= 0.85;

      if (targetHeading > 180.0) targetHeading -= 360.0;
      if (targetHeading < -180.0) targetHeading += 360.0;

      float fwd = 0.0;
      float str = 0.0;

      if ((abs(LY) != 0) || (abs(LX) != 0)){

        fwd = (LY / 512.0) * MAX_PWM;
        str = (LX / 512.0) * MAX_PWM;

        targetX = globalX;
        targetY = globalY;

        XPosIntegral = 0;
        YPosIntegral = 0;
        prevErrorX = 0;
        prevErrorY = 0;

        prevPosTime = millis();

      }else{
        fwd = forPWM;
        str = strPWM;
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
  if(!bno.begin()){
    Serial.println("BNO not found!");
    //while(1);
  }
  bno.setExtCrystalUse(true);

  setupEncoder(PCNT_UNIT_0, ENC_X_A, ENC_X_B);
  setupEncoder(PCNT_UNIT_1, ENC_Y_A, ENC_Y_B);

  mFL.begin();
  mFR.begin();
  mBL.begin();
  mBR.begin();

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.forgetBluetoothKeys();

  xTaskCreatePinnedToCore(BluepadTask, "BluepadTask", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(LocomotionTask, "LocoTask", 8192, NULL, 3, NULL, 1);

  Serial.println("Locomotion ready.");
}

void loop() {
  vTaskDelete(NULL);
}