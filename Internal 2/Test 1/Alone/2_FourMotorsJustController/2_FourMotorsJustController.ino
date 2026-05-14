#include <Bluepad32.h>

//motor pins
const int DIR_FL = 5; const int PWM_FL = 16;
const int DIR_FR = 23; const int PWM_FR = 19;
const int DIR_BL = 12; const int PWM_BL = 4;
const int DIR_BR = 13; const int PWM_BR = 18;

const float MAX_PWM = 130;
const float DEADZONE = 40.0;

ControllerPtr myController = nullptr;

unsigned long lastOptiontime = millis();
int colourNum = 0; 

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

  void driveMotor(int pwmSpeed){
    if (pwmSpeed > MAX_PWM) pwmSpeed = MAX_PWM;
    if (pwmSpeed < -MAX_PWM) pwmSpeed = -MAX_PWM;

    if (pwmSpeed >= 0){
      digitalWrite(dirPin, isInverted ? LOW : HIGH);
      analogWrite(pwmPin, pwmSpeed);
    }
    else{
      digitalWrite(dirPin, isInverted ? HIGH : LOW);
      analogWrite(pwmPin, abs(pwmSpeed));
    }
  }
};

//create motor objects
Motor mFL(DIR_FL, PWM_FL, false);
Motor mFR(DIR_FR, PWM_FR, true);
Motor mBL(DIR_BL, PWM_BL, true);
Motor mBR(DIR_BR, PWM_BR, false);

void onConnectedController(ControllerPtr ctl){
  myController = ctl;
  ctl->setColorLED(204, 200, 255);
  Serial.println("Controller connected!");
}

void onDisconnectedController(ControllerPtr ctl){
  myController = nullptr;
  Serial.println("Controller disconnected!");
}

void locomotion(ControllerPtr ctl){
  if (ctl && ctl->isConnected()){

    static bool isOptionHeld = false;

    //OPTION : play something interesting
    if (ctl->miscButtons() & 0x04){
      isOptionHeld = true;

      if (millis() - lastOptiontime >= 150){
        lastOptiontime = millis();

        ctl->playDualRumble(0, 350, 130, 255);

        switch (colourNum) {
          case 0: ctl->setColorLED(204, 200, 255); break;
          case 1: ctl->setColorLED(0, 0, 255); break;
          case 2: ctl->setColorLED(0, 255, 0); break;
          case 3: ctl->setColorLED(255, 0, 0); break;
          case 4: ctl->setColorLED(100, 100, 100); break;
          case 5: ctl->setColorLED(230, 160, 30); break;
        }
        colourNum++;
        if(colourNum > 5) colourNum =0;
      }
    }
    else {
      if(isOptionHeld){
        isOptionHeld = false;
        ctl->playDualRumble(0, 0, 0, 0);
        ctl->setColorLED(204, 200, 255);
        colourNum = 0;
      }
    }

    float LY = -ctl->axisY();
    float LX = ctl->axisX();
    float RX = ctl->axisRX();

    if (abs(LY) < DEADZONE) LY = 0;
    if (abs(LX) < DEADZONE) LX = 0;
    if (abs(RX) < DEADZONE) RX = 0;

    float fwd = (LY / 512.0) * MAX_PWM;
    float str = (LX / 512.0) * MAX_PWM;
    float rot = (RX / 512.0) * MAX_PWM;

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
    //Serial.print("LY: "); Serial.print(LY); Serial.print(" LX: "); Serial.print(LX); Serial.print(" RX: "); Serial.print(RX);
    mFL.driveMotor((int)targetFL); //Serial.print(" PWM FL: "); Serial.print(targetFL);
    mFR.driveMotor((int)targetFR); //Serial.print(" PWM FR: "); Serial.print(targetFR);
    mBL.driveMotor((int)targetBL); //Serial.print(" PWM BL: "); Serial.print(targetBL);
    mBR.driveMotor((int)targetBR); //Serial.print(" PWM BR: "); Serial.println(targetBR);

    //Serial.print("LY: "); Serial.print(LY); Serial.print(" LX: "); Serial.print(LX); Serial.print(" RX: "); Serial.println(RX);
  
  }
  else{
    mFL.driveMotor(0);
    mFR.driveMotor(0);
    mBL.driveMotor(0);
    mBR.driveMotor(0);
  }
}


void setup() {
  Serial.begin(115200);
  
  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.forgetBluetoothKeys();
  mFL.begin();
  mFR.begin();
  mBL.begin();
  mBR.begin();

  Serial.println("Ready. Connect controller now.");
}

void loop() {
  BP32.update();
  locomotion(myController);
  delay(10);
}
