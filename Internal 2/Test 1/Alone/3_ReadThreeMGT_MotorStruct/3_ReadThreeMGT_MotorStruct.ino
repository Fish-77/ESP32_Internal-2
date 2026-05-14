
const int DIR_FL = 14; const int PWM_FL = 27; const int ENC_A_FL = 25; const int ENC_B_FL = 26;
const int DIR_FR = 12; const int PWM_FR = 13; const int ENC_A_FR = 32; const int ENC_B_FR = 33;
const int DIR_BL = 4; const int PWM_BL = 16; const int ENC_A_BL = 34; const int ENC_B_BL = 35;
//const int DIR_BR = 5; const int PWM_BR = 17; const int ENC_A_BR = 36; const int ENC_B_BR = 39;

struct Motor{
  int dirPin, pwmPin;
  int encA, encB;
  bool isInverted;

  volatile long encoderTicks = 0;

  Motor(int dir, int pwm, int a, int b, bool inverted){
    dirPin = dir;
    pwmPin = pwm;
    encA = a;
    encB = b;
    isInverted = inverted;
  }

  void begin(void (*isr)()){
    pinMode(dirPin, OUTPUT);
    pinMode(pwmPin, OUTPUT);
    pinMode(encA, INPUT_PULLUP);
    pinMode(encB, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(encA), isr, CHANGE);
  }

  //get encoder readings while interrupts come
  void readMGT();

  //get the ticks from readEncoder function without calling it
  long getTicks(){
    noInterrupts();
    long Ticks = encoderTicks;
    interrupts();
    return Ticks;
  }

  void driveMotor(int pwm){
    if(pwm >= 0){
      digitalWrite(dirPin, isInverted ? LOW : HIGH);
      analogWrite(pwmPin, pwm);
    }
    else{
      digitalWrite(dirPin, isInverted ? HIGH : LOW);
      analogWrite(pwmPin, abs(pwm));
    }
  }
};

//define here hehe
void IRAM_ATTR Motor::readMGT() {
  if (digitalRead(encA) == digitalRead(encB)) {
    encoderTicks++;
  }else{
    encoderTicks--;
  }
}

//create object
Motor mFL(DIR_FL, PWM_FL, ENC_A_FL, ENC_B_FL, true);
Motor mFR(DIR_FR, PWM_FR, ENC_A_FR, ENC_B_FR, false);
Motor mBL(DIR_BL, PWM_BL, ENC_A_BL, ENC_B_BL, false);
//Motor mBR(DIR_BR, PWM_BR, ENC_A_BR, ENC_B_BR, true);

//helper function that route the interrupts into Motor struct
void IRAM_ATTR isr_mFL(){ mFL.readMGT(); }
void IRAM_ATTR isr_mFR(){ mFR.readMGT(); }
void IRAM_ATTR isr_mBL(){ mBL.readMGT(); }
//void IRAM_ATTR isr_mBR(){ mBR.readMGT(); }

void setup() {
  Serial.begin(115200);

  mFL.begin(isr_mFL);
  mFR.begin(isr_mFR);
  mBL.begin(isr_mBL);
  //mBR.begin();

  delay(1000);
  Serial.println("starting 4 Wheel Encoder test.");

  //mFL.driveMotor(50);
  //mFR.driveMotor(50);
  //mBL.driveMotor(50);
  //mBR.driveMotor(50);
}

void loop() {
  long currentTicksFL = mFL.getTicks();
  long currentTicksFR = mFR.getTicks();
  long currentTicksBL = mBL.getTicks();
  //long currentTicksBR = mBR.getTicks();

  Serial.printf("Ticks 1: %5ld | Ticks 2: %5ld | Ticks 3: %5ld\n", currentTicksFL, currentTicksFR, currentTicksBL);
  delay(100);
}
