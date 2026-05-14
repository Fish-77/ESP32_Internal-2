
const int DIR_PIN = 33; 
const int PWM_PIN = 32;

const int ENC_A = 34;
const int ENC_B = 35;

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
  void IRAM_ATTR readMGT () {
    if (digitalRead(encA) == digitalRead(encB)) {
      encoderTicks++;
    }else{
      encoderTicks--;
    }
  }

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

//create object
Motor m1(DIR_PIN, PWM_PIN, ENC_A, ENC_B, true);

//helper function that route the interrupts into Motor struct
void IRAM_ATTR isr_m1(){
  m1.readEncoder();
}

void setup() {
  Serial.begin(115200);

  m1.begin(isr_m1);

  delay(1000);
  Serial.println("starting test.");

  //m1.driveMotor(50);

}

void loop() {
  long currentTicks = m1.getTicks();

  Serial.printf("Ticks: %ld\n", currentTicks);
  delay(100);
}
