
const int dir1 = 4; const int pwm1 = 16; const int encA1 = 15; const int encB1 = 16;
const int dir2 = 26; const int pwm2 = 25; const int encA2 = 22; const int encB2 = 23;
const int dir3 = 5; const int pwm3 = 12; const int  encA3= 13; const int encB3 = 27;

volatile long currentTicks1 = 0;
volatile long currentTicks2 = 0;
volatile long currentTicks3 = 0;

//read mgt encoder reading
void IRAM_ATTR readMGT_1 () {

  if (digitalRead(encA1) == digitalRead(encB1)) {
    currentTicks1 = currentTicks1 + 1;
  }else{
    currentTicks1 = currentTicks1 - 1;
  }
}

void IRAM_ATTR readMGT_2 () {

  if (digitalRead(encA2) == digitalRead(encB2)) {
    currentTicks2 = currentTicks2 + 1;
  }else{
    currentTicks2 = currentTicks2 - 1;
  }
}

void IRAM_ATTR readMGT_3 () {

  if (digitalRead(encA3) == digitalRead(encB3)) {
    currentTicks3 = currentTicks3 + 1;
  }else{
    currentTicks3 = currentTicks3 - 1;
  }
}


void setup() {
  Serial.begin(115200);

  pinMode(dir1, OUTPUT); pinMode(pwm1, OUTPUT); pinMode(encA1, INPUT_PULLUP); pinMode(encB1, INPUT_PULLUP);
  pinMode(dir2, OUTPUT); pinMode(pwm2, OUTPUT); pinMode(encA2, INPUT_PULLUP); pinMode(encB2, INPUT_PULLUP);
  pinMode(dir3, OUTPUT); pinMode(pwm3, OUTPUT); pinMode(encA3, INPUT_PULLUP); pinMode(encB3, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(encA1), readMGT_1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encA2), readMGT_2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encA3), readMGT_3, CHANGE);

  delay(1000);

  Serial.println("3 wheels ready.");

  digitalWrite(dir1, LOW); digitalWrite(dir2, HIGH); digitalWrite(dir3, LOW);
  //analogWrite(pwm1, 80); analogWrite(pwm2, 80); analogWrite(pwm3, 80);

}

void loop() {
  noInterrupts();
  long Ticks1 = currentTicks1;
  long Ticks2 = currentTicks2;
  long Ticks3 = currentTicks3;
  interrupts();

  Serial.printf("Ticks 1: %ld", Ticks1);
  Serial.printf(" | Ticks 2: %ld", Ticks2);
  Serial.printf(" | Ticks 3: %ld\n", Ticks3);
  delay(100);
}
