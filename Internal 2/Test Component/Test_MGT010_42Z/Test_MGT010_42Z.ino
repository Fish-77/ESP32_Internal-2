
const int DIR_PIN = 33; 
const int PWM_PIN = 32;

const int ENC_A = 39;
const int ENC_B = 36;

volatile long currentTicks = 0;

void IRAM_ATTR readMGT () {

  if (digitalRead(ENC_A) == digitalRead(ENC_B)) {
    currentTicks++;
  }else{
    currentTicks--;
  }
}


void setup(){
  Serial.begin(115200);

  pinMode(DIR_PIN, OUTPUT);
  pinMode(PWM_PIN, OUTPUT);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC_A), readMGT, CHANGE);

  delay(1000);
  Serial.println("Starting Raw Interrupt Test.");

  // Turn motor ON
  digitalWrite(DIR_PIN, LOW);
  analogWrite(PWM_PIN, 80);
}

void loop() {

  noInterrupts();
  long displayTicks = currentTicks;
  interrupts();

  // Print the ticks
  Serial.printf("Ticks: %ld\n", displayTicks);
  delay(100);
}