
const int DIR_A = 10; const int PWM_A = 11; //change sendiri
const int DIR_B = 12; const int PWM_B = 13;
const int DIR_C = 14; const int PWM_C = 17;
const int DIR_D = 15; const int PWM_D = 16;

void driveMotor(int dir, int pwm, int speed){
  digitalWrite(dir, LOW);
  analogWrite(pwm, speed);
  delay(2000);
  analogWrite(pwm, 0);
}

void setup() {
  Serial.begin(115200);
  pinMode(DIR_A, OUTPUT); pinMode(PWM_A, OUTPUT);
  pinMode(DIR_B, OUTPUT); pinMode(PWM_B, OUTPUT);
  pinMode(DIR_C, OUTPUT); pinMode(PWM_C, OUTPUT);
  pinMode(DIR_D, OUTPUT); pinMode(PWM_D, OUTPUT);
  Serial.println("Motor.");
}

void loop() {
  driveMotor(DIR_A, PWM_A, 80);
  driveMotor(DIR_B, PWM_B, 80);
  driveMotor(DIR_C, PWM_C, 80);
  driveMotor(DIR_D, PWM_D, 80);
  delay(4000);
}
