const int xA = 34; const int xB = 35;
const int yA = 39; const int yB = 36;

volatile long xCount = 0;
volatile long yCount = 0;

long xPos = 0;
long yPos = 0;

void IRAM_ATTR xEncoder(){
  if (digitalRead(xA) == digitalRead(xB)){
    xCount = xCount + 1;
  }else{
    xCount = xCount - 1;
  }
}

void IRAM_ATTR yEncoder(){
  if (digitalRead(yA) == digitalRead(yB)){
    yCount = yCount + 1;
  }else{
    yCount = yCount - 1;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(xA, INPUT); pinMode(xB, INPUT);
  pinMode(yA, INPUT); pinMode(yB, INPUT);

  attachInterrupt(digitalPinToInterrupt(xA), xEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(yA), yEncoder, CHANGE);
}

void loop() {

  noInterrupts();
  xPos = xCount;
  yPos = yCount;
  interrupts();

  Serial.print("x: "); Serial.print(xCount);
  Serial.print(" | y: "); Serial.println(yCount);

  delay(10);
}
