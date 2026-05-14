#include <Wire.h> //this is for the I2C communication protocol 
#include <Bluepad32.h> //for controllerr libraries

#define SLAVE_LOCOMOTION_ADDR 0x10
#define KFS_GRIPPER_ADDR      0x09 
#define SPEARHEAD_ADDR        0x0A
#define LIFTING_ADDR          0x0B
#define AS5600_ADDR           0x36

#define RELAY_FRONT 26 //5 for donut board, PCB 26
#define RELAY_BACK 27 //13 for donut board, PCB 27
#define EXTEND LOW //define or aasign the high as a new name
#define RETRACT HIGH

//I2C Pin
#define I2C1_SDA 32 //Slaves ESP32
#define I2C1_SCL 33 
#define I2C2_SDA 21  //For Master's Local AS5600
#define I2C2_SCL 22

void setRainbowLED(ControllerPtr ctl, uint16_t hue);

//For PS4 controller vibration
uint32_t optionsPressStartTime = 0;  //unsigned integer [uint8 or should be uint16] (data type that store only non negative number)
bool optionsWasPressed = false;
bool optionsVibrated = false;

unsigned long rumbleStartTime = 0;
bool isRumbling = false;
const uint32_t RUMBLE_DURATION = 1000; //set to 1000 for 1 second

bool lastShareState = false; //to undergo the two state logical button either true or false
bool frontExtended = false;
bool backExtended = false;
bool lastDpadLeft = false;
bool lastDpadRight = false;
//bool lastCrossState = false;
int pneumaticStep = 0; // 0: All Retracted, 1: Front Ext, 2: Both Ext, 3: Front Retract, 4: Back Retract (Reset to 0)
int leftStep = 0; 

//Data Structures
struct __attribute__((packed)) LocomotionPacket {  //like a packet make it more clear 
  float x, y, rot; // 1: Front, 2: Back
  //int bno;
};

struct __attribute__((packed)) KFS_Packet {
  uint16_t slideEncoder;
  uint8_t slideCmd;
  uint8_t rotate180Cmd;
  uint8_t liftCmd;
  uint8_t clawCmd;
};

struct __attribute__((packed)) SpearheadPacket {
  uint8_t gripperCmd;
  uint8_t rotate90Cmd;
  uint8_t liftCmd;
};

struct __attribute__((packed)) LiftingPacket {
  uint8_t liftfrontCmd;
  uint8_t liftbackCmd;
};

TwoWire I2C_Encoder = TwoWire(1); //create for the second I2C bus 
LocomotionPacket moveData = {0.0f, 0.0f, 0.0f}; //this is where we need to code when use the struct
KFS_Packet kfsData = {0, 0, 0, 0, 0};
SpearheadPacket spearData = {0, 0, 0};
LiftingPacket liftData = {0, 0};

ControllerPtr myControllers[BP32_MAX_GAMEPADS];
SemaphoreHandle_t dataMutex;

void onConnectedController(ControllerPtr ctl) {
  if (myControllers[0] == nullptr) {
    Serial.println("PS4 Controller Connected");
    myControllers[0] = ctl;


    ctl->setColorLED(255, 20, 147);
  }
}

void onDisconnectedController(ControllerPtr ctl) {
  if (myControllers[0] == ctl) {
    Serial.println("PS4 Controller Disconnected");
    myControllers[0] = nullptr;
  }
}

//RGB light for controller
void setRainbowLED(ControllerPtr ctl, uint16_t hue) { 
    if (!ctl) return; // Safety check
    uint8_t r, g, b;
    uint8_t region = hue / 43;
    uint8_t remainder = (hue - (region * 43)) * 6;

    uint8_t q = (255 * (255 - remainder)) >> 8;
    uint8_t t = (255 * remainder) >> 8;

    switch (region) {
        case 0: r = 255; g = t; b = 0; break;
        case 1: r = q; g = 255; b = 0; break;
        case 2: r = 0; g = 255; b = t; break;
        case 3: r = 0; g = q; b = 255; break;
        case 4: r = t; g = 0; b = 255; break;
        default: r = 255; g = 0; b = q; break;
    }
    ctl->setColorLED(r, g, b);
}


void setup() {  
  Serial.begin(115200);

  Wire.begin(I2C1_SDA, I2C1_SCL, 100000); 
  I2C_Encoder.begin(I2C2_SDA, I2C2_SCL, 400000); //notsure need to add freq or not snr said no need
  digitalWrite(RELAY_FRONT, RETRACT);
  digitalWrite(RELAY_BACK, RETRACT);
  
  pinMode(RELAY_FRONT, OUTPUT);
  pinMode(RELAY_BACK, OUTPUT);

  dataMutex = xSemaphoreCreateMutex();

  if (dataMutex != NULL) {

    xTaskCreatePinnedToCore(taskBluepad,    "PS4",     4096, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(taskI2C_Slaves, "Slaves",  4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(taskI2C_Encoder,"Encoder", 4096, NULL, 2, NULL, 1);
    //xTaskCreatePinnedToCore(taskPneumatics, "Pneumatics", 4096, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(taskDebug, "Debug", 4096, NULL, 1, NULL, 1);
  }
  Serial.println("Master ready.");
}

void loop() {
}
