#include <Keypad.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "HX711.h"
#include <Servo.h> 
// #include <SPI.h>
// #include <SD.h>
// #include <avr/pgmspace.h>

#define Servo_PWM0 2
#define Servo_PWM1 3
#define Servo_PWM2 4 
#define Servo_PWM3 7
#define Servo_PWM4 8 
#define Servo_PWM5 9
Servo MG995_0; 
Servo MG995_1;
Servo MG996_0;  
Servo MG996_1;
Servo MG996_2;  
Servo MG996_3;

/* ================= LCD ================= */
LiquidCrystal_I2C lcd(0x27, 16, 2);

/* ================= KEYPAD ================= */
const byte ROWS = 4;
const byte COLS = 3;

char keys[ROWS][COLS] = {
  {'1','2','3'},
  {'4','5','6'},
  {'7','8','9'},
  {'*','0','#'}
};

byte rowPins[ROWS] = {31, 32, 33, 34};
byte colPins[COLS] = {35, 36, 37};

Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

/* ================= INPUT ================= */
#define INPUT_MAX 16
char inputBuffer[INPUT_MAX + 1];
byte inputIndex = 0;

/* ================= STATES ================= */
enum State {
  MAIN_MENU,
  NEW_PROCESS,
  CONTINUE_PROCESS,
  WEIGH_ONLY,
  MANUAL_SEAL,
  SETTINGS,
  INVALID_STATE
};

State currentState = MAIN_MENU;
int subState = 0;

enum MachineState {
  MACHINE_IDLE,
  MACHINE_NEW_PROCESS,
  MACHINE_CONTINUE_PROCESS,
  MACHINE_WEIGH_ONLY,
  MACHINE_MANUAL_SEAL_ULTRA,
  MACHINE_MANUAL_SEAL_KEY,
};

MachineState machineState = MACHINE_IDLE;

/* ================= ORIGINAL TEXTS ================= */
const char mainMenu[] PROGMEM = "[MAIN MENU] [1]New Process, [2]Continue Process, [3]Weighing Only, [4]Manual Sealing, [5]Settings    ";
const char newQuantity[] PROGMEM = "[TYPE IN QUANTITY] 1-500    ";
const char newWeightIn[] PROGMEM = "[TYPE IN TARGET WEIGHT IN GRAMS] 100-2000    ";
const char manualSealing[] PROGMEM = "[TYPE IN SEALING MODE] [1]Automatic Detect [2]Manual Alignment    ";
const char manualAlign[] PROGMEM = "TYPE [1] to initiate manual seal    ";
const char settingString[] PROGMEM = "[TYPE IN SETTING] [1]Seal Time [2]Weight Scale    ";
const char sealingTimeStr[] PROGMEM = "[TYPE IN SEAL POWER] 1-8, default is 6    ";
const char weiScaleWholeStr[] PROGMEM = "[TYPE IN THE WHOLE NUMBER OF THE SCALE] 1-9999    ";
const char weiScaleFracStr[] PROGMEM = "[TYPE IN THE FRACTION NUMBER OF THE SCALE] 1-9999    ";
const char invalidStr[] PROGMEM = "INVALID INPUT!!! PRESS # TO GO BACK    ";

/* ================= VARIABLES ================= */
int targetQuantity = 0;
int targetWeight = 0;
int sealTime = 2000;
int currentCount = 0;

float weightScale = 58.7546;

int wholeScale = 0;
int decimalScale = 0;
bool fractionEntered = false;

/* ================= SCROLL ================= */
unsigned long lastScroll = 0;
int scrollIndex = 0;

/* ================= NON-BLOCKING LCD ================= */
unsigned long lastLCDUpdate = 0;
const int lcdInterval = 200;

MachineState lastMachineState = MACHINE_IDLE;
int lastCount = -1;
int lastTarget = -1;
int lastTargetWeight = -1;

/* ================================================= */

// unsigned long previousMillis1 = 0;
// int interval1 = 5000;

// unsigned long previousMillis2 = 0;
// int interval2 = 5000;


//SEALER Variables

const int ultraTrigPin = 26;
const int ultraEchoPin = 27;

int ultraDuration;
int ultraDistance;

unsigned long ultraInterval = 5000;//detection duration
unsigned long ultraPrevMilli = 0;

unsigned long closeInterval = 12500;//close duration
unsigned long closePrevMilli = 0;

bool closeFlag = false;
bool closeMilliF = false;

const int rgbRedPin = 10;
const int rgbGreenPin = 11;
const int rgbBluePin = 12;

int redVal[3] = {255, 0, 0};
int greenVal[3] = {0, 255, 0};
int blueVal[3] = {0, 0, 255};//blue lmao
int colorState = 2;

const int forButPin = 38;
const int forwardPin1= 22;
const int backwardPin1= 23;
const int relayPin = 30;
// const int pwmMotor1= 5;
bool actuatorStat = true;//true forward, false backward;
bool heaterStat = false;
const unsigned long actuatorInterval = 2500; 
unsigned long actuatorPrev = 0;
unsigned long relayInterval = sealTime;//heating time max 4000
unsigned long relayPrev = 0;

int forButStat;

bool undFlag = true;
bool buffFlag = false;
bool shutFlag = false;
// bool loadShutFlag = true;//LEX Flag replaces this
bool goFlag = false;
bool heatFin = false;

//Weighing variables

const int LOADCELL_DOUT_PIN = 28;
const int LOADCELL_SCK_PIN = 29;

HX711 scale;

const int hoppMotorForPin=24;
bool loadShutFlag = true;

// float weightScale = 58.7546;
// //Load cell limit weight
int LC_limit_weight = 500;//+75 findings
// //TARGET WEIGHT
// int targetWeight = 0;

// int wholeScale = 0;
// int decimalScale = 0;
// bool fractionEntered = false;

unsigned long lastSampleTime = 0;
const unsigned long sampleInterval = 50; // ms

int sampleCount = 0;
const int NUM_SAMPLES = 5;
float total = 0;
float average = 0;

bool LCHF_start = false;//false when everything is finished
unsigned long LCHF_previousMillis = 0;
int LCHF_interval = 2500;

bool LEX_flag =false;
unsigned long LEX_previousMillis = 0;
int LEX_interval = 1500;

bool HOP_motorFlag = false;
bool SEAL_flag_EX = false;
float LC_incrementedWeight = 0;

//SHEET Counters
// int currentCount = 0;
// int targetQuantity = 1;

bool SEAL_Pending_Flag = false;
int previousCount =0;
bool LC_incrementFlag=false;
bool confirmKeySeal=false;

// LiquidCrystal_I2C lcd(0x27, 16, 2); // address may be 0x27 or 0x3F
// static unsigned long lcdPrev = 0;

//Buzzer Triggers
float lastRecordedWeight = 0;

unsigned long stallPrevMillis = 0;
const unsigned long stallInterval = 10000; // 10 sec
bool stallTimerStarted = false;

// Buzzer
#define BUZZER_PIN1 39
unsigned long buzzPreviousMillis = 0;
const unsigned long buzzInterval = 1000;
bool buzzerState = false;
bool buzzerEnable = false;

static bool lastOutputState = false;

#define PROGRESS_THRESHOLD 5
#define NOISE_MARGIN 2

void buzzerUpdate() {
  if (!buzzerEnable) {
    noTone(BUZZER_PIN1);
    buzzerState = false;
    return;
  }

  unsigned long buzzCurrentMillis = millis();

  if (buzzCurrentMillis - buzzPreviousMillis >= buzzInterval) {
    buzzPreviousMillis = buzzCurrentMillis;
    buzzerState = !buzzerState;

    if (buzzerState != lastOutputState) {
      lastOutputState = buzzerState;
      if (buzzerState) tone(BUZZER_PIN1, 2000);
      else noTone(BUZZER_PIN1);
    }
  }
}

void stallMonitor() {

  // Check if weight increased by at least 10g
  if (average >= lastRecordedWeight + 5) {
    lastRecordedWeight = average;   // 🔥 update milestone
    stallTimerStarted = false;      // reset timer
    buzzerEnable = false;           // stop buzzer if active
  } 
  else {
    // No sufficient increase
    if (!stallTimerStarted) {
      stallTimerStarted = true;
      stallPrevMillis = millis();
    } 
    else {
      if (millis() - stallPrevMillis >= stallInterval) {
        buzzerEnable = true; // 🚨 trigger alarm
      }
    }
  }
}

void loadCellHolderFunc(){
  if (loadShutFlag){
    //close
    MG995_0.write(98); //30
    MG995_1.write(102); //150
  }
  else{
    //open
    MG995_0.write(145); //30
    MG995_1.write(55); //150
  }
}
void loadcellFunc(){
  if(!LCHF_start){
    scale.set_scale(58.7546);
    scale.tare();
    LCHF_start = true;
    LCHF_previousMillis=millis();
    HOP_motorFlag=false;
  }

  unsigned long LCHF_currentMillis = millis();
  if((LCHF_currentMillis-LCHF_previousMillis)>LCHF_interval){
    if (!scale.is_ready()) {
    //insert code if failure maybe putting it back to main menu.
    return;
    }
    // HOP_motorFlag=true;
    unsigned long now = millis();
    if (sampleCount < NUM_SAMPLES && (now - lastSampleTime >= sampleInterval)) {
      lastSampleTime = now;

      float value = scale.get_units(10);
      total += value;
      sampleCount++;
    }
    if (sampleCount >= NUM_SAMPLES) {
      average = total / NUM_SAMPLES;
      total = 0;
      sampleCount = 0;
    }
    if(average<0){
      average=0;
    }
    
  }
 

}

void HOP_func(){
   if(HOP_motorFlag){
      digitalWrite(hoppMotorForPin,LOW);
    }
    else{
      digitalWrite(hoppMotorForPin,HIGH);
    }
}

//SEALER Functions

void ultraFunc(){
  digitalWrite(ultraTrigPin, LOW);
  delayMicroseconds(2);
  // Sets the trigPin on HIGH state for 10 micro seconds
  digitalWrite(ultraTrigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(ultraTrigPin, LOW);
  ultraDuration = pulseIn(ultraEchoPin, HIGH);
  // Calculating the distance
  ultraDistance = ultraDuration*0.034/2;
  // ultraDistance = constrain(ultraDistance, 0, 1000);
  if (ultraDistance<1){
    ultraDistance = 400;
  }
}

void actuatorFunc(){
  if (actuatorStat){
    Serial.println("Forward");
    digitalWrite(forwardPin1, HIGH);
    digitalWrite(backwardPin1, LOW);
  }
  else{
    Serial.println("Backward");
    digitalWrite(forwardPin1, LOW);
    digitalWrite(backwardPin1, HIGH);
  }

}

void holderFunc(){
  if (shutFlag){
    //close
    MG996_0.write(30); //30
    MG996_1.write(150); //150
    MG996_2.write(35); //35
    MG996_3.write(145); //145
  }
  else{
    //open
    MG996_0.write(90); //30
    MG996_1.write(90); //150
    MG996_2.write(90); //35
    MG996_3.write(90); //145
  }
}

void rgbFunc(){
  if(colorState == 1){//red
    analogWrite(rgbRedPin,redVal[0]);
    analogWrite(rgbGreenPin,redVal[1]);
    analogWrite(rgbBluePin,redVal[2]);
  }
  else if(colorState == 2){//blue
    analogWrite(rgbRedPin,blueVal[0]);
    analogWrite(rgbGreenPin,blueVal[1]);
    analogWrite(rgbBluePin,blueVal[2]);
  }
  else if(colorState == 3){//green
    analogWrite(rgbRedPin,greenVal[0]);
    analogWrite(rgbGreenPin,greenVal[1]);
    analogWrite(rgbBluePin,greenVal[2]);
  }
  else{
    analogWrite(rgbRedPin,0);
    analogWrite(rgbGreenPin,0);
    analogWrite(rgbBluePin,0);
  }
}

void newProcessFunc(){
  if(currentCount<targetQuantity){
    //plastic detetor
    ultraFunc();
    if (shutFlag){
        ultraDistance -= 4;
        // if (ultraDistance > 2){
        //   ultraDistance -= 2;
        // }
      }
    unsigned long ultraCurMilli = millis(); 
    if (ultraDistance<8){
      //Serial.println("Below Flag");
      if (ultraCurMilli - ultraPrevMilli >= ultraInterval) {
        unsigned long closeCurMilli = millis();
        if (!closeFlag){
          if (!closeMilliF){
            closePrevMilli = closeCurMilli;
            closeMilliF = true;
          }
          if (closeCurMilli - closePrevMilli >= closeInterval){
          Serial.println("Release flag");
          undFlag = false;
          buffFlag = false;
          shutFlag = false;
          goFlag = true;
          closeFlag = true;
          closeMilliF = false;
          colorState=2;
          ultraPrevMilli = ultraCurMilli;  
        }
          Serial.println("Close flag");
          undFlag = false;
          buffFlag = false;
          shutFlag = true;
          goFlag = false;
          colorState=1;
        }
        }
      else{
        // actuatorStat = false;
        Serial.println("Buffer flag");
        // closeFlag = false;
        undFlag = false;
        buffFlag = true;
        shutFlag = false;
        goFlag = false;
        colorState=3;
        //Serial.println("Else Interval Flag");
      }
    }
    else{
      // actuatorStat = false;
      closeFlag = false;
      closeMilliF = false;
      Serial.println("Undetected flag");
      undFlag = true;
      buffFlag = false;
      shutFlag = false;
      goFlag = false;
      ultraPrevMilli = ultraCurMilli;  
      colorState=2;
      heatFin=false;
    }
    //plastic holder
    holderFunc();
    //plastic indicator
    rgbFunc();
    //load cell weight
    if(!LEX_flag){
      loadcellFunc();
      stallMonitor();
      buzzerUpdate();
    }
    else if(LEX_flag){
      stallTimerStarted = false;
      buzzerEnable = false;
      buzzerUpdate();
      lastRecordedWeight = average; // sync baseline
    }
    if(!SEAL_flag_EX){
      if(targetWeight>LC_limit_weight){
        if(average+LC_incrementedWeight>=targetWeight){
          LEX_previousMillis = millis();
          LEX_flag=true;//true
          SEAL_Pending_Flag=true;
        }
        else if(average>=LC_limit_weight){
          LEX_previousMillis = millis();
          LEX_flag=true;//true
          SEAL_Pending_Flag=false;
          //increments the value
          LC_incrementFlag=true;      
        }
      }
      else if(average>=targetWeight){
        LEX_previousMillis = millis();
        LEX_flag=true;//true
        SEAL_Pending_Flag=true;
      }
      if(LEX_flag){
        if(shutFlag){
            if(LC_incrementFlag){
              LC_incrementedWeight+=average; 
              LC_incrementFlag=false;

            }
          unsigned long LEX_currentMillis=millis();
          if((LEX_currentMillis-LEX_previousMillis)>LEX_interval){
            loadShutFlag=true;
            if(SEAL_Pending_Flag){
              SEAL_flag_EX=true;
            }
            LEX_flag=false;
          }
          else{
            loadShutFlag=false;//false
            HOP_motorFlag=false;
            average=0;
          }
        }
        else if(!shutFlag){
          HOP_motorFlag=false;
          loadShutFlag=true;
        }    
      }
      else{
        actuatorStat = false;
        loadShutFlag=true;
        HOP_motorFlag=true;
        forButStat=0;
        SEAL_Pending_Flag=false;
        digitalWrite(relayPin,HIGH);
      }
    }
    else if(SEAL_flag_EX){
      stallTimerStarted = false;
      buzzerEnable = false;
      buzzerUpdate();
      HOP_motorFlag=false;
      loadShutFlag=true;
      forButStat = digitalRead(forButPin);  
      if (forButStat == 1){
        unsigned long relayCur = millis();
        if (!heaterStat){
          relayPrev = relayCur;
          heaterStat = true;
        }
        if (relayCur - relayPrev >= relayInterval){
          digitalWrite(relayPin,HIGH);//LOW TRIGGER
          heatFin = true;
          currentCount++;
          SEAL_flag_EX=false;
          LC_incrementedWeight=0;
        }
        else{
          Serial.println("Heating");
          digitalWrite(relayPin,LOW);//HIGH TRIGGER
          heatFin=false;
        }
      }
      else{
        digitalWrite(relayPin,HIGH);//LOW TRIGGER
        heaterStat = false;
      }
      if (shutFlag && !heatFin){
        actuatorStat = true;
      }
      else{
        actuatorStat = false;
      }
    }
    HOP_func();
    loadCellHolderFunc();
    actuatorFunc();
   }
   else{
    HOP_motorFlag=false;
    HOP_func();
    colorState=4;
    rgbFunc();
    shutFlag=false;
    holderFunc();
    loadShutFlag=true;
    loadCellHolderFunc();
    actuatorStat=false;
    actuatorFunc();
    forButStat=0;
    buzzerEnable=false;
    buzzerUpdate();
    machineState=MACHINE_IDLE;
    currentState=MAIN_MENU;
    subState=0;
    targetWeight=0;
    targetQuantity=0;
    currentCount=0;
    lastMachineState = MACHINE_IDLE;
    lastCount = -1;
    lastTarget = -1;
    lastTargetWeight = -1;   // add this

    //return to main menu
  }
}

void onlyWeightFunc(){
  if(currentCount<targetQuantity){
    if(!LEX_flag){
      loadcellFunc();
      stallMonitor();
      buzzerUpdate();
    }
    else if(LEX_flag){
      // Reset everything when not filling
      stallTimerStarted = false;
      buzzerEnable = false;
      buzzerUpdate();
      lastRecordedWeight = average; // sync baseline
    }
    if(!SEAL_flag_EX){
      if(targetWeight>LC_limit_weight){
        if(average+LC_incrementedWeight>=targetWeight){
          LEX_previousMillis = millis();
          LEX_flag=true;//true
          SEAL_Pending_Flag=true;
        }
        else if(average>=LC_limit_weight){
          LEX_previousMillis = millis();
          LEX_flag=true;//true
          SEAL_Pending_Flag=false;
          //increments the value
          LC_incrementFlag=true;      
        }
      }
      else if(average>=targetWeight){
        LEX_previousMillis = millis();
        LEX_flag=true;//true
        SEAL_Pending_Flag=true;
      }
      if(LEX_flag){
        // if(shutFlag){
        if(LC_incrementFlag){
          LC_incrementedWeight+=average; 
          LC_incrementFlag=false;
        }
        unsigned long LEX_currentMillis=millis();
        if((LEX_currentMillis-LEX_previousMillis)>LEX_interval){
          loadShutFlag=true;
          if(SEAL_Pending_Flag){
            SEAL_flag_EX=true;
          }
          LEX_flag=false;
        }
        else{
          loadShutFlag=false;//false
          HOP_motorFlag=false;
          average=0;
        }
      }
      else{
        actuatorStat = false;
        loadShutFlag=true;
        HOP_motorFlag=true;
        forButStat=0;
        SEAL_Pending_Flag=false;
        digitalWrite(relayPin,HIGH);
      }
    }
    else if(SEAL_flag_EX){
        currentCount++;
    }
    loadCellHolderFunc();
    HOP_func();
   }
  else{
    HOP_motorFlag=false;
    HOP_func();
    colorState=4;
    rgbFunc();
    shutFlag=false;
    holderFunc();
    loadShutFlag=true;
    loadCellHolderFunc();
    actuatorStat=false;
    actuatorFunc();
    forButStat=0;
    buzzerEnable=false;
    buzzerUpdate();
    machineState=MACHINE_IDLE;
    currentState=MAIN_MENU;
    subState=0;
    targetWeight=0;
    targetQuantity=0;
    currentCount=0;
    lastMachineState = MACHINE_IDLE;
    lastCount = -1;
    lastTarget = -1;
    lastTargetWeight = -1;
    lastRecordedWeight = 0;
    average = 0;
    LCHF_start = false;
    LEX_flag = false;
    SEAL_flag_EX = false;
    LC_incrementedWeight = 0;
  }
}

void sealManualUltra(){
  if(currentCount<targetQuantity){
      //plastic detetor
      ultraFunc();
      if (shutFlag){
          ultraDistance -= 4;
          // if (ultraDistance > 2){
          //   ultraDistance -= 2;
          // }
        }
      unsigned long ultraCurMilli = millis(); 
      if (ultraDistance<8){
        //Serial.println("Below Flag");
        if (ultraCurMilli - ultraPrevMilli >= ultraInterval) {
          unsigned long closeCurMilli = millis();
          if (!closeFlag){
            if (!closeMilliF){
              closePrevMilli = closeCurMilli;
              closeMilliF = true;
            }
            if (closeCurMilli - closePrevMilli >= closeInterval){
            Serial.println("Release flag");
            undFlag = false;
            buffFlag = false;
            shutFlag = false;
            goFlag = true;
            closeFlag = true;
            closeMilliF = false;
            colorState=2;
            ultraPrevMilli = ultraCurMilli;  
          }
            Serial.println("Close flag");
            undFlag = false;
            buffFlag = false;
            shutFlag = true;
            goFlag = false;
            colorState=1;
          }
          }
        else{
          // actuatorStat = false;
          Serial.println("Buffer flag");
          // closeFlag = false;
          undFlag = false;
          buffFlag = true;
          shutFlag = false;
          goFlag = false;
          colorState=3;
          //Serial.println("Else Interval Flag");
        }
      }
      else{
        // actuatorStat = false;
        closeFlag = false;
        closeMilliF = false;
        Serial.println("Undetected flag");
        undFlag = true;
        buffFlag = false;
        shutFlag = false;
        goFlag = false;
        ultraPrevMilli = ultraCurMilli;  
        colorState=2;
        heatFin=false;
      }
      //plastic holder
      holderFunc();
      //plastic indicator
      rgbFunc();
      HOP_motorFlag=false;
      loadShutFlag=true;
      forButStat = digitalRead(forButPin);  
      if (forButStat == 1){
        unsigned long relayCur = millis();
        if (!heaterStat){
          relayPrev = relayCur;
          heaterStat = true;
        }
        if (relayCur - relayPrev >= relayInterval){
          digitalWrite(relayPin,HIGH);//LOW TRIGGER
          heatFin = true;
          currentCount++;
        }
        else{
          Serial.println("Heating");
          digitalWrite(relayPin,LOW);//HIGH TRIGGER
          heatFin=false;
        }
      }
      else{
        digitalWrite(relayPin,HIGH);//LOW TRIGGER
        heaterStat = false;
      }
      if (shutFlag && !heatFin){
        actuatorStat = true;
      }
      else{
        actuatorStat = false;
      }
      HOP_func();
      loadCellHolderFunc();
      actuatorFunc();
   }
   else{
    HOP_motorFlag=false;
    HOP_func();
    colorState=4;
    rgbFunc();
    shutFlag=false;
    holderFunc();
    loadShutFlag=true;
    loadCellHolderFunc();
    actuatorStat=false;
    actuatorFunc();
    forButStat=0;
    machineState=MACHINE_IDLE;
    currentState=MAIN_MENU;
    subState=0;
    targetWeight=0;
    targetQuantity=0;
    currentCount=0;
    lastMachineState = MACHINE_IDLE;
    lastCount = -1;
    lastTarget = -1;
    lastTargetWeight = -1;   // add this
  }
}

void sealManualKey(){
  if(currentCount<targetQuantity){
      //plastic detetor
      HOP_motorFlag=false;
      loadShutFlag=true;
      forButStat = digitalRead(forButPin);  
      if (forButStat == 1){
        unsigned long relayCur = millis();
        if (!heaterStat){
          relayPrev = relayCur;
          heaterStat = true;
        }
        if (relayCur - relayPrev >= relayInterval){
          digitalWrite(relayPin,HIGH);//LOW TRIGGER
          heatFin = true;
          currentCount++;
          confirmKeySeal=false;
          heaterStat = false;
        }
        else{
          Serial.println("Heating");
          digitalWrite(relayPin,LOW);//HIGH TRIGGER
          heatFin=false;
        }
      }
      else{
        digitalWrite(relayPin,HIGH);//LOW TRIGGER
        heaterStat = false;
      }
      if (confirmKeySeal && !heatFin){
        actuatorStat = true;
      }
      else{
        actuatorStat = false;
      }
      HOP_func();
      loadCellHolderFunc();
      actuatorFunc();
   }
   else{
    HOP_motorFlag=false;
    HOP_func();
    colorState=4;
    rgbFunc();
    shutFlag=false;
    holderFunc();
    loadShutFlag=true;
    loadCellHolderFunc();
    actuatorStat=false;
    actuatorFunc();
    forButStat=0;
    machineState=MACHINE_IDLE;
    currentState=MAIN_MENU;
    subState=0;
    targetWeight=0;
    targetQuantity=0;
    currentCount=0;
    lastMachineState = MACHINE_IDLE;
    lastCount = -1;
    lastTarget = -1;
    lastTargetWeight = -1;   // add this
    heaterStat = false;
    heatFin = false;
    relayPrev = 0;
    confirmKeySeal = false;
  }
}

void clearInput() {
  inputIndex = 0;
  inputBuffer[0] = '\0';
}

/* ================================================= */

void printScroll(const char* text) {

  if (millis() - lastScroll < 500) return;
  lastScroll = millis();

  int len = strlen_P(text);
  char buffer[17];

  for (int i = 0; i < 16; i++) {
    buffer[i] = pgm_read_byte(&(text[(scrollIndex + i) % len]));
  }
  buffer[16] = '\0';

  lcd.setCursor(0, 0);
  lcd.print(buffer);

  scrollIndex = (scrollIndex + 1) % len;
}

/* ================= UPDATED NON-BLOCKING DISPLAY ================= */

void displayMachineStatus() {

  unsigned long LCDUpdatecurrentMillis = millis();

  if (LCDUpdatecurrentMillis - lastLCDUpdate < lcdInterval) return;
  lastLCDUpdate = LCDUpdatecurrentMillis;

  if (machineState == lastMachineState &&
      currentCount == lastCount &&
      targetQuantity == lastTarget &&
      targetWeight == lastTargetWeight) {
    return;
  }

  lastMachineState = machineState;
  lastCount = currentCount;
  lastTarget = targetQuantity;
  lastTargetWeight = targetWeight;

  static MachineState prevState = MACHINE_IDLE;
  if (machineState != prevState) {
    lcd.clear();
    prevState = machineState;
  }

  switch (machineState) {

    case MACHINE_NEW_PROCESS:
      lcd.setCursor(0, 0);
      lcd.print("                ");
      lcd.setCursor(0, 0);
      lcd.print(currentCount);
      lcd.print("/");
      lcd.print(targetQuantity);
      lcd.print(" ");
      lcd.print(targetWeight);
      lcd.print("g 0=STOP");
      break;

    case MACHINE_CONTINUE_PROCESS:
      lcd.setCursor(0, 0);
      lcd.print("                ");
      lcd.setCursor(0, 0);
      lcd.print(currentCount);
      lcd.print("/");
      lcd.print(targetQuantity);
      lcd.print(" ");
      lcd.print(targetWeight);
      lcd.print("g 0=STOP");
      break;

    case MACHINE_WEIGH_ONLY:
      lcd.setCursor(0, 0);
      lcd.print("                ");
      lcd.setCursor(0, 0);
      lcd.print(targetWeight);
      lcd.print("g");
      lcd.print(" 0=STOP");
      break;

    case MACHINE_MANUAL_SEAL_ULTRA:
      lcd.setCursor(0, 0);
      lcd.print("                ");
      lcd.setCursor(0, 0);
      lcd.print("0=STOP");
      break;

    case MACHINE_MANUAL_SEAL_KEY:
      lcd.setCursor(0, 0);
      lcd.print("                ");
      lcd.setCursor(0, 0);
      lcd.print("1=GO");
      lcd.print(" 0=STOP");
      break;
  }
}

/* ================================================= */
/* BACK FUNCTION */
void goBack() {

  switch (currentState) {

    case MAIN_MENU:
      break;

    case NEW_PROCESS:
      if (subState == 0) currentState = MAIN_MENU;
      else subState--;
      break;

    case WEIGH_ONLY:
      currentState = MAIN_MENU;
      break;

    case MANUAL_SEAL:
      if (subState == 0) currentState = MAIN_MENU;
      else subState = 0;
      break;

    case SETTINGS:
      if (subState == 0) currentState = MAIN_MENU;
      else subState = 0;
      break;

    case INVALID_STATE:
      currentState = MAIN_MENU;
      break;
  }

  scrollIndex = 0;
}

/* ================================================= */

void processInput(int value) {

  if(machineState == MACHINE_MANUAL_SEAL_KEY){
   if (value == 1){
    confirmKeySeal=true;
   }
  }
  if (machineState != MACHINE_IDLE) {
    if (value == 0){
      machineState = MACHINE_IDLE;
      currentState = MAIN_MENU;
      subState = 0;

      confirmKeySeal=false;

      // currentCount = 0;
      // targetQuantity = 0;
      // targetWeight = 0;

      lastMachineState = MACHINE_IDLE;
      lastCount = -1;
      lastTarget = -1;
      lastTargetWeight = -1;   // add this

      lastRecordedWeight = 0;
      average = 0;
      LCHF_start = false;
      LEX_flag = false;
      SEAL_flag_EX = false;
      LC_incrementedWeight = 0;

      lcd.clear();
      return;
    }
  }

  switch (currentState) {

    case MAIN_MENU:
      if (value == 1) { currentState = NEW_PROCESS; subState = 0; }
      else if (value == 2) { 
        if(targetQuantity!=0&&targetWeight!=0){
          currentState = CONTINUE_PROCESS;
          LCHF_start=false;
          machineState=MACHINE_CONTINUE_PROCESS;
        }
        else currentState = INVALID_STATE; 
        }
      else if (value == 3) { currentState = WEIGH_ONLY; subState = 0; }
      else if (value == 4) { currentState = MANUAL_SEAL; subState = 0; }
      else if (value == 5) { currentState = SETTINGS; subState = 0; }
      else currentState = INVALID_STATE;
      break;

    case NEW_PROCESS:
      if (subState == 0) {
        if (value > 0 && value <= 500) {
          targetQuantity = value;
          subState = 1;
        } else currentState = INVALID_STATE;
      }
      else if (subState == 1) {
        if (value >= 100  && value <= 2000) {
          targetWeight = value;
          subState = 2;
          LCHF_start=false;
          machineState = MACHINE_NEW_PROCESS;
          // previousMillis1 = millis();
        }
        else currentState = INVALID_STATE;
      }
      break;

    // case CONTINUE_PROCESS:
    //   if(targetQuantity!=0&&targetWeight!=0){
    //     LCHF_start=false;
    //     machineState=MACHINE_CONTINUE_PROCESS;
    //   }
    //   else currentState = INVALID_STATE;
    //   break;

    case WEIGH_ONLY:
      if (value >= 100 && value <= 2000) {
        targetWeight = value;
        targetQuantity=1;
        currentCount=0;
        machineState = MACHINE_WEIGH_ONLY;
      } else currentState = INVALID_STATE;
      break;

    case MANUAL_SEAL:
      if (subState == 0) {
        if (value == 1 || value == 2) {
          if(value==1){
            targetQuantity=1;
            currentCount=0;
            machineState = MACHINE_MANUAL_SEAL_ULTRA;
          }
          else if(value == 2){
             machineState = MACHINE_MANUAL_SEAL_KEY;
             targetQuantity=1;
            currentCount=0;

          }
          subState = value;
        } else currentState = INVALID_STATE;
      }
      //remove this maybe?
      // else if (subState == 1) {
      //   targetQuantity=1;
      //   currentCount=0;
      //   machineState = MACHINE_MANUAL_SEAL_ULTRA;
      // }
      // else if (subState == 2) {
      //   machineState = MACHINE_MANUAL_SEAL_KEY;
      // }
      break;

    case SETTINGS:
      if (subState == 0) {
        if (value == 1) subState = 1;
        else if (value == 2) {
          subState = 2;
          wholeScale = 0;
          decimalScale = 0;
          fractionEntered = false;
        }
        else currentState = INVALID_STATE;
      }

      else if (subState == 1) {
        if (value >= 1 && value <= 8) {
          sealTime = value * 500;
          relayInterval=sealTime;
          subState = 0;
          currentState=MAIN_MENU;
        } else currentState = INVALID_STATE;
      }

      else if (subState == 2) {

        if (!fractionEntered) {
          wholeScale = value;
          fractionEntered = true;
        } 
        else {
          decimalScale = value;

          float divisor = 1;
          int temp = decimalScale;

          while (temp > 0) {
            divisor *= 10;
            temp /= 10;
          }

          weightScale = wholeScale + (decimalScale / divisor);

          wholeScale = 0;
          decimalScale = 0;
          fractionEntered = false;

          subState = 0;
          currentState=MAIN_MENU;
        }
      }
      break;

    case INVALID_STATE:
      currentState = MAIN_MENU;
      break;
  }
}

/* ================================================= */

void readInput() {

  char key = keypad.getKey();
  if (!key) return;

  if (key == '*') {

    if (inputIndex > 0) {
      inputIndex--;
      inputBuffer[inputIndex] = '\0';
    } 
    else if(machineState==MACHINE_IDLE){
      goBack();
    }
  }

  else if (key == '#') {
    int value = atoi(inputBuffer);
    processInput(value);
    clearInput();
    scrollIndex = 0;
  }

  else {
    if (inputIndex < INPUT_MAX) {
      inputBuffer[inputIndex++] = key;
      inputBuffer[inputIndex] = '\0';
    }
  }

  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(inputBuffer);
}

/* ================================================= */

void updateDisplay() {

  if (machineState != MACHINE_IDLE) {
    displayMachineStatus();
    return;
  }

  const char* text = mainMenu;

  switch (currentState) {

    case MAIN_MENU: text = mainMenu; break;
    case NEW_PROCESS:
      if (subState == 0) text = newQuantity;
      else if (subState == 1) text = newWeightIn;
      break;
    case WEIGH_ONLY: text = newWeightIn; break;
    case MANUAL_SEAL:
      if (subState == 0) text = manualSealing;
      //remove this also because display is only on te displayMachineStatus() only
      else if (subState == 2) text = manualAlign;
      break;
    case SETTINGS:
      if (subState == 0) text = settingString;
      else if (subState == 1) text = sealingTimeStr;
      else if (subState == 2 && !fractionEntered) text = weiScaleWholeStr;
      else if (subState == 2 && fractionEntered) text = weiScaleFracStr;
      break;
    case INVALID_STATE: text = invalidStr; break;
  }

  printScroll(text);
}

/* ================================================= */

void runMachine() {

  switch (machineState) {

    case MACHINE_IDLE:
      HOP_motorFlag=false;
      HOP_func();
      colorState=4;
      rgbFunc();
      shutFlag=false;
      holderFunc();
      loadShutFlag=false;
      loadCellHolderFunc();
      actuatorStat=false;
      actuatorFunc();
      forButStat=0;
      digitalWrite(relayPin,HIGH);
      buzzerEnable=false;
      buzzerUpdate();
      break;

    case MACHINE_NEW_PROCESS:
      newProcessFunc();
      break;

    case MACHINE_CONTINUE_PROCESS:
      newProcessFunc();
      break;

    case MACHINE_WEIGH_ONLY:
      onlyWeightFunc();
      break;

    case MACHINE_MANUAL_SEAL_ULTRA:
      sealManualUltra();
      break;

    case MACHINE_MANUAL_SEAL_KEY:
      sealManualKey();
      break;

    // case MACHINE_SEALING:
    //   if(currentState==NEW_PROCESS){
    //     unsigned long currentMillis2 = millis();
    //     if (currentMillis2 - previousMillis2 >= interval2) {
    //       previousMillis2 = currentMillis2; 
    //       machineState = MACHINE_IDLE;
    //       currentState = MAIN_MENU;
    //       subState = 0;
    //     }
    //   }
    //   break;

    // case MACHINE_DONE:
    //   break;
  }
}

/* ================================================= */

void setup() {
  pinMode(hoppMotorForPin, OUTPUT);
  digitalWrite(hoppMotorForPin,HIGH);
  MG995_0.attach(Servo_PWM0);  
  MG995_1.attach(Servo_PWM1);
  MG995_0.write(145); //30
  MG995_1.write(55); //150
  scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);
  MG996_0.attach(Servo_PWM2);  
  MG996_1.attach(Servo_PWM3);
  MG996_2.attach(Servo_PWM4);  
  MG996_3.attach(Servo_PWM5);
  MG996_0.write(90); //30
  MG996_1.write(90); //150
  MG996_2.write(90); //35
  MG996_3.write(90); //145
  pinMode(ultraTrigPin,OUTPUT);
  pinMode(ultraEchoPin,INPUT);
  pinMode(forButPin, INPUT);
  pinMode(forwardPin1, OUTPUT);
  pinMode(backwardPin1, OUTPUT);
  pinMode(relayPin, OUTPUT);
  digitalWrite(relayPin,HIGH);
  pinMode(rgbRedPin, OUTPUT);
  pinMode(rgbGreenPin, OUTPUT);
  pinMode(rgbBluePin, OUTPUT);
  pinMode(BUZZER_PIN1, OUTPUT);
  lcd.init();
  lcd.backlight();
  clearInput();
}

/* ================================================= */

void loop() {
  readInput();
  updateDisplay();
  runMachine();
  delay(10);
}