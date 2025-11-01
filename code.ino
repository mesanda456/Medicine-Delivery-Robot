//chamika code

#include <Wire.h>
#include <LiquidCrystal_I2C.h> 
#include <Keypad.h>
#include <RTClib.h>
#include <SPI.h>
#include <MFRC522.h>
#include <Servo.h>

//LCD and RTC
LiquidCrystal_I2C lcd(0x27, 20, 4);
RTC_DS3231 rtc;

// RFID 
#define SS_PIN 53
#define RST_PIN 5
MFRC522 rfid(SS_PIN, RST_PIN);

struct WardRFID {
  const char* wardName;
  byte uid[4];
};
WardRFID wardTags[] = {
  {"Ward A", {0x45, 0x2A, 0xA9, 0xAC}},
  {"Ward B", {0x57, 0xB6, 0x68, 0x62}},
  {"Ward C", {0x34, 0xAD, 0x7F, 0x05}},
  {"Ward D", {0xC1, 0x69, 0x80, 0x05}}
};
const int numWards = sizeof(wardTags) / sizeof(WardRFID);

const byte pharmacyUID[4] = {0x4B, 0x5C, 0x7F, 0x05};

// ===== Keypad =====
const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};
byte rowPins[ROWS] = {2,3,4,6};
byte colPins[COLS] = {7,8,9,22};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// Multi-tap input
const String keyMap[10] = {"", ".,?!", "ABC","DEF","GHI","JKL","MNO","PQRS","TUV","WXYZ"};
unsigned long lastPressTime = 0;
const unsigned long cycleDelay = 1000;
char lastKey = '\0';
int pressCount = 0;
String lineText[4] = {"", "", "", ""};
int editLine = 1;
int lcdCol = 0;
const int maxColumns = 20;
const char* labels[] = {"","Patient Name: ","Medicine: ","Ward Name: "};

//Motor Pins 
const int IN1 = A0;
const int IN2 = A1;
const int IN3 = A2;
const int IN4 = A3;
const int ENA = 11; // PWM Left Motor
const int ENB = 10; // PWM Right Motor
const int maxSpeed = 90;

//IR Sensors (8 sensors)
const int irPins[8] = {A4, A5, A6, A7, A8, A9, A10, A11};
int irValues[8];
const int sensorPositions[8] = {-3,-2,-1,0,0,1,2,3};

//Line following flags
bool startLineFollow = false;
bool arrived = false;
bool returning = false;
bool reverseLineFollow = false;

//PID Variables
double Kp = 25.0;
double Ki = 0.0;
double Kd = 15.0;
double pidOutput = 0;
double previousError = 0;
double integral = 0;

//Servo and Ultrasonic 
Servo scanServo;
const int servoPin = 23;
const int trigPin = 12;
const int echoPin = 13;

//Buzzer
const int buzzerPin = 24;

//Helper functions
int limitPWM(int pwm){
  if(pwm > maxSpeed) return maxSpeed;
  if(pwm < 0) return 0;
  return pwm;
}

void stopWheels(){
  digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW); digitalWrite(IN4,LOW);
  analogWrite(ENA,0); analogWrite(ENB,0);
}

void goForward(){
  digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
  digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
  analogWrite(ENA,maxSpeed); analogWrite(ENB,maxSpeed);
}

void buzz(int duration){
  digitalWrite(buzzerPin, HIGH);
  delay(duration);
  digitalWrite(buzzerPin, LOW);
}

//Setup
void setup() {
  Serial.begin(9600);
  lcd.init(); lcd.backlight();

  if(!rtc.begin()) while(1);
 if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
}


  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  stopWheels();

  for(int i=0;i<8;i++) pinMode(irPins[i], INPUT);

  pinMode(trigPin, OUTPUT); pinMode(echoPin, INPUT);

  scanServo.attach(servoPin);
  scanServo.write(90); // center

  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);

  SPI.begin();
  rfid.PCD_Init();

  lcd.clear(); showLabels(); moveToEditPos();
}

//Main Loop
void loop(){
  // Only show RTC if not arrived at ward
  if(!arrived) displayDateTime();

  if(!startLineFollow) handleKeypad();

  if(startLineFollow && !arrived && !returning){
    if(detectObstacle()){
      lcd.setCursor(0,2); lcd.print("Obstacle detected   ");
      stopWheels();
      buzz(200); 
      delay(100);
    } else {
      lcd.setCursor(0,2); lcd.print("                    ");
      followLine();
      checkRFID();
    }
  }

  if(returning){
    if(detectObstacle()){
      lcd.setCursor(0,2); lcd.print("Obstacle detected   ");
      stopWheels();
      buzz(200);
      delay(100);
    } else {
      lcd.setCursor(0,2); lcd.print("                    ");
      followLine();
      checkPharmacyRFID();
    }
  }
}

//Line following
void followLine(){
  for(int i=0;i<8;i++) irValues[i]=digitalRead(irPins[i]);
  int weightedSum=0, activeSensorCount=0;
  for(int i=0;i<8;i++){
    int val = irValues[i]==1?1:0;
    weightedSum += val*sensorPositions[i];
    activeSensorCount += val;
  }

  if(activeSensorCount==0){ stopWheels(); return; }

  double error = (double)weightedSum/activeSensorCount;
  unsigned long currentTime = millis();
  static unsigned long lastTime=0;
  double deltaTime = (currentTime - lastTime)/1000.0;
  if(deltaTime==0) deltaTime=0.01;

  integral += error*deltaTime;
  double derivative = (error-previousError)/deltaTime;

  pidOutput = Kp*error + Ki*integral + Kd*derivative;
  previousError = error; lastTime = currentTime;

  int baseSpeed = maxSpeed*0.7;
  int leftSpeed = limitPWM(baseSpeed + pidOutput);
  int rightSpeed = limitPWM(baseSpeed - pidOutput);

  if(!reverseLineFollow){
    digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
    digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
    analogWrite(ENA,leftSpeed); analogWrite(ENB,rightSpeed);
  } else {
    digitalWrite(IN1,LOW); digitalWrite(IN2,HIGH);
    digitalWrite(IN3,LOW); digitalWrite(IN4,HIGH);
    analogWrite(ENA,leftSpeed); analogWrite(ENB,rightSpeed);
  }
}

//Obstacle detection with servo scanning
bool detectObstacle(){
  // Center reading
  scanServo.write(90);
  delay(50);
  digitalWrite(trigPin, LOW); delayMicroseconds(2);
  digitalWrite(trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH);
  float distance = duration * 0.034 / 2.0;

  if(distance > 0 && distance < 25){ // obstacle detected
    buzz(200); 
    // Rotate servo only on detection
    int angles[] = {60, 120};
    for(int i=0;i<2;i++){
      scanServo.write(angles[i]);
      delay(200);
      digitalWrite(trigPin, LOW); delayMicroseconds(2);
      digitalWrite(trigPin, HIGH); delayMicroseconds(10);
      digitalWrite(trigPin, LOW);
      long dur = pulseIn(echoPin, HIGH);
      float dist = dur * 0.034 / 2.0;
      if(dist > 0 && dist < 15){
        scanServo.write(90);
        return true;
      }
    }
    scanServo.write(90);
    return true; // obstacle confirmed
  }
  return false; // no obstacle
}

//Keypad handling
void handleKeypad() {
  char key = keypad.getKey();
  unsigned long currentTime = millis();
  if(lastKey != '\0' && (currentTime - lastPressTime > cycleDelay)){
    if(lastKey >= '2' && lastKey <= '9'){
      char ch = keyMap[lastKey-'0'][pressCount % keyMap[lastKey-'0'].length()];
      printChar(ch);
    }
    resetCycle();
  }

  if(key != NO_KEY){
    if(key == '1'){
      lcd.clear(); showLabels(); editLine=1; moveToEditPos(); resetCycle(); 
      lineText[1]=""; lineText[2]=""; lineText[3]="";
    }
    else if(key == '0'){
      int labelLen = strlen(labels[editLine]); 
      if(lcdCol>labelLen){
        lcdCol--; lcd.setCursor(lcdCol, editLine); lcd.print(' '); lcd.setCursor(lcdCol, editLine);
        if(lineText[editLine].length()>0) lineText[editLine].remove(lineText[editLine].length()-1);
      }
      resetCycle();
    }
    else if(key == '#'){
      if(lastKey >= '2' && lastKey <= '9'){
        char ch = keyMap[lastKey-'0'][pressCount % keyMap[lastKey-'0'].length()];
        printChar(ch);
      }
      resetCycle();
      if(editLine<3){ editLine++; moveToEditPos(); }
      else { startLineFollow = true; lcd.setCursor(0,3); lcd.print("Starting...         "); }
    }
    else if(key >= '2' && key <= '9'){
      if(key == lastKey) pressCount++;
      else{
        if(lastKey >= '2' && lastKey <= '9'){
          char ch = keyMap[lastKey-'0'][pressCount % keyMap[lastKey-'0'].length()];
          printChar(ch);
        }
        lastKey = key; pressCount=0;
      }
      lastPressTime=currentTime;
    }
    else if(key == '*'){
      if(arrived && !returning){
        lcd.clear(); lcd.setCursor(0,1); lcd.print("Returning...");
        Serial.println("Manual return triggered");
        arrived = false;
        returning = true;
        reverseLineFollow = true;
        startLineFollow = true;
      }
    }
    else{
      const char* ward = nullptr;
      switch(key){
        case 'A': ward="Ward A"; break;
        case 'B': ward="Ward B"; break;
        case 'C': ward="Ward C"; break;
        case 'D': ward="Ward D"; break;
      }
      if(ward){ printString(ward); lineText[editLine]+=ward; }
      else printChar(key);
      resetCycle();
    }
  }
}

//RFID handling
void checkRFID(){
  if(!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return;

  for(int i=0;i<numWards;i++){
    bool match=true;
    for(int j=0;j<4;j++){
      if(rfid.uid.uidByte[j]!=wardTags[i].uid[j]){
        match=false; break;
      }
    }
    if(match && String(wardTags[i].wardName) == lineText[3]){
      stopWheels();
      buzz(500); // buzz at ward arrival

      lcd.clear();
      lcd.setCursor(0,0); lcd.print("Arrived at "); lcd.print(wardTags[i].wardName);
      lcd.setCursor(0,1); lcd.print("Patient: "); lcd.print(lineText[1]);
      lcd.setCursor(0,2); lcd.print("Medicine: "); lcd.print(lineText[2]);
      lcd.setCursor(0,3); lcd.print("Press * to return");

      arrived = true;
      startLineFollow = false;
    }
  }

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}

void checkPharmacyRFID(){
  if(!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return;
  bool match = true;
  for(int i=0;i<4;i++){ if(rfid.uid.uidByte[i]!=pharmacyUID[i]) {match=false; break;} }
  if(match){
    stopWheels();
    buzz(1000); // 
    lcd.clear(); lcd.setCursor(0,1); lcd.print("Back at Pharmacy");
    delay(3000);
    resetSystem();
    returning=false;
    reverseLineFollow=false;
  }
  rfid.PICC_HaltA(); rfid.PCD_StopCrypto1();
}

// LCD helpers
void displayDateTime(){ 
  DateTime now=rtc.now();
  char buf[21];
  snprintf(buf,sizeof(buf),"%02d/%02d/%02d %02d:%02d:%02d",
           now.day(),now.month(),now.year()%100,
           now.hour(),now.minute(),now.second());
  lcd.setCursor(0,0); lcd.print(buf);
}
void showLabels(){ for(int i=1;i<4;i++){ lcd.setCursor(0,i); lcd.print(labels[i]); for(int j=strlen(labels[i]);j<maxColumns;j++) lcd.print(' '); }}
void moveToEditPos(){ lcdCol=strlen(labels[editLine]); lcd.setCursor(lcdCol,editLine);}
void resetCycle(){ lastKey='\0'; pressCount=0; lastPressTime=0;}
void printChar(char c){ if(lcdCol<maxColumns){ lcd.setCursor(lcdCol,editLine); lcd.print(c); lineText[editLine]+=c; lcdCol++;}}
void printString(const char* str){ for(int i=0;str[i]!='\0';i++){ if(lcdCol>=maxColumns) break; lcd.setCursor(lcdCol,editLine); lcd.print(str[i]); lcdCol++; } lcd.setCursor(lcdCol,editLine);}
void resetSystem(){ 
  lineText[1]=""; lineText[2]=""; lineText[3]=""; 
  editLine=1; arrived=false; returning=false; startLineFollow=false; 
  reverseLineFollow=false;
  lcd.clear(); showLabels(); moveToEditPos();
}























