//Vansh Sachdeva, Gabriel Markovetski

#include <DHT.h>
#include <LiquidCrystal.h>
#include <Wire.h>
#include <RTClib.h>
#include <Stepper.h>

enum SystemState{
  STATE_DISABLED = 0,
  STATE_IDLE,
  STATE_RUNNING,
  STATE_ERROR
};

volatile SystemState currentState = STATE_DISABLED;

//temp thresholds (celcius)
const float TEMP_HIGH = 22.0; //fan ON
const float TEMP_LOW = 21.0; //fan OFF

//water sensor threshold
const unsigned int WATER_LOW_THRESHOLD = 190;

//sensor upadate period
const unsigned long SENSOR_PERIOD_MS = 60000UL;

//button debounce
const unsigned long DEBOUNCE_MS = 80;

//vent step size (degrees)
const int VENT_STEP_DEG = 10;

//Pins
#define POWER_BTN 2
#define RESET_BTN 7
#define VENT_LEFT 10
#define VENT_RIGHT 11

//LEDs
#define RED_LED 3
#define YEL_LED 4
#define GRN_LED 5
#define BLU_LED 6

//fan
#define FAN 9

//DHT11
#define DHT_PIN 8
#define DHT_TYPE DHT11

//Water level sensor
#define WATER_ADC_CHANNEL 0 //A0

//LCD
const int LCD_RS = 22, LCD_EN = 23, LCD_D4 = 24, LCD_D5 = 25, LCD_D6 = 26, LCD_D7 = 27;

//Stepper
const int STEP_PER_REV = 2038;
const int STEP_IN1 = 30;
const int STEP_IN2 = 31;
const int STEP_IN3 = 32;
const int STEP_IN4 = 33;

#define RDA 0x80
#define TBE 0x20

//UART
volatile unsigned char *myUCSR0A = (unsigned char *)0x00C0;
volatile unsigned char *myUCSR0B = (unsigned char *)0x00C1;
volatile unsigned char *myUCSR0C = (unsigned char *)0x00C2;
volatile unsigned int  *myUBRR0  = (unsigned int *) 0x00C4;
volatile unsigned char *myUDR0   = (unsigned char *)0x00C6;

//ADC
volatile unsigned char* my_ADMUX = (unsigned char*) 0x7C;
volatile unsigned char* my_ADCSRB = (unsigned char*) 0x7B;
volatile unsigned char* my_ADCSRA = (unsigned char*) 0x7A;
volatile unsigned int* my_ADC_DATA = (unsigned int*) 0x78;

//Ports
volatile unsigned char *pinB = (unsigned char*)0x23;
volatile unsigned char *ddrB = (unsigned char*)0x24;
volatile unsigned char *portB = (unsigned char*)0x25;

volatile unsigned char *pinD = (unsigned char*)0x29;
volatile unsigned char *ddrD = (unsigned char*)0x2A;
volatile unsigned char *portD = (unsigned char*)0x2B;

volatile unsigned char *pinE = (unsigned char*)0x2C;
volatile unsigned char *ddrE = (unsigned char*)0x2D;
volatile unsigned char *portE = (unsigned char*)0x2E;

volatile unsigned char *pinG = (unsigned char*)0x32;
volatile unsigned char *ddrG = (unsigned char*)0x33;
volatile unsigned char *portG = (unsigned char*)0x34;

volatile unsigned char *pinH = (unsigned char*)0x100;
volatile unsigned char *ddrH = (unsigned char*)0x101;
volatile unsigned char *portH = (unsigned char*)0x102;

//LEDs
#define RED_LED_PE_BIT 5 //D3
#define YEL_LED_PG_BIT 5 //D4
#define GRN_LED_PE_BIT 3 //D5
#define BLU_LED_PH_BIT 3 //D6

//Buttons
#define POWER_BTN_PE_BIT 4 //D2
#define RESET_BTN_PH_BIT 4 //D7

#define VENT_LEFT_PB_BIT 4 //D10
#define VENT_RIGHT_PB_BIT 5 //D11

//Fan
#define FAN_PH_BIT 6 //D9

DHT dht(DHT_PIN, DHT_TYPE);
LiquidCrystal lcd(LCD_RS, LCD_EN, LCD_D4, LCD_D5, LCD_D6, LCD_D7);
RTC_DS3231 rtc;
Stepper ventStepper(STEP_PER_REV, STEP_IN1, STEP_IN3, STEP_IN2, STEP_IN4);

//Globals
unsigned long lastSensorUpdate = 0;
unsigned long lastResetCheckTime = 0;

float lastTemp = 0.0;
float lastHum = 0.0;

int ventPosition = 90;

volatile bool powerButtonIRQFlag = false; //ISR

unsigned long lastErrorLogTime = 0;

//UART helpers

void U0init(unsigned long U0baud){
  unsigned long FCPU = 16000000UL;
  unsigned int tbaud;
  tbaud = (FCPU / 16 / U0baud - 1);
 // Same as (FCPU / (16 * U0baud)) - 1;
  *myUCSR0A = 0x20; //also 0b 00100000
  *myUCSR0B = 0x18; //also 0b 00011001
  *myUCSR0C = 0x06; //also 0b 00000110
  *myUBRR0  = tbaud;
}

unsigned char U0kbhit(){
  return *myUCSR0A & RDA ;
}

unsigned char U0getchar(){
  return *myUDR0;
}

void U0putchar(unsigned char U0pdata){
  while((*myUCSR0A & TBE) == 0){};
  *myUDR0 = U0pdata;
}

void printString(const char *s){
  while(*s){
    U0putchar(*s++);
  }
}

void printNum(long val){
  char buf[12];
  int i = 11;
  buf[i--] = '\0';
  bool neg = (val < 0);
  if(neg) val = -val;
  if(val == 0){
    buf[i] = '0';
    printString(&buf[i]);
    return;
  }
  while(val > 0 && i >= 0){
    buf[i--] = '0' + (val % 10);
    val /= 10;
  }
  if(neg && i >= 0) buf[i--] = '-';
  printString(&buf[i+1]);
}

//ADC helpers

void adc_init(){
  *my_ADCSRA |= (1 << 7);
  *my_ADCSRA &= ~(1 << 5);
  *my_ADCSRA &= ~(1 << 3);
  *my_ADCSRA |= (1 << 2) | (1 << 1) | (1 << 0);

  *my_ADCSRB &= ~(1 << 3);
  *my_ADCSRB &= ~((1 << 2) | (1 << 1) | (1 << 0));

  *my_ADMUX &= ~(1 << 7);
  *my_ADMUX |= (1 << 6);
  *my_ADMUX &= ~(1 << 5);
  *my_ADMUX &= 0xE0; // 11100000
}

unsigned int adc_read(unsigned char adc_channel_num){
  *my_ADMUX &= 0xE0; // 11100000
  *my_ADMUX |= (adc_channel_num & 0x07);
  *my_ADCSRA |= (1 << 6);
  while((*my_ADCSRA & (1 << 6))) {};
  unsigned int val = *my_ADC_DATA;
  return val;
}

//RTC
void logWithTimestamp(const char *msg){
  DateTime now = rtc.now();

  //YYYY-MM-DD
  printNum(now.year()); U0putchar('-');
  if(now.month() < 10) U0putchar('0');
  printNum(now.month()); U0putchar('-');
  if(now.day() < 10) U0putchar('0');
  printNum(now.day());
  U0putchar(' ');

  //HH:MM:SS
  if(now.hour() < 10) U0putchar('0');
  printNum(now.hour()); U0putchar(':');
  if(now.minute() < 10) U0putchar('0');
  printNum(now.minute()); U0putchar(':');
  if(now.second() < 10) U0putchar('0');
  printNum(now.second()); U0putchar(':');

  printString("-");
  printString(msg);
  U0putchar('\r');
  U0putchar('\n');
}

//LED + Fan
void setAllLEDsOff(){
  *portE &= ~((1 << RED_LED_PE_BIT) | (1 << GRN_LED_PE_BIT));
  *portG &= ~(1 << YEL_LED_PG_BIT);
  *portH &= ~(1 << BLU_LED_PH_BIT);
}
void setStateLEDs(SystemState s){
  setAllLEDsOff();
  switch(s){
    case STATE_DISABLED:
      *portG |= (1 << YEL_LED_PG_BIT);
      break;
    case STATE_IDLE:
      *portE |= (1 << GRN_LED_PE_BIT);
      break;
    case STATE_RUNNING:
      *portH |= (1 << BLU_LED_PH_BIT);
      break;
    case STATE_ERROR:
      *portE |= (1 << RED_LED_PE_BIT);
      break;
  }
}

void fanOn(){
  analogWrite(FAN, 255);
}

void fanOff(){
  analogWrite(FAN, 0);
}

//Button readers
bool readResetButtonPressed(){
  //Serial.println("reset presss");
  return((*pinH & (1 << RESET_BTN_PH_BIT)) == 0);
}

bool readVentLeft(){
  return((*pinB & (1 << VENT_LEFT_PB_BIT)) == 0);
}

bool readVentRight(){
  return((*pinB & (1 << VENT_RIGHT_PB_BIT)) == 0);
}

void powerButtonISR(){
  if(currentState == STATE_DISABLED)
  powerButtonIRQFlag = true;
}

//DHT, LCD
void updateSensorsAndLCD(){
  float h = dht.readHumidity();
  float t = dht.readTemperature();

  if(isnan(h) || isnan(t)){
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("DHT error");
    return;
  }
  
  lastTemp = t;
  lastHum = h;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(t, 1);
  lcd.print("C H:");
  lcd.print(h, 0);
  lcd.print("%");

  lcd.setCursor(0, 1);
  switch(currentState){
    case STATE_DISABLED:
      lcd.print("STATE: DISABLED");
      break;
    case STATE_IDLE:
      lcd.print("STATE: IDLE ");
      break;
    case STATE_RUNNING:
      lcd.print("STATE: RUNNING ");
      break;
    case STATE_ERROR:
      lcd.print("STATE: ERROR ");
      break;
  }
}

//Water sensor
void checkWaterLevel(){
  unsigned int val = adc_read(WATER_ADC_CHANNEL);
  if(val < WATER_LOW_THRESHOLD && currentState != STATE_DISABLED){
    currentState = STATE_ERROR;
    setStateLEDs(currentState);
    fanOff();

    unsigned long now = millis();
    if(now - lastErrorLogTime >= 1000){
      lastErrorLogTime = now;
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("ERROR: WATER LOW");
      logWithTimestamp("ERROR: water level LOW");
    }
  }
}

//Vent control
void moveVentTo(int newPos){
  if(newPos < 0) newPos = 0;
  if(newPos > 180) newPos = 180;

  float stepsPerDegree = STEP_PER_REV / 360.0;
  int delta = newPos - ventPosition;
  long steps = (long)(delta *stepsPerDegree);
  ventStepper.step(steps);
  ventPosition = newPos;

  logWithTimestamp("Vent position changed");
}

void handleVentButtons(){
  if(readVentLeft()){
    moveVentTo(ventPosition - VENT_STEP_DEG);
    //logWithTimestamp("Vent position changed");
  }else if(readVentRight()){
    moveVentTo(ventPosition + VENT_STEP_DEG);
  }
}

void setup() {
  // put your setup code here, to run once:
  U0init(9600);
  adc_init();
  dht.begin();
  lcd.begin(16, 2);
  Wire.begin();
  rtc.begin();
  //rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  ventStepper.setSpeed(10); //RPM

  *ddrE |= ((1 << RED_LED_PE_BIT) | (1 << GRN_LED_PE_BIT));
  *ddrG |= (1 << YEL_LED_PG_BIT);
  *ddrH |= (1 << BLU_LED_PH_BIT);

  *ddrE &= ~(1 << POWER_BTN_PE_BIT);
  *portE |= (1 << POWER_BTN_PE_BIT);
  *ddrH &= ~(1 << RESET_BTN_PH_BIT);
  *portH |= (1 << RESET_BTN_PH_BIT);
  *ddrB &= ~((1 << VENT_LEFT_PB_BIT) | (1 << VENT_RIGHT_PB_BIT));
  *portB |= (1 << VENT_LEFT_PB_BIT) | (1 << VENT_RIGHT_PB_BIT);

  *ddrH |= (1 << FAN_PH_BIT);
  fanOff();

  attachInterrupt(digitalPinToInterrupt(POWER_BTN), powerButtonISR, FALLING);

  currentState = STATE_DISABLED;
  setStateLEDs(currentState);
  lastSensorUpdate = millis();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Cooling System");
  lcd.setCursor(0, 1);
  lcd.print("STATE: DISABLED");
  logWithTimestamp("System boot: DISABLED");
}

void loop() {
  // put your main code here, to run repeatedly:
  unsigned long now = millis();

//  Serial.println(lastTemp);
  if(powerButtonIRQFlag){
    powerButtonIRQFlag = false;
    if(currentState == STATE_DISABLED){
      currentState = STATE_IDLE;
      logWithTimestamp("Power: DISABLED -> IDLE");
    }else{
      currentState = STATE_DISABLED;
      fanOff();
      logWithTimestamp("Power -> DISABLED");
    }
    setStateLEDs(currentState);
    updateSensorsAndLCD();
  }

  if(now - lastResetCheckTime > DEBOUNCE_MS){
    if(readResetButtonPressed()){
      if(currentState == STATE_ERROR){
        unsigned int waterVal = adc_read(WATER_ADC_CHANNEL);
        if(waterVal >= WATER_LOW_THRESHOLD){
          currentState = STATE_IDLE;
          setStateLEDs(currentState);
          logWithTimestamp("Reset: ERROR -> IDLE");
          updateSensorsAndLCD();
        }
      }
      lastResetCheckTime = now;
    }
  }
  checkWaterLevel();
  if(now - lastSensorUpdate >= SENSOR_PERIOD_MS){
    lastSensorUpdate = now;
    updateSensorsAndLCD();
    
    if(currentState == STATE_IDLE || currentState == STATE_RUNNING){
      if(lastTemp >= TEMP_HIGH && currentState == STATE_IDLE){
        currentState = STATE_RUNNING;
        setStateLEDs(currentState);
        fanOn();
        logWithTimestamp("Temp high: IDLE -> RUNNING");
      }else if(lastTemp <= TEMP_LOW && currentState == STATE_RUNNING){
        currentState = STATE_IDLE;
        setStateLEDs(currentState);
        fanOff();
        logWithTimestamp("Temp low: RUNNING -> IDLE");
      }
    }
  }
  if(currentState != STATE_DISABLED){
    handleVentButtons();
  }
}