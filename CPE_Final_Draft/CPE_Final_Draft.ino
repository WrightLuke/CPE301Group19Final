//Luke Wright, Diego Reyes Ortiz

#include <Wire.h>
#include <LiquidCrystal.h>

#define TH_HIGH 700
#define TH_LOW 600
#define SAMPLES_NEEDED 3
#define ADC_LOW_FAULT 2
#define ADC_HIGH_FAULT 1021
#define STUCK_SAMPLES 600
#define STUCK_SPREAD 1
#define DAY_START_H 8
#define DAY_END_H 18
#define SERVO_OPEN 1000
#define SERVO_CLOSED 3000
#define SERVO_MOVE_TICKS 2
#define DISPLAY_INTERVAL_MS 60000UL
#define SET_RTC_FROM_COMPILE_TIME 1

// ---------------- states ----------------
enum State {ST_OFF = 0, ST_IDLE = 1, ST_ACTIVE = 2, ST_ERROR = 3};
volatile State state = ST_OFF;

// ---------------- ISR flags ----------------
volatile unsigned char btnOn = 0, btnOff = 0, btnReset = 0, tickFlag = 0;
unsigned char locked = 0;             // buttons locked out until the next tick (debounce)

// ---------------- sensor / control variables ----------------
unsigned int light = 0;
unsigned char highCount = 0, lowCount = 0, rangeCount = 0;
unsigned int  stuckCount = 0, winMin = 1023, winMax = 0;
unsigned char servoActive = 0, servoHold = 0, shadeClosed = 0;
unsigned long lastDisplayMs = 0;       // millis() time of the last 1-minute display/log update
unsigned char displayDue = 0;          // 1 = show/log a reading at the next sample (after entering a state)

LiquidCrystal lcd(22, 23, 24, 25, 26, 27);

struct Time {unsigned char h, m, s;};

void U0init(unsigned long baud){
  unsigned int tbaud = (16000000UL / 16 / baud) - 1;
  UCSR0A = 0x20;
  UCSR0B = 0x18;              // RX and TX enable
  UCSR0C = 0x06;              // 8 data bits, no parity, 1 stop bit
  UBRR0  = tbaud;
}

void U0putchar(unsigned char c){
  while ((UCSR0A & (1 << UDRE0)) == 0);
  UDR0 = c;
}

void U0print(const char *s){ 
  while (*s) U0putchar(*s++); 
}

void U0newline(){ 
  U0putchar('\r'); U0putchar('\n'); 
}

void U0printNum(unsigned int v){
  char buf[5]; 
  unsigned char n = 0;
  if (v == 0){
    U0putchar('0'); 
    return; 
  }
  while (v > 0){
    buf[n++] = '0' + (v % 10); 
    v /= 10; 
  }
  while (n > 0) 
  U0putchar(buf[--n]);
}

void U0print2(unsigned char v){ 
  U0putchar('0' + v / 10); 
  U0putchar('0' + v % 10); 
}

void adc_init(){
  ADMUX  = (1 << REFS0);                                   // AVcc reference, right adjusted
  ADCSRB = 0;                                              // MUX5 = 0 (channels A0-A7)
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);   // enable, /128
}

unsigned int adc_read(unsigned char channel){
  ADMUX = (ADMUX & 0xE0) | (channel & 0x07);
  ADCSRA |= (1 << ADSC);
  unsigned int timeout = 60000;
  while (ADCSRA & (1 << ADSC))
    if (--timeout == 0){
      return 0xFFFF;                     // conversion never finished
    }
  return ADC;
}

unsigned char bcd2dec(unsigned char b){
  return (b >> 4) * 10 + (b & 0x0F);
}

unsigned char dec2bcd(unsigned char d){
  return ((d / 10) << 4) | (d % 10);
}

bool rtc_read(Time &t){
  Wire.beginTransmission(0x68);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0){
    return false;
  }
  if (Wire.requestFrom((unsigned char)0x68, (unsigned char)3) != 3){
    return false;
  }
  t.s = bcd2dec(Wire.read() & 0x7F);
  t.m = bcd2dec(Wire.read() & 0x7F);
  t.h = bcd2dec(Wire.read() & 0x3F);                       // 24 hour mode
  return true;
}

void rtc_setFromCompileTime(){
  const char *tm = __TIME__;                               // "HH:MM:SS"
  unsigned char h = (tm[0] - '0') * 10 + (tm[1] - '0');
  unsigned char m = (tm[3] - '0') * 10 + (tm[4] - '0');
  unsigned char s = (tm[6] - '0') * 10 + (tm[7] - '0');
  Wire.beginTransmission(0x68);
  Wire.write(0x00);
  Wire.write(dec2bcd(s));
  Wire.write(dec2bcd(m));
  Wire.write(dec2bcd(h));
  Wire.endTransmission();
}

void logStart(){
  Time t;
  if (rtc_read(t)){
    U0print2(t.h); U0putchar(':'); U0print2(t.m); U0putchar(':'); U0print2(t.s);
  } 
  else{
    U0print("--:--:--");
  }
  U0print(" - ");
}

void logMsg(const char *msg){
  logStart();
  U0print(msg);
  U0newline();
}

void logMsgNum(const char *msg, unsigned int v, const char *tail){
  logStart(); 
  U0print(msg); 
  U0printNum(v); 
  U0print(tail); 
  U0newline();
}

void setStateLED(State s){
  PORTC = (PORTC & 0x0F) | (0x80 >> s); 
}

void lcdShow(const char *line0, const char *line1){
  lcd.clear();
  lcd.setCursor(0, 0); 
  lcd.print(line0);
  lcd.setCursor(0, 1); 
  lcd.print(line1);
}

void lcdLight(unsigned int v){
  lcd.setCursor(0, 1);
  lcd.print("Light: "); 
  lcd.print(v); 
  lcd.print("    ");
}

void servo_init(){
  DDRB  |= (1 << PB5);
  TCCR1A = (1 << WGM11);                                   // output disconnected for now
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
  ICR1   = 39999;
  OCR1A  = SERVO_OPEN;
}

void servoOff(){                                            // actuator OFF: no pulses at all
  TCCR1A &= ~(1 << COM1A1);
  PORTB  &= ~(1 << PB5);
  servoActive = 0;
  servoHold = 0;
}

void servoClose(){                                          // actuator ON: close the slats and hold
  OCR1A = SERVO_CLOSED;
  TCCR1A |= (1 << COM1A1);
  servoActive = 1;
  servoHold = 0;
}

void servoOpen(){                                           // open the slats, then power down
  OCR1A = SERVO_OPEN;
  TCCR1A |= (1 << COM1A1);
  servoActive = 1;
  servoHold = SERVO_MOVE_TICKS;                            // main loop cuts power after this
}

ISR(INT4_vect){ 
  btnOn    = 1; 
  EIMSK &= ~(1 << INT4); 
}    // ON
ISR(INT5_vect){
  btnOff   = 1;
  EIMSK &= ~(1 << INT5);
}    // OFF
ISR(INT3_vect){
  btnReset = 1;
  EIMSK &= ~(1 << INT3);
}    // RESET

// Timer3 compare ISR: 2 Hz sample tick
ISR(TIMER3_COMPA_vect){
  tickFlag = 1;
}

#define BIT_ON    0x01
#define BIT_OFF   0x02
#define BIT_RESET 0x04

// Which button interrupts are active depends on the state:
//   OFF   -> only ON (INT4);   all other states -> OFF (INT5) and RESET (INT3)
void armButtons(){
  unsigned char mask;
  EIFR = (1 << INTF4) | (1 << INTF5) | (1 << INTF3);       // clear any bounce left over
  if (state == ST_OFF){
     mask = (1 << INT4);
  }
  else{
    mask = (1 << INT5) | (1 << INT3);
  }
  if (locked & BIT_ON){
    mask &= ~(1 << INT4);
  }
  if (locked & BIT_OFF){
    mask &= ~(1 << INT5);
  }
  if (locked & BIT_RESET){
    mask &= ~(1 << INT3);
  }
  EIMSK = mask;
}

void resetVariables(){
  highCount = lowCount = rangeCount = 0;
  displayDue = 1;
  stuckCount = 0; 
  winMin = 1023; 
  winMax = 0;
  light = 0;
}

void enterOff(const char *why){
  servoOff();
  state = ST_OFF;
  setStateLED(ST_OFF);
  lcdShow("System OFF", "");
  logMsg(why);
  resetVariables();
}

void enterIdle(const char *why){
  servoOpen();
  state = ST_IDLE;
  setStateLED(ST_IDLE);
  lcdShow("IDLE", "Light: ---");
  logMsg(why);
  if (shadeClosed){
    shadeClosed = 0;
    logMsg("Shade OPEN (actuator OFF)");
  }
  resetVariables();
}

void enterActive(){
  servoClose();
  state = ST_ACTIVE;
  setStateLED(ST_ACTIVE);
  lcdShow("ACTIVE", "");
  lcdLight(light);
  lastDisplayMs = millis(); 
  displayDue = 0;
  logMsgNum("ACTIVE state entered (light = ", light, ")");
  if (!shadeClosed){
    shadeClosed = 1;
    logMsg("Shade CLOSED (actuator ON)");
  }
  highCount = lowCount = 0;
}

void enterError(const char *msg, int adcValue){
  unsigned char wasOn = servoActive;
  servoOff();                                              // immediately, before anything else
  state = ST_ERROR;
  setStateLED(ST_ERROR);
  lcdShow("ERROR: Sensor", "Fault");                       // "ERROR: Sensor Fault" over 2 LCD rows
  logStart();
  U0print("ERROR: ");
  U0print(msg);
  if (adcValue >= 0){
    U0print(" (ADC = ");
    U0printNum(adcValue);
    U0print(")");
  }
  U0newline();
  if (wasOn){
    logMsg("Actuator OFF (error)");
  }
}

void sampleSensor(){
  // --- read light: average of 4 ADC conversions ---
  unsigned int sum = 0;
  for (unsigned char i = 0; i < 4; i++){
    unsigned int v = adc_read(0);
    if (v == 0xFFFF){ 
      enterError("Invalid ADC data", -1); 
      return; 
    }
    sum += v;
  }
  light = sum / 4;

  // --- RTC must answer, otherwise logging is not trustworthy ---
  Time t;
  if (!rtc_read(t)){
    enterError("RTC read failure", -1);
    return;
  }

  // --- range check (catches a disconnected sensor: reads about 0 or 1023) ---
  if (light <= ADC_LOW_FAULT || light >= ADC_HIGH_FAULT){
    highCount = lowCount = 0;
    if (++rangeCount >= SAMPLES_NEEDED){
      enterError("Sensor out of range", light);
    }
    return;
  }
  rangeCount = 0;

  // --- stuck check: no variation over the whole window (daytime only) ---
  if (light < winMin){
    winMin = light;
  }
  if (light > winMax){
    winMax = light;
  }
  if (++stuckCount >= STUCK_SAMPLES){
    unsigned char day = (t.h >= DAY_START_H && t.h < DAY_END_H);
    if (day && (winMax - winMin) <= STUCK_SPREAD){
      enterError("Sensor stuck (no variation)", light);
      return;
    }
    stuckCount = 0; 
    winMin = 1023; 
    winMax = 0;
  }

  // --- threshold logic with hysteresis ---
  if (state == ST_IDLE){
    if (light > TH_HIGH){ 
      if (++highCount >= SAMPLES_NEEDED){ 
        enterActive();
        return; 
      } 
    }
    else{
      highCount = 0;
    }
  }
  else if (state == ST_ACTIVE){
    if (light < TH_LOW){
      if (++lowCount >= SAMPLES_NEEDED){ 
        enterIdle("IDLE state entered (light dropped)"); 
        return; 
      }
    } 
    else{
      lowCount = 0;
    }
  }

  // --- display + log the sensor value once per minute (and right after entering a state) ---
  if (displayDue || (millis() - lastDisplayMs >= DISPLAY_INTERVAL_MS)){
    displayDue = 0;
    lastDisplayMs = millis();
    lcdLight(light);
    logMsgNum(state == ST_IDLE ? "IDLE: light = " : "ACTIVE: light = ", light, "");
  }
}

void setup(){
  // LEDs: PC7..PC4 outputs, all off
  DDRC  |= 0xF0;
  PORTC &= 0x0F;

  // Buttons: inputs with pull-ups, falling-edge interrupts
  DDRE  &= ~((1 << PE4) | (1 << PE5));
  PORTE |=  ((1 << PE4) | (1 << PE5));
  DDRD  &= ~(1 << PD3);
  PORTD |=  (1 << PD3);
  EICRB = (EICRB & ~((3 << ISC40) | (3 << ISC50))) | (1 << ISC41) | (1 << ISC51);
  EICRA = (EICRA & ~(3 << ISC30)) | (1 << ISC31);

  U0init(9600);
  adc_init();
  servo_init();
  Wire.begin();
  lcd.begin(16, 2);
  if (SET_RTC_FROM_COMPILE_TIME){
    rtc_setFromCompileTime();
  }

  // Timer3: CTC, 16 MHz / 1024, 7812 ticks = 0.5 s
  TCCR3A = 0;
  TCCR3B = (1 << WGM32) | (1 << CS32) | (1 << CS30);
  OCR3A  = 7811;
  TIMSK3 = (1 << OCIE3A);

  sei();
  enterOff("System powered - OFF state entered");
  armButtons();
}

void loop(){
  // ---- button events (OFF has priority, then RESET, then ON) ----
  if (btnOff){
    btnOff = 0; locked |= BIT_OFF;
    enterOff("OFF button pressed - OFF state entered");
    armButtons();
  }
  if (btnReset){
    btnReset = 0; locked |= BIT_RESET;
    if (state != ST_OFF){
      enterIdle("RESET pressed - IDLE state entered");
    }
    armButtons();
  }
  if (btnOn){
    btnOn = 0; locked |= BIT_ON;
    if (state == ST_OFF){
      enterIdle("ON button pressed - IDLE state entered");
    }
    armButtons();
  }

  // ---- 0.5 s tick ----
  if (tickFlag){
    tickFlag = 0;
    locked = 0;                                            // debounce lockout ends
    armButtons();

    if (servoHold > 0 && --servoHold == 0 && !shadeClosed){
      servoOff();   // slats finished opening
    }

    if (state == ST_IDLE || state == ST_ACTIVE){
      sampleSensor();
    }
  }
}
