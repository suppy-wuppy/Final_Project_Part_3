//Project Members:
//Garrison Luevano
//Spencer Ropp
#define TBE 0x20
#include <LiquidCrystal.h>
#include <Stepper.h>
#include <RTClib.h>


// UART Pointers
volatile unsigned char *myUCSR0A  = (unsigned char *)0x00C0;
volatile unsigned char *myUCSR0B  = (unsigned char *)0x00C1;
volatile unsigned char *myUCSR0C  = (unsigned char *)0x00C2;
volatile unsigned int  *myUBRR0   = (unsigned int *) 0x00C4;
volatile unsigned char *myUDR0    = (unsigned char *)0x00C6;
// GPIO Pointers
volatile unsigned char* ddr_b = (volatile unsigned char*) 0x24;
volatile unsigned char* port_b = (volatile unsigned char*) 0x25;
volatile unsigned char* pin_b = (volatile unsigned char*) 0x23;
volatile unsigned char* ddr_h = (volatile unsigned char*) 0x101;
volatile unsigned char* port_h = (volatile unsigned char*) 0x102;
volatile unsigned char* ddr_g  = (volatile unsigned char*) 0x33;
volatile unsigned char* port_g = (volatile unsigned char*) 0x34;
volatile unsigned char* pin_g  = (volatile unsigned char*) 0x32;
// Timer Pointers
volatile unsigned char *myTCCR1A  = (unsigned char *) 0x80;
volatile unsigned char *myTCCR1B  = (unsigned char *) 0x81;
volatile unsigned char *myTCCR1C  = (unsigned char *) 0x82;
volatile unsigned char *myTIMSK1  = (unsigned char *) 0x6F;
volatile unsigned char *myTIFR1   = (unsigned char *) 0x36;
volatile unsigned int  *myTCNT1   = (unsigned  int *) 0x84;
// Timer3 pointers for the button overflow delays.
volatile unsigned char *myTCCR3A = (unsigned char *)0x90;
volatile unsigned char *myTCCR3B = (unsigned char *)0x91;
volatile unsigned char *myTCNT3L = (unsigned char *)0x94;
volatile unsigned char *myTCNT3H = (unsigned char *)0x95;
volatile unsigned char *myTIFR3 = (unsigned char *)0x38;

//ADC
volatile unsigned char* my_ADMUX = (unsigned char*) 0x7C;
volatile unsigned char* my_ADCSRB = (unsigned char*) 0x7B;
volatile unsigned char* my_ADCSRA = (unsigned char*) 0x7A;
volatile unsigned int* my_ADC_DATA = (unsigned int*) 0x78;
//global ticks counter
unsigned int currentTicks = 65535;
unsigned char timer_running = 0;
//States
volatile int state = 0;
volatile int state1 = 0;
int laststate = -1;
//millis() Global Variables
const unsigned long ADCIntervalsMs = 60000UL;
unsigned long lastADCreading = 0;
// LCD pins <--> Arduino pins
const int RS = 12, EN = 11, D4 = 5, D5 = 4, D6 = 3, D7 = 2;
LiquidCrystal lcd(RS, EN, D4, D5, D6, D7);
//Motor Initialization
const int stepsPerRevolution = 2048;
Stepper motor(stepsPerRevolution, 52, 48, 50, 46);
// The physical shaft position at startup is the zero reference.
int currentposition = 0;
//Motor Logic
// Last completed position: -1 = startup reference, 0 = closed, 1 = open
volatile int motorstate = -1;
// Requested destination can change after an interrupted move.
int requestedMotorState = 0;
const int closedPosition = -512;
const int openPosition = 512;
unsigned long lastMotorStepMs = 0;
const unsigned long motorStepIntervalMs = 6;


//RTC Initialization
RTC_DS3231 rtc;
char daysOfTheWeek[7][12] = {"Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday"};


void setup_timer_regs();
void adc_init();
unsigned int adc_read(unsigned char adc_channel_num);
void U0init(int U0baud);
void U0putchar(unsigned char U0pdata);
void U0println(const char* message);
void my_delay(unsigned int milliseconds);
volatile unsigned int *myOCR1A = (unsigned int *)0x88;


void setup() {
  // Set Timer1 to normal mode and leave it stopped.
  setup_timer_regs();
  *myTCCR3B = 0;
  *myTCCR3A = 0;
  // Start the UART
  U0init(9600);
  *ddr_h |= (0x01 << 6);
  *ddr_h |= (0x01 << 5);
  *ddr_h |= (0x01 << 4);
  *ddr_h |= (0x01 << 3);
  *ddr_b &=~ (0x01 << 4);
  *port_b &=~ (0x01 << 4);
  *ddr_g &=~ (0x01 << 2);
  *port_g &=~ (0x01 << 2);
  *ddr_g &=~ (0x01 << 1);
  *port_g &=~ (0x01 << 1);
  // setup the ADC
  adc_init();
  lcd.begin(16, 2);
  //motor setup
  motor.setSpeed(5);  // RPM
  //RTC
  rtc.begin();
  //Adjusting Our Time Zone
  //rtc.adjust(DateTime(2026, 12, 10, 15, 17, 0));
  //The time will be off by about a minute
}

void loop() {
    //RTC
    DateTime now = rtc.now();
    String secondsText = String(now.second());
    if (secondsText.length() == 1) {
      secondsText = String("0") + secondsText;
    }
    String time = String(now.hour()) + ":" + String(now.minute()) + ":" + String(now.second());
    String date = String(now.month()) + "/" + String(now.day()) + "/" + String(now.year());
    String timestamp = date + " " + time;

    // read the light sensor value by calling adc_read() and check the threshold to display the message accordingly
  
    state = state1;
    // Check OFF before the switch can issue another motor step.
    if ((state == 1 || state == 2) && (*pin_b & 0x10) == 0) {
      String OFFmessage = String("OFF button Pressed ") + "At " + timestamp;
      U0println(OFFmessage.c_str());
      *myTCCR1B &= 0xF8;
      timer_running = 0;
      state1 = 0;
      return;
    }
   if(state == 0)
    {
      // set the current ticks to the max value
      currentTicks = 65535;
      // if the timer is running
      if(timer_running)
      {
        // stop the timer
        *myTCCR1B &= 0xF8;
        // set the flag to not running
        timer_running = 0;
      }
    }

  switch (state) {
    case 0:
      if (state != laststate) {
        U0println("OFF State");
        *port_h &= ~(0x01 << 6); // Red
        *port_h &= ~(0x01 << 5); // Yellow
        *port_h &= ~(0x01 << 4); // Green
        *port_h |=  (0x01 << 3); // Blue
        lcd.clear();
      }
      break;

    case 1:
      if (state != laststate) {
        U0println("IDLE State");
        U0println("Sensor Values:");
        *port_h &= ~(0x01 << 6); // Red
        *port_h |=  (0x01 << 5); // Yellow
        *port_h &= ~(0x01 << 4); // Green
        *port_h &= ~(0x01 << 3); // Blue
        lastADCreading = millis() - ADCIntervalsMs;
      }
      break;

    case 2: {
      if (state != laststate) {
        U0println("ON State");
        *port_h &= ~(0x01 << 6); // Red
        *port_h &= ~(0x01 << 5); // Yellow
        *port_h |=  (0x01 << 4); // Green
        *port_h &= ~(0x01 << 3); // Blue
        lcd.setCursor(12, 1);
        lcd.print("    ");
        lcd.setCursor(12, 1);
        lcd.print("ON");
        lastMotorStepMs = millis();
      }

      unsigned long currentMotorMs = millis();
      if (currentMotorMs - lastMotorStepMs >= motorStepIntervalMs) {
        lastMotorStepMs = currentMotorMs;

        if (requestedMotorState == 1) {
          if (currentposition < openPosition) {
            motor.step(1);
            ++currentposition;
          }
          if (currentposition == openPosition) {
            motorstate = 1;
            lcd.setCursor(10, 1);
            lcd.print(" ");
            lcd.setCursor(8, 1);
            lcd.print("O");
            String motorMessage = String("Curtains opened At ") + timestamp;
            U0println(motorMessage.c_str());
            state1 = 1;
          }
        }
        else {
          if (currentposition > closedPosition) {
            motor.step(-1);
            --currentposition;
          }
          if (currentposition == closedPosition) {
            motorstate = 0;
            lcd.setCursor(8, 1);
            lcd.print(" ");
            lcd.setCursor(10, 1);
            lcd.print("C");
            String motorMessage = String("Curtains closed At ") + timestamp;
            U0println(motorMessage.c_str());
            state1 = 1;
          }
        }
      }
      break;
    }

    case 3:
      if (state != laststate) {
        U0println("ERROR State");
        *port_h |=  (0x01 << 6); // Red
        *port_h &= ~(0x01 << 5); // Yellow
        *port_h &= ~(0x01 << 4); // Green
        *port_h &= ~(0x01 << 3); // Blue
        lastADCreading = millis() - ADCIntervalsMs;
        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print("Error; Press");
        lcd.setCursor(0, 1);
        lcd.print("Restart Button");
        String ERRORtimemessage = String("An Error has occured At ") + timestamp + " Please Fix the sensor and press the restart button. ";
        U0println(ERRORtimemessage.c_str());
      }
      break;
  }
  laststate = state;
  //ADC IDLE READING LOGIC
  if (state == 1) {
    unsigned long currentMs = millis();



    if (currentMs - lastADCreading >= ADCIntervalsMs) {
      lastADCreading = currentMs;
      lcd.clear();

      unsigned int reading = adc_read(0);
      lcd.setCursor(0, 0);
      lcd.print("Sensor Val:");
      
      lcd.setCursor(12, 0);
      lcd.print(reading);

      lcd.setCursor(0, 1);
      lcd.print(time);

      lcd.setCursor(12, 1);
      lcd.print("Idle");


      if (reading >= 1000) {
        U0putchar((reading / 1000) + '0');
        
      }
      if (reading >= 100) {
        U0putchar(((reading / 100) % 10) + '0');
        
      }
      if (reading >= 10) {
        U0putchar(((reading / 10) % 10) + '0');
        
      }
      U0putchar((reading % 10) + '0');
      U0putchar(' ');
      U0println(timestamp.c_str());

      if (reading == 0 || reading == 1023) {
        state1 = 3;
      }
      else if (reading >= 200 && reading <= 990) {
        requestedMotorState = 1;
        if (currentposition != openPosition) {
          state1 = 2;
        }
      }
      else {
        requestedMotorState = 0;
        if (currentposition != closedPosition) {
          state1 = 2;
        }
      }
    
    }
  }
  //RESET Button Logic
 if (state == 3)
  {
    //Reset Button Logic Pin 40
    if((*pin_g & 0x02)==0) {
      my_delay(100);
      String ERRORmessage = String("Reset button Pressed ") + "At " + timestamp;
      U0println(ERRORmessage.c_str());
      while((*pin_g & 0x02)==0){
        my_delay(50);
      }
      state1 = 1;
    }
    
    }


    //On button Logic pin 39 
    if (state == 0 && (*pin_g & 0x04) == 0) {
      my_delay(100);
      String Onmessage = String("On/IDLE button Pressed ") + "At " + timestamp;
      U0println(Onmessage.c_str());
      while((*pin_g & 0x04)==0){
        my_delay(50);
      }
      state1 = 1;
    }

  
}
void setup_timer_regs()
{
  *myTCCR1B = 0;
  *myTCCR1A = 0;
  *myTCCR1C = 0;
  *myTIMSK1 &= ~(1 << 0);  // Leave the overflow interrupt disabled until there is a handler.
  *myTIFR1 = (1 << 0);    // Clear any pending overflow flag.
}

void adc_init() //write your code after each commented line and follow the instruction 
{
  // setup the A register
 // set bit 7 to 1 to enable the ADC 
  *my_ADCSRA |= (1 << 7); 
 // clear bit 5 to 0 to disable the ADC trigger mode
  *my_ADCSRA &=~(1 << 5); 
 // clear bit 3 to 0 to disable the ADC interrupt 
  *my_ADCSRA &=~(1 << 3); 
 // clear bit 0-2 to 0 to set prescaler selection to slow reading
  // Set ADPS2:0 to 111 for a 128× divider: 16 MHz / 128 = 125 kHz.
  *my_ADCSRA |= (1 << 2) | (1 << 1) | (1 << 0);
  // setup the B register
  // clear bit 3 to 0 to reset the channel and gain bits
  *my_ADCSRB &=~(1 << 3); 
 // clear bit 2-0 to 0 to set free running mode
  *my_ADCSRB &=~(1 << 2); 
  *my_ADCSRB &=~(1 << 1);
  *my_ADCSRB &=~(1 << 0);
  // setup the MUX Register
 // clear bit 7 to 0 for AVCC analog reference
  // *my_ADMUX &= (0 << REFS1);
  *my_ADMUX &=~(1 << 7);
  // set bit 6 to 1 for AVCC analog reference
  // *my_ADMUX |= (1 << REFS0);
  *my_ADMUX |= (1 << 6);
  // clear bit 5 to 0 for right adjust result
  *my_ADMUX &=~(1 << 5);
  // clear bit 4-0 to 0 to reset the channel and gain bits
  *my_ADMUX &=~(1 << 4);
  *my_ADMUX &=~(1 << 3);
  *my_ADMUX &=~(1 << 2);
  *my_ADMUX &=~(1 << 1);
  *my_ADMUX &=~(1 << 0);
}
unsigned int adc_read(unsigned char adc_channel_num) //work with channel 0
{
  // clear the channel selection bits (MUX 4:0)
  //  *my_ADMUX = (*my_ADMUX & 0xE0) | (channel & 0x1F); 
 *my_ADMUX &= 0b11100000; 

  // clear the channel selection bits (MUX 5) hint: it's not in the ADMUX register
  *my_ADCSRB &=~(1 << 5);
 
  // set the channel selection bits for channel 0
  *my_ADMUX += adc_channel_num;
  // *my_ADMUX &= 0b11110000;

  // set bit 6 of ADCSRA to 1 to start a conversion
  *my_ADCSRA |= (1 << 6);

  // wait for the conversion to complete
  while((*my_ADCSRA & 0x40) != 0);
  // return the result in the ADC data register and format the data based on right justification (check the lecture slide)
  unsigned int val = (*my_ADC_DATA & 0x03FF);
  return val;
}

void U0init(int U0baud)
{
 unsigned long FCPU = 16000000;
 unsigned int tbaud;
 tbaud = (FCPU / 16 / U0baud - 1);
 // Same as (FCPU / (16 * U0baud)) - 1;
 *myUCSR0A = 0x20;
 *myUCSR0B = 0x08;  // Enable UART transmit for status messages.
 *myUCSR0C = 0x06;
 *myUBRR0  = tbaud;
}
void U0putchar(unsigned char U0pdata)
{
  while((*myUCSR0A & TBE)==0);
  *myUDR0 = U0pdata;
}

void U0println(const char* message)
{
  while (*message != '\0')
  {
    U0putchar(*message++);
  }
  U0putchar('\r');
  U0putchar('\n');
}
//Delay
void my_delay(unsigned int milliseconds)
{
  // At 16 MHz with a /8 prescaler, 2,000 ticks take 1 ms.
  const unsigned int ticks = 2000;
  const unsigned int preload = 65536UL - ticks;

  while (milliseconds > 0) {
    *myTCCR3B = 0;
    *myTCNT3H = preload >> 8;
    *myTCNT3L = preload & 0xFF;
    *myTIFR3 = 1;       // Clear any old overflow flag.
    *myTCCR3B = 0x02;   // Start Timer3 in normal mode with a /8 prescaler.
    while ((*myTIFR3 & 1) == 0) {
    }
    *myTCCR3B = 0;
    *myTIFR3 = 1;
    --milliseconds;
  }
}
//Motor
void Motor(int targetposition){
  int steps = targetposition - currentposition;
  motor.step(steps);
  currentposition = targetposition;
}