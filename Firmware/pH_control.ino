#include <Arduino.h>
#include <WiFi.h>
#include <ThingSpeak.h>
#include <Wire.h>                       //enable I2C.
#include <Ezo_i2c.h>                    //include the EZO I2C library
#include <Ezo_i2c_util.h>               //I2C  initiation and declaration for pH sensor 
#define pH_I2C_ADDRESS 99               //default I2C ID number for EZO pH Circuit.
#define ACIDPUMP_I2C_ADDRESS 103        //default I2C ID number for EZO-PMP Embedded Dosing Pump.
#define BASEPUMP_I2C_ADDRESS 101        //default I2C ID number for EZO-PMP Embedded Dosing Pump.

char computerdata[20] = "r";           //we make a 20 byte character array to hold incoming data from a pc/mac/other.
byte received_from_computer = 1; //we need to know how many characters have been received.
byte code = 0;                   //used to hold the I2C response code.
char ph_data[32];                //we make a 32 byte character array to hold incoming data from the pH circuit.
byte in_char = 0;                //used as a 1 byte buffer to store inbound bytes from the pH Circuit.
byte i = 0;                      //counter used for ph_data array.
//int time = 815;                 //used to change the delay needed depending on the command sent to the EZO Class pH Circuit.
float ph_float;                  //float var used to hold the float value of the pH.

//wifi initiation
const char* ssid = "IPGOneX"; //IPGOneX //Galaxy A15 7591
const char* password = "grppa000"; //grppa000 //12345678
WiFiClient client;

//Thingspeak initiation
#define CHANNEL_ID 2908759
#define CHANNEL_WRITEAPI_KEY "YP1VL844P7359IVG"
unsigned int fieldnumber1 = 1;
unsigned int fieldnumber2 = 2;
unsigned int fieldnumber3 = 3;

int count = 0;
const int numReadings = 10; //5//10
unsigned long lastRead = 0;
const unsigned long readinterval = 60000; //6mins// 3mins
const unsigned long loopduration = 3600000;//1800000; --30min// 10 mins=600000;// 1 hour = 3,600,000 ms 3600000;
float pHdata;
float data[numReadings];
float sum = 0;
float average = 0;
unsigned long startloop = 0;

unsigned long previousMillis = 0;
const int totalIntervals = 3;
int intervalCount = 0;
//const unsigned long pumpduration = 300000; //5minutes =5*60,000
float pH_upper_reference = 5.85;

//PID Declarartion
float e0=0; 
float e1=0;
float e2=0;
float reference = 5.5;
float Kp = 0.9;
float Ki = 0.68;
float Kd = 0;
int h = 600000;  
int Ti;
int Td;
//float data;
float feedback;
float delta;
float deltau;
float deltau_pre = 0;
float pumpb;
int pump_base;
int pump_satbase = 3;
float Base_pH = 0.1; //when pH level decreases, add base(KOH-Pottasium Hydroxide)
float Base_ml = 1;
float pumpa;
int pump_acid;
int pump_satacid = 4;
int act_pump = 0;
float Acid_pH = 0.3; //when pH level increases, add acid(HNO3-Nitric acid)  
float Acid_ml = 1; //slope is negative

void setup()                     //hardware initialization.
{
  Serial.begin(9600);           //enable serial port.
  Wire.begin();                 //enable I2C port.
  delay(10);
  
  //We start by connecting to a WiFi network
  Serial.print("Connecting to ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) 
    {
      delay(100);
      Serial.print(".");
    }
  Serial.println("WiFi connected");
  Serial.println("IP address: ");
  Serial.println(WiFi.localIP());
  delay(50);

  //-----Thingspeak initiation-------
  ThingSpeak.begin(client);    //initialize thingspeak library 
  delay(100);

  startloop = millis();
  Serial.println("Starting 1-hour loop...");
}

//I2C  initiation and declaration for I2C pump // If pH level increase, add acid to reduce pH 
void send_cmd2 (const char* cmd) // (string command)
{
  Wire.beginTransmission(ACIDPUMP_I2C_ADDRESS);
  Wire.write((const uint8_t*)cmd, strlen(cmd));
  Wire.endTransmission();
  waitfordelay(300);
}

//I2C  initiation and declaration for I2C pump // If pH level decrease, add base to increase pH 
void send_cmd (const char* cmdd) // (string command)
{
  Wire.beginTransmission(BASEPUMP_I2C_ADDRESS);
  Wire.write((const uint8_t*)cmdd, strlen(cmdd));
  Wire.endTransmission();
  waitfordelay(300);
}

void loop() 
{    //the main loop.
    unsigned long currenttime = millis();
    if (currenttime - lastRead >= readinterval) 
    { 
      lastRead = currenttime;
      pHdata = read_pH();       
      if(currenttime - startloop >= loopduration -(numReadings*readinterval))
      {
        data[count] = pHdata;
        count++;
        Serial.println("Average reading started to run:");
        deltau = 0;
        feedback = 0;
        average = 0;
        Serial.print("E0 at beginning of cycle: "); Serial.println(e0); 
        Serial.print("E1 at beginning of cycle: "); Serial.println(e1);
        Serial.print("E2 at beginning of cycle: "); Serial.println(e2);
        if (count >= numReadings)
        {
          sum = 0;
          for (int j = 0; j < numReadings; j++) 
          {
            sum += data[j];
          }
          average = sum / numReadings;
          Serial.print("Average of last 10 readings: ");
          Serial.println(average);
          ThingSpeak.writeField(CHANNEL_ID, 3, average, CHANNEL_WRITEAPI_KEY);
          waitfordelay(15000);
          count=0;
          startloop = currenttime; 
        //PID
          feedback = average;  
          e0 = reference - feedback;
              Serial.print("E0 at instant: ");
              Serial.println(e0);
              Serial.print("E1 at instant: ");
              Serial.println(e1);
              Serial.print("E2 at instant: ");
              Serial.println(e2);
          Ti = Kp*h/Ki;
          Td = Kd*h/Kp;
          delta =  Kp*(e0-e1) + (Kp*h/Ti)*e0 + (Kp*Td/h)*(e0-(2*e1)+e2); 
          deltau = delta + deltau_pre;
          e2 = e1;
          e1 = e0;
          e0 = 0;
          deltau_pre = deltau;
          Serial.print("PID actual output: ");
          Serial.println(deltau_pre);
           Serial.print("Final PID output: ");
           Serial.println(deltau, 3);
           Serial.print("E0 at end of cycle: ");
           Serial.println(e0);
           Serial.print("E1 at end of cycle: ");
           Serial.println(e1);
           Serial.print("E2 at end of cycle: ");
           Serial.println(e2);

          if(deltau<0 && feedback>=5.7) //When pH is higher than reference, add acid
          { 
            pumpa = deltau/Acid_pH*Acid_ml;
            Serial.print("Acid to add_in_float: ");
            Serial.println(pumpa);
            int pump_acid = int(pumpa);
            Serial.print("Acid to pump in ml: ");
            Serial.println(pump_acid);
            char acid_command[10];
            snprintf(acid_command, sizeof(acid_command), "D,%d", pump_acid);
            if(pump_acid <= 4)
            {
              Serial.println("Pumping the required output"); 
              send_cmd2(acid_command);   
              ThingSpeak.writeField(CHANNEL_ID, 1, pump_acid, CHANNEL_WRITEAPI_KEY);
              waitfordelay(15000);
            }
            else 
            {
              Serial.println("The acid to pupmp is higher than saturation value, so pumping only 4 ml ");
              char acidsat_command[10];
              snprintf(acidsat_command, sizeof(acidsat_command), "D,%d", pump_satacid);
              send_cmd2(acidsat_command);
              ThingSpeak.writeField(CHANNEL_ID, 1, pump_satacid, CHANNEL_WRITEAPI_KEY);
              waitfordelay(15000);  
              Serial.println("Pumped 4ml");
            }
          pumpa = 0;
          pump_acid = 0;
          deltau = 0;  
          }
          if(deltau>0 && feedback<=5.3) //When pH is lower than reference, add base
          { 
            pumpb = deltau/Base_pH*Base_ml;
            Serial.print("Base to add_in_float: ");
            Serial.println(pumpb);
            int pump_base = int(pumpb);
            Serial.print("Base to pump in ml: ");
            Serial.println(pump_base);
            char base_command[10];
            snprintf(base_command, sizeof(base_command), "D,%d", pump_base);
            if(pump_base <= 3)
            {
              Serial.println("Pumping the required output"); 
              send_cmd(base_command);   
              ThingSpeak.writeField(CHANNEL_ID, 2, pump_base, CHANNEL_WRITEAPI_KEY);
              waitfordelay(15000);
            }
            else 
            {
              Serial.println("The Base to pupmp is higher than saturation value, so pumping only 3 ml ");
              char basesat_command[10];
              snprintf(basesat_command, sizeof(basesat_command), "D,%d", pump_satbase);
              send_cmd(basesat_command);
              ThingSpeak.writeField(CHANNEL_ID, 2, pump_satbase, CHANNEL_WRITEAPI_KEY);
              waitfordelay(15000);  
              Serial.println("Pumped 3ml");
            }
          deltau = 0;
          pumpb = 0;  
          pump_base = 0;
          }    
        }
      }
    }  
}
  
float read_pH()
{
    Wire.beginTransmission(pH_I2C_ADDRESS);                              //call the circuit by its ID number.
    Wire.write((uint8_t*)computerdata, received_from_computer);  //transmit the command that was sent through the serial port.
    Wire.endTransmission(); 

    if (strcmp(computerdata, "r") == 0) 
    {  	                                  //if the command that has been sent is NOT the sleep command, wait the correct amount of time and request data.
                                                                                  //if it is the sleep command, we do nothing. Issuing a sleep command and then requesting data will wake the circuit.
      delay(815);								                                                //wait the correct amount of time for the circuit to complete its instruction.

      Wire.requestFrom(pH_I2C_ADDRESS, 32, 1); 		                                      //call the circuit and request 32 bytes (this may be more than we need)
      code = Wire.read();               		                                      //the first byte is the response code, we read this separately.

      switch (code) 
      {							          //switch case based on what the response code is.
        case 1:                         		//decimal 1.
          Serial.println("Success");    		//means the command was successful.
          break;                        		//exits the switch case.

        case 2:                         		//decimal 2.
          Serial.println("Failed");     		//means the command has failed.
          break;                        		//exits the switch case.

        case 254:                       		//decimal 254.
          Serial.println("Pending");    		//means the command has not yet been finished calculating.
          break;                        		//exits the switch case.

        case 255:                       		//decimal 255.
          Serial.println("No Data");    		//means there is no further data to send.
          break;                        		//exits the switch case.
      }

      while (Wire.available())  //are there bytes to receive.
      {         		
        in_char = Wire.read();           		//receive a byte.
        ph_data[i] = in_char;					      //load this byte into our array.
        i += 1;                          		//incur the counter for the array element.
        if (in_char == 0) 
        {              		//if we see that we have been sent a null command.
          i = 0;                         		//reset the counter i to 0.
          break;                         		//exit the while loop.
        }
      }
      Serial.println(ph_data);          		//print the data.
      ph_float=atof(ph_data);
      return ph_float;
    }
}

void waitfordelay(unsigned long time_ms)
{
  unsigned long start = millis();
  while (millis() - start < time_ms) 
  {
    delay(1); // Allow WiFi and RTOS to run
  }
  return;
}
