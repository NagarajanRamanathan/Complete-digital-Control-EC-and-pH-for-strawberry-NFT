//This is basic PI controller - Kp, Ki values are fixed and suitable only for Yamasaki solution and mixer tank capacity of 4 liters
//Calibrate this value when you are changing the liquid and tank capacity.
//Yamasaki used in our experiment consist of two solutions A and B; 
//While mixing, equal amount of solutions from each tank has to be pumped, thats why divided by 2 is used in line 245 

#include <Arduino.h>
#include <SoftwareSerial.h> //Include the library
SoftwareSerial mySerial(20, 21); // RX, TX //44, 43-esp32s3

//Thingspeak initiation
#include <ThingSpeak.h>
#define CHANNEL_ID 2808486
#define CHANNEL_WRITEAPI_KEY "Q73SN3IX5I603K2Y"
unsigned int fieldnumber3 = 3;
unsigned int fieldnumber6 = 6;
unsigned int fieldnumber7 = 7;


//wifi initiation
#include <WiFi.h>
const char* ssid = "xxxxxx"; //Enter your user id
const char* password = "xxxxx"; //Enter the corresponding password
WiFiClient client;

//I2C declaration for Atlas EC device 
#include <Wire.h>
const byte i2c_device_address = 0x64;
const byte active_reg = 0x06;
const byte nra = 0x07;
const byte ec_register_MSB = 0x18;

//to take of 10 readings
  float sum = 0;
  int numReadings = 10;   // 20 readings * 1 min each = 20 min interval
  float average;
//To take readings for every 1 minute interval  
unsigned long lastRead = 0;
const unsigned long readinterval = 45000; //45 second and Thingspeak will take 15 second 

//Defining PID //PID Declarartion
float e0; 
float e1=0;
float e2=0;
float reference = 800;
float Kp = 0.55;
float Ki = 0.25;
float Kd = 0;
int h = 600000;  
int Ti;
int Td;
float data;
float feedback;
float delta;
float deltau;
float deltau_pre = 0;
float pumpf;
int pump;
float Base_EC = 80; 
float Base_ml = 10;

//I2C  initiation and declaration for I2C pump 
#include <Ezo_i2c.h>         //include the EZO I2C library
#include <Ezo_i2c_util.h>    //brings in common print statements
#define PUMP_I2C_ADDRESS 103        //Yellow pump Nutrient solution.
void send_cmd (const char* command) // (string command)
{
  Wire.beginTransmission(PUMP_I2C_ADDRESS);
  Wire.write((const uint8_t*)command, strlen(command));
  Wire.endTransmission();
} 
#define PUMP_ADDRESS 101        //Orange pump Nutrient solution
void send_cmd2 (const char* command2) // (string command)
{
  Wire.beginTransmission(PUMP_ADDRESS);
  Wire.write((const uint8_t*)command2, strlen(command2));
  Wire.endTransmission();
}

void setup() 
{
  //Serial.begin(9600);
  Serial.begin(115200);
  
  // set the data rate for the SoftwareSerial port Deionize water pump
  mySerial.begin(9600); //,SERIAL_8N1, RX_PIN, TX_PIN
  waitfordelay(100);

  Wire.begin();
  waitfordelay(1000);

  // Activate the EC OEM board
  Wire.beginTransmission(i2c_device_address);
  Wire.write(active_reg);
  Wire.write(0x01);
  Wire.endTransmission();
  waitfordelay(100);
  //We start by connecting to a WiFi network
  Serial.print("Connecting to ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) 
    {
      waitfordelay(100);
      Serial.print(".");
    }
  Serial.println("WiFi connected");
  Serial.println("IP address: ");
  Serial.println(WiFi.localIP());
  waitfordelay(500);
  
  //-----Thingspeak initiation-------
  ThingSpeak.begin(client);    //initialize thingspeak library 
  waitfordelay(2000); 
}

void loop() 
{
  // Your main code here (runs only if connected)
  deltau = 0;
  Serial.print("E0 at beginning of cycle: ");
  Serial.println(e0);
  Serial.print("E1 at beginning of cycle: ");
  Serial.println(e1);
  Serial.print("E2 at beginning of cycle: ");
  Serial.println(e2);
  for (int i = 0; i < numReadings; i++)
  {
    unsigned long currenttime = millis();
    waitfordelay(45000);
    if ((currenttime - lastRead) > readinterval) 
    {   
      lastRead = currenttime;  
      if (waitForNewReading(1000)) // wait for register to clear and Read EC only if new data is ready
      {  
        data = read_EC();
        ThingSpeak.writeField(CHANNEL_ID, 3, data, CHANNEL_WRITEAPI_KEY);
        waitfordelay(15000);
        // Clear the new reading flag (set NRA register to 0x00)
        Wire.beginTransmission(i2c_device_address);
        Wire.write(nra);
        Wire.write(0x00);
        Wire.endTransmission();
      }
    }    
  }
  feedback = data;
  PID();
}  

// Wait for the "new reading available" register to become 1
  bool waitForNewReading(unsigned long timeout_ms) 
  {
    byte new_reading_available = 0;
    unsigned long startTime = millis();
    while ((millis()-startTime)<timeout_ms)
    {
      Wire.beginTransmission(i2c_device_address);
      Wire.write(nra);
      Wire.endTransmission();
      if (Wire.requestFrom(i2c_device_address, (byte)1) == 1) 
      {
        new_reading_available = Wire.read();
        if (new_reading_available == 1) 
        {
          return true;
        }
      }
    waitfordelay(50); // Avoid flooding the bus
    }
  return false; // Timeout
  }
// Read 4 bytes of EC data and print it
float read_EC() 
{
  Wire.beginTransmission(i2c_device_address);
  Wire.write(ec_register_MSB); // Start at MSB
  Wire.endTransmission();
  waitfordelay(640);
  if (Wire.requestFrom(i2c_device_address, (byte)4) == 4) 
  {
    byte msb = Wire.read();    // 0x18
    byte high = Wire.read();   // 0x19
    byte low = Wire.read();    // 0x1A
    byte lsb = Wire.read();    // 0x1B
    uint32_t ec_raw = ((uint32_t)msb << 24) | ((uint32_t)high << 16) | ((uint32_t)low << 8) | (uint32_t)lsb;
    Serial.print("EC Raw: ");
    Serial.println(ec_raw);
    float ec_value = ec_raw / 100.0; // Adjust scale factor if needed
    Serial.print("EC: ");
    Serial.println(ec_value, 3);
    return ec_value;
    waitfordelay(500);
  } 
  else 
  {
    Serial.println("I2C Error: Failed to read all 4 EC bytes");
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

void PID()
{
  //PID
    Serial.print("The feedback EC Value: ");
    Serial.println(feedback);
    e0 = reference - feedback;
    Serial.print("E0 at instant: ");
    Serial.println(e0);
    Serial.print("E1 at instant: ");
    Serial.println(e1);
    Serial.print("E2 at instant: ");
    Serial.println(e2);
    Ti = Kp*h/Ki;
    Td = Kd*h/Kp;
    deltau =  Kp*(e0-e1) + (Kp*h/Ti)*e0 + (Kp*Td/h)*(e0-(2*e1)+e2); 
    e2 = e1;
    e1 = e0;
    //deltau_pre = deltau;
    //Serial.print("Direct PID output: ");
    //Serial.println(delta, 3);
    Serial.print("Final PID output: ");
    Serial.println(deltau, 3);
    Serial.print("E0 at end of cycle: ");
    Serial.println(e0);
    Serial.print("E1 at end of cycle: ");
    Serial.println(e1);
    Serial.print("E2 at end of cycle: ");
    Serial.println(e2);
    waitfordelay(10);
    
    if(deltau>0 & feedback<790) 
    {      
      pumpf = deltau/Base_EC*Base_ml;
      Serial.print("Total NS: ");
      Serial.println(pumpf);  
      int pump = int(pumpf / 2);//convert float to integer and 2 separate solutions are used
      Serial.print("NS to pump by each pump: ");
      Serial.println(pump); 
      char command[10];  //Format command string 
      snprintf(command, sizeof(command), "D,%d", pump);
      send_cmd(command);
      Serial.print("I2C yellow Pump working");  
      Serial.println(command);
      waitfordelay(500);
      send_cmd2(command); 
      Serial.print("I2C orange Pump working");  
      Serial.println(command);
      waitfordelay(500);
      ThingSpeak.writeField(CHANNEL_ID, 6, pump, CHANNEL_WRITEAPI_KEY);
      waitfordelay(15000);   
    } 
    if(deltau<0 & feedback>820)
    {
      int pump_Water = int(deltau*4.5);
      Serial.print("Deionize water to pump in ml: ");
      Serial.println(pump_Water);
      String comand = "D," + String(pump_Water) + "\r";
      mySerial.print(comand);
      waitfordelay(500);

      ThingSpeak.writeField(CHANNEL_ID, 7, pump_Water, CHANNEL_WRITEAPI_KEY);
      waitfordelay(15000);   
    }
  float data = 0; //this line added
}
