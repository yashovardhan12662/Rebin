#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_VL53L0X.h>
#include <ESP32Servo.h>
#include "HX711.h"
#include <DHT.h>

// ==========================================
// PIN DEFINITIONS
// ==========================================
#define HX711_DT       4
#define HX711_SCK      5
#define MQ135_PIN      6  // Analog input
#define CURRENT_PIN    7  // Analog input

// Default I2C (Wire) for VL53L0X
// SDA = 8, SCL = 9 

// Secondary I2C (Wire1) for OLED Display
#define OLED_SDA       16 
#define OLED_SCL       17 

#define DHT_PIN        10
#define TRIG_PIN       11
#define ECHO_PIN       12
#define SERVO_PIN      13
#define HEATER_RELAY   14
#define MOTOR_PWM      15

// ==========================================
// THRESHOLDS & CONSTANTS
// ==========================================
#define DHT_TYPE DHT11
const int   USER_DISTANCE_MM = 500;   // ToF distance to open lid
const float FOOD_WEIGHT_GRAMS = 50.0; // Weight spike to trigger cycle
const int   BIN_FULL_CM = 10;         // Ultrasonic distance indicating bin is full
const float MAX_TEMP_C = 37.0;        // Max safe temperature
const int   STALL_ADC_VALUE = 2800;   // Motor stall current threshold
const unsigned long HEAT_TIME = 20000;  // 20 seconds for testing (change to minutes)
const unsigned long GRIND_TIME = 10000; // 10 seconds for testing

// ==========================================
// OBJECTS
// ==========================================
// Create a secondary I2C bus for the OLED
TwoWire I2COLED = TwoWire(1); 

// Pass the secondary I2C bus (&I2COLED) to the display instead of &Wire
Adafruit_SSD1306 display(128, 64, &I2COLED, -1);
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
Servo lidServo;
HX711 scale;
DHT dht(DHT_PIN, DHT_TYPE);

// ==========================================
// GLOBAL VARIABLES
// ==========================================
enum SystemState { IDLE, LID_OPEN, HEATING, GRINDING, DONE, ERROR };
SystemState currentState = IDLE;

unsigned long processStartTime = 0;
unsigned long lastSensorReadTime = 0;

// Sensor Data Storage
float currentTemp = 0.0;
float currentHum = 0.0;
int currentGas = 0;
int motorCurrent = 0;
float currentWeight = 0.0;
float sonarDist = 0.0;
int tofDist = 9999;
bool isHeaterActive = false;

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);

  // Initialize Actuator Pins
  pinMode(HEATER_RELAY, OUTPUT);
  pinMode(MOTOR_PWM, OUTPUT);
  digitalWrite(HEATER_RELAY, LOW);
  analogWrite(MOTOR_PWM, 0);

  // Initialize Ultrasonic Pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Initialize Servo
  lidServo.setPeriodHertz(50);
  lidServo.attach(SERVO_PIN, 500, 2400);
  lidServo.write(0); // Lid closed

  // Initialize Sensors & Display
  dht.begin();
  
  // Start Default I2C for VL53L0X (Pins 8 & 9)
  Wire.begin(8, 9); 
  
  // Start Secondary I2C for OLED
  I2COLED.begin(OLED_SDA, OLED_SCL); 
  
  // Boot Display on the new bus
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
  } else {
    display.clearDisplay();
    updateDisplay("System Booting...");
  }

  // Boot VL53L0X on the default bus
  if (!lox.begin()) {
    Serial.println(F("Failed to boot VL53L0X"));
  }

  scale.begin(HX711_DT, HX711_SCK);
  scale.set_scale(2280.f); // Calibrate this value!
  scale.tare(); // Zero the scale

  delay(2000);
  updateDisplay("Ready.");
}

// ==========================================
// MAIN LOOP
// ==========================================
void loop() {
  // 1. Read all sensors every 1 second non-blocking
  if (millis() - lastSensorReadTime >= 1000) {
    readAllSensors();
    printTerminalData();
    lastSensorReadTime = millis();
  }

  // 2. State Machine Logic
  switch (currentState) {
    
    case IDLE:
      // If user approaches, open lid
      if (tofDist < USER_DISTANCE_MM && tofDist > 0) {
        lidServo.write(90); // Open lid
        updateDisplay("Lid Open.\nInsert Food.");
        currentState = LID_OPEN;
        delay(1000);
      }
      break;

    case LID_OPEN:
      // Trigger if weight increases OR ultrasonic senses object dropping
      if (currentWeight > FOOD_WEIGHT_GRAMS || (sonarDist > 0 && sonarDist < BIN_FULL_CM)) {
        updateDisplay("Food Detected!\nClosing Lid...");
        lidServo.write(0); // Close lid
        delay(2000);
        
        updateDisplay("Phase 1:\nHeating...");
        digitalWrite(HEATER_RELAY, HIGH);
        isHeaterActive = true;
        processStartTime = millis();
        currentState = HEATING;
      }
      break;

    case HEATING:
      // Thermostat Logic
      if (currentTemp > MAX_TEMP_C) {
        digitalWrite(HEATER_RELAY, LOW);
        isHeaterActive = false;
      } else if (currentTemp < (MAX_TEMP_C - 2.0)) { 
        // Turn back on if it drops 2 degrees below max
        digitalWrite(HEATER_RELAY, HIGH);
        isHeaterActive = true;
      }

      // Check if heating phase time is up
      if (millis() - processStartTime >= HEAT_TIME) {
        digitalWrite(HEATER_RELAY, LOW); 
        isHeaterActive = false;
        
        updateDisplay("Phase 2:\nGrinding...");
        analogWrite(MOTOR_PWM, 150); // Spin up motor (PWM 0-255)
        processStartTime = millis();
        currentState = GRINDING;
      }
      break;

    case GRINDING:
      // Stall detection (Ignore first 1.5 seconds for motor inrush current)
      if (millis() - processStartTime > 1500) {
        if (motorCurrent > STALL_ADC_VALUE) { 
          analogWrite(MOTOR_PWM, 0); // E-STOP Motor
          digitalWrite(HEATER_RELAY, LOW);
          updateDisplay("ERROR:\nMotor Jammed!");
          currentState = ERROR;
          break; 
        }
      }

      // Check if grinding time is up
      if (millis() - processStartTime >= GRIND_TIME) {
        analogWrite(MOTOR_PWM, 0); // Turn off motor
        updateDisplay("Process Complete!");
        currentState = DONE;
        processStartTime = millis();
      }
      break;

    case DONE:
      if (millis() - processStartTime >= 5000) {
        scale.tare(); // Zero the scale for the next batch
        updateDisplay("Ready.");
        currentState = IDLE;
      }
      break;

    case ERROR:
      // System halted. Requires physical reset.
      break;
  }
}

// ==========================================
// HELPER FUNCTIONS
// ==========================================

void readAllSensors() {
  // DHT11
  currentTemp = dht.readTemperature();
  currentHum = dht.readHumidity();
  if (isnan(currentTemp)) currentTemp = 0.0;
  
  // Analog Sensors
  currentGas = analogRead(MQ135_PIN);
  motorCurrent = analogRead(CURRENT_PIN);
  
  // Load Cell
  if (scale.is_ready()) {
    currentWeight = scale.get_units(1); // Quick single reading
  }
  
  // VL53L0X ToF
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);
  if (measure.RangeStatus != 4) {
    tofDist = measure.RangeMilliMeter;
  } else {
    tofDist = 9999; // Out of range
  }

  // US-100 Ultrasonic
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30ms timeout
  sonarDist = duration * 0.034 / 2;
}

void printTerminalData() {
  Serial.println("====================================");
  Serial.print("State: "); Serial.println(getStateString(currentState));
  Serial.print("User Dist (ToF):  "); Serial.print(tofDist); Serial.println(" mm");
  Serial.print("Bin Level (Sonar): "); Serial.print(sonarDist); Serial.println(" cm");
  Serial.print("Weight (HX711):   "); Serial.print(currentWeight); Serial.println(" g");
  Serial.print("Temp (DHT11):     "); Serial.print(currentTemp); Serial.println(" C");
  Serial.print("Fumes (MQ135):    "); Serial.println(currentGas);
  Serial.print("Motor Cur (ADC):  "); Serial.println(motorCurrent);
  Serial.print("Heater Status:    "); Serial.println(isHeaterActive ? "ON" : "OFF");
  Serial.println("====================================");
}

void updateDisplay(String message) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(0, 16);
  display.print(message);
  display.display();
}

String getStateString(SystemState state) {
  switch (state) {
    case IDLE: return "IDLE";
    case LID_OPEN: return "LID_OPEN";
    case HEATING: return "HEATING";
    case GRINDING: return "GRINDING";
    case DONE: return "DONE";
    case ERROR: return "ERROR";
    default: return "UNKNOWN";
  }
}