#include <Servo.h>
#include <AFMotor.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// Servo and ultrasonic sensor setup
Servo sonarServo; 
#define SERVO_PIN 10
#define TRIG_PIN A0
#define ECHO_PIN A1
#define MAX_DISTANCE 200
#define MAX_SPEED 120

// DS18B20 Temperature Sensor Setup
#define ONE_WIRE_BUS 2
OneWire oneWire(ONE_WIRE_BUS);  
DallasTemperature sensors(&oneWire);

// Turbidity Sensor Setup
#define TURBIDITY_PIN A2

// I2C LCD Setup
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Navigation motors (M3 and M4)
AF_DCMotor motorLeft(3, MOTOR34_1KHZ);
AF_DCMotor motorRight(4, MOTOR34_1KHZ);

// Conveyor belt motors (M1 and M2)
AF_DCMotor conveyorMotor1(1, MOTOR12_1KHZ);  
AF_DCMotor conveyorMotor2(2, MOTOR12_1KHZ);  

int servoPos = 90;  //center positioning
bool sweepingForward = true;
#define SERVO_MIN_ANGLE 25
#define SERVO_MAX_ANGLE 155
#define SERVO_STEP 2  
#define SERVO_DELAY 100  

// Navigation state
bool isNavigating = false;
bool obstacleDetected = false;
int obstacleThreshold = 25;

unsigned long lastSensorRead = 0;
unsigned long lastServoMove = 0;
unsigned long lastDebugPrint = 0;
const unsigned long SENSOR_INTERVAL = 10000; // 10 seconds


#define CONVEYOR_SPEED 150

bool servoEnabled = true;

float mapTurbidity(float voltage) {
  if (voltage >= 4.5) return 0;       
  else if (voltage >= 4.0) return 5;  
  else if (voltage >= 3.5) return 15; 
  else if (voltage >= 3.0) return 30; 
  else if (voltage >= 2.5) return 50; 
  else return 100; 
}

String determineWaterClarity(float voltage) {
  if (voltage >= 4.5) {
    return "CLEAR - Safe for use";
  } else if (voltage >= 4.0) {
    return ""SLIGHTLY CLOUDY - Acceptable";
  } else if (voltage >= 3.5) {
    return "MODERATELY TURBID - Needs filtration.";
  } else if (voltage >= 3.0) {
    return "TURBID - Not for drinking";
  } else {
    return "VERY TURBID - Contaminated";
  }
}

void setup() {
  Serial.begin(9600); 
  
  // Initialize DS18B20
  sensors.begin();
  
  // Initialize LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  
  // Displaying startup message on LCD
  lcd.setCursor(0,0);
  lcd.print("Water Robot");
  lcd.setCursor(0,1);
  lcd.print("Starting...");
  delay(2000);
  
  // Initializing ultrasonic sensor pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  
  // Initializing all motors to stopped state 
  motorLeft.run(RELEASE);
  motorRight.run(RELEASE);
  conveyorMotor1.run(RELEASE);
  conveyorMotor2.run(RELEASE);
  
  Serial.println("Initializing servo...");
  sonarServo.attach(SERVO_PIN);
  delay(1000);  // Giving servo time to attach
  
  Serial.println("Testing servo movement...");
  sonarServo.write(90);
  delay(1000);
  sonarServo.write(45);
  delay(1000);
  sonarServo.write(135);
  delay(1000);
  sonarServo.write(servoPos);  // Move to starting position
  delay(1000);
  
  
  //conveyor belts
  Serial.println("Starting conveyor belts...");
  conveyorMotor1.setSpeed(CONVEYOR_SPEED);
  conveyorMotor2.setSpeed(CONVEYOR_SPEED);
  conveyorMotor1.run(FORWARD);
  conveyorMotor2.run(FORWARD);
  
  Serial.println("Water Navigation Trash Collection Robot Started");
  Serial.println("Continuous servo sweep activated");
  
  isNavigating = true;
  lastSensorRead = millis();
  lastServoMove = millis();
  lastDebugPrint = millis();
}

void loop() {
  // Reading sensors every 10 seconds
  if (millis() - lastSensorRead >= SENSOR_INTERVAL) {
    readAndDisplaySensors();
    lastSensorRead = millis();
  }
  
  if (servoEnabled) {
    continuousServoSweep();
  }
  
  // Get distance reading
  int distance = readPing();
  
  if (millis() - lastDebugPrint >= 2000) { // Every 2 seconds
    Serial.print("Servo Pos: ");
    Serial.print(servoPos);
    Serial.print(", Distance: ");
    Serial.print(distance);
    Serial.print(", Enabled: ");
    Serial.print(servoEnabled);
    Serial.print(", Navigating: ");
    Serial.println(isNavigating);
    lastDebugPrint = millis();
  }
  
  // Obstacle detection only when looking forward
  if (servoPos >= 85 && servoPos <= 95) {
    if (distance <= obstacleThreshold) {
      if (obstacleDetected) {
        Serial.println("NEW OBSTACLE DETECTED - Analyzing");
        obstacleDetected = true;
        isNavigating = false;
        stopMotors();
        delay(500);
        analyzeEnvironment();
      }
    } else {
      if (!obstacleDetected) {
        Serial.println("PATH CLEARED - Resuming navigation");
        obstacleDetected = false;
      }
      isNavigating = true;
    }
  }
  
  // Move forward if navigating and no obstacle
  if (isNavigating && !obstacleDetected) {
    moveForward();
  }
  
  delay(50); 
}

void continuousServoSweep() {
  if (millis() - lastServoMove >= SERVO_DELAY) {
    
    if (sweepingForward) {
      servoPos += SERVO_STEP;
      if (servoPos >= SERVO_MAX_ANGLE) {
        servoPos = SERVO_MAX_ANGLE;
        sweepingForward = false;
        Serial.println("Servo reached MAX, reversing");
      }
    } else {
      servoPos -= SERVO_STEP;
      if (servoPos <= SERVO_MIN_ANGLE) {
        servoPos = SERVO_MIN_ANGLE;
        sweepingForward = true;
        Serial.println("Servo reached MIN, reversing");
      }
    }
    

    sonarServo.write(servoPos);
    lastServoMove = millis();
  }
}

void analyzeEnvironment() {
  Serial.println("=== ANALYZING ENVIRONMENT ===");
  
  // DISABLE servo sweep during analysis
  servoEnabled = false;
  
  stopMotors();
  delay(1000);  
  
  Serial.println("Checking LEFT...");
  sonarServo.write(140);
  delay(1500);  
  int leftDistance = readPing();
  Serial.print("Left Distance: ");
  Serial.println(leftDistance);
  
  Serial.println("Checking RIGHT...");
  sonarServo.write(40);
  delay(1500);
  int rightDistance = readPing();
  Serial.print("Right Distance: ");
  Serial.println(rightDistance);
  
  Serial.println("Returning to CENTER...");
  sonarServo.write(90);
  delay(1500);
  
  
  if (leftDistance > obstacleThreshold && rightDistance > obstacleThreshold) {
    if (leftDistance >= rightDistance) {
      Serial.println("DECISION: Turn LEFT (more space)");
      turnLeft();
    } else {
      Serial.println("DECISION: Turn RIGHT (more space)");
      turnRight();
    }
  } else if (leftDistance > obstacleThreshold) {
    Serial.println("DECISION: Turn LEFT (only left clear)");
    turnLeft();
  } else if (rightDistance > obstacleThreshold) {
    Serial.println("DECISION: Turn RIGHT (only right clear)");
    turnRight();
  } else {
    Serial.println("DECISION: REVERSE and turn");
    moveBackward();
    delay(1500);
    turnLeft();
  }
  
  
  servoPos = 90;
  sweepingForward = true;
  obstacleDetected = false;
  isNavigating = true;
  servoEnabled = true;  

}


void readAndDisplaySensors() {
  sensors.requestTemperatures();
  float tempC = sensors.getTempCByIndex(0);
  
  int sensorValue = analogRead(TURBIDITY_PIN);
  float voltage = sensorValue * (5.0 / 1024.0);
  float turbidity = mapTurbidity(voltage);
  String waterStatus = determineWaterClarity(voltage);

  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Turb:");
  lcd.print(turbidity,1);
  lcd.print(" NTU");

  lcd.setCursor(0,1);
  if(tempC == -127.00 || tempC == 85.00) {
    lcd.print("Temp: ERROR");
  } else {
    lcd.print("Temp:");
    lcd.print(tempC,1);
    lcd.print((char)223);
    lcd.print("C");
  }

  Serial.println("=== SENSOR READINGS ===");
  Serial.print("Temperature: "); 
  Serial.print(tempC); 
  Serial.println("°C");Serial.print("Turbidity Voltage: "); Serial.print(voltage, 2);
  Serial.print(" V, Level: "); Serial.print(turbidity);
  Serial.print(" NTU, Status: "); 
  Serial.println(waterStatus);
  Serial.println("=======================");
}

int readPing() {
  long duration;
  int distance;
  
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  
  duration = pulseIn(ECHO_PIN, HIGH, 30000);  
  
  if (duration == 0) {
    distance = MAX_DISTANCE;  
  } else {
    distance = duration * 0.034 / 2;
  }
  
  if (distance > MAX_DISTANCE) {
    distance = MAX_DISTANCE;
  }
  
  return distance;
}

void moveForward() {
  motorLeft.run(FORWARD);
  motorRight.run(FORWARD);
  motorLeft.setSpeed(MAX_SPEED);
  motorRight.setSpeed(MAX_SPEED);
}

void moveBackward() {
  motorLeft.run(BACKWARD);
  motorRight.run(BACKWARD);
  motorLeft.setSpeed(MAX_SPEED);
  motorRight.setSpeed(MAX_SPEED);
}

void turnLeft() {
  Serial.println("Executing LEFT turn...");
  motorLeft.run(BACKWARD);
  motorRight.run(FORWARD); 
  motorLeft.setSpeed(MAX_SPEED);
  motorRight.setSpeed(MAX_SPEED);
  delay(1200);
  stopMotors();
  delay(500);
}

void turnRight() {
  Serial.println("Executing RIGHT turn...");
  motorLeft.run(FORWARD);
  motorRight.run(BACKWARD); 
  motorLeft.setSpeed(MAX_SPEED);
  motorRight.setSpeed(MAX_SPEED);
  delay(1200);
  stopMotors();
  delay(500);
}

void stopMotors() {
  motorLeft.run(RELEASE);
  motorRight.run(RELEASE);
  // Conveyor belts continue running
}
