#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_NeoPixel.h>

// --- LED CONFIGURATION ---
#define RGB_PIN     38
#define RGB_PWR_PIN 39

#define LED_PC_PIN  10 
#define LED_PCA_PIN 11 
#define LED_ACT_PIN 12 

Adafruit_NeoPixel rgb(1, RGB_PIN, NEO_GRB + NEO_KHZ800);

// --- SERVO CONFIGURATION ---
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
int servoMinUs[] = {345, 500, 345, 345, 500};   
int servoMaxUs[] = {2500, 2500, 2500, 2500, 2400};

// --- STATE VARIABLES ---
float currentUs[5], targetUs[5], startUs[5];
unsigned long startTime = 0, moveDuration = 0;
bool isMoving = false;
unsigned long lastBlink = 0;
bool ledActState = false;
unsigned long lastI2cCheck = 0;

void setLed(uint8_t r, uint8_t g, uint8_t b) {
  rgb.setPixelColor(0, rgb.Color(r, g, b));
  rgb.show();
}

void setup() {
  pinMode(LED_PC_PIN, OUTPUT);
  pinMode(LED_PCA_PIN, OUTPUT);
  pinMode(LED_ACT_PIN, OUTPUT);

  pinMode(RGB_PWR_PIN, OUTPUT);
  digitalWrite(RGB_PWR_PIN, HIGH);
  rgb.begin();
  rgb.setBrightness(50);
  setLed(0, 0, 255); // Blue: Standby

  Serial.begin(115200);
  Serial.setTimeout(50); 
  
  Wire.begin(8, 9); 
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() == 0) {
    digitalWrite(LED_PCA_PIN, HIGH); 
  } else {
    digitalWrite(LED_PCA_PIN, LOW);  
    Serial.println("ERR: PCA9685 I2C connection failed!");
  }

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  // Initial position
  for (int i = 0; i < 5; i++) {
    currentUs[i] = map(0, -90, 90, servoMinUs[i], servoMaxUs[i]);
    targetUs[i] = currentUs[i];
    pwm.writeMicroseconds(i, currentUs[i]);
  }
}

void loop() {
  // --- 1. STATUS LEDS ---
  if (Serial) {
    digitalWrite(LED_PC_PIN, HIGH); 
  } else {
    digitalWrite(LED_PC_PIN, LOW);  
  }

  if (millis() - lastBlink >= 500) {
    ledActState = !ledActState;
    digitalWrite(LED_ACT_PIN, ledActState);
    lastBlink = millis();
  }

  // --- I2C HEALTH CHECK ---
  if (millis() - lastI2cCheck >= 2000) {
    lastI2cCheck = millis();
    Wire.beginTransmission(0x40);
    if (Wire.endTransmission() != 0) {
      digitalWrite(LED_PCA_PIN, LOW);
      Serial.println("ERR: PCA9685 I2C SIGNAL LOST");
    } else {
      digitalWrite(LED_PCA_PIN, HIGH);
    }
  }

  // --- 2. COMMAND PARSER ---
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    
    if (input == "WHO_ARE_YOU") {
      setLed(255, 255, 0); // Yellow
      Serial.println("I_AM_ESP32_ARM");
      if(!isMoving) setLed(0, 0, 255); // Blue
    }
    else if (input == "Q") {
      setLed(255, 255, 0); // Yellow
      Serial.print("P ");
      for (int i=0; i<5; i++) Serial.printf("%d:%d ", i, (int)currentUs[i]);
      Serial.println();
      if (!isMoving) setLed(0, 0, 255); // Blue
    } 
    else if (input.startsWith("M ")) {
      char buf[64];
      input.toCharArray(buf, 64);
      char *token = strtok(buf, " ");
      token = strtok(NULL, " "); 
      
      if (token != NULL) {
        moveDuration = atol(token);
        for(int i=0; i<5; i++) startUs[i] = currentUs[i];
        
        bool hasError = false;
        while ((token = strtok(NULL, " ")) != NULL) {
          int id, angle;
          if (sscanf(token, "%d:%d", &id, &angle) == 2) {
            if (id >= 0 && id <= 4 && angle >= -90 && angle <= 90) {
              targetUs[id] = map(angle, -90, 90, servoMinUs[id], servoMaxUs[id]);
            } else {
              hasError = true; 
            }
          } else {
            hasError = true; 
          }
        }
        
        if (hasError) {
          setLed(255, 0, 0); // Red: Error
          Serial.println("ERR: Invalid or out of bounds params");
          delay(200); 
          if(!isMoving) setLed(0, 0, 255); // Blue
        } else {
          setLed(0, 255, 0); // Green: Moving
          startTime = millis();
          isMoving = true;
          Serial.println("ACK"); 
        }
      }
    }
  }

  // --- 3. MOTION INTERPOLATION ---
  if (isMoving) {
    unsigned long elapsed = millis() - startTime;
    if (elapsed >= moveDuration) {
      for (int i = 0; i < 5; i++) {
        currentUs[i] = targetUs[i];
        pwm.writeMicroseconds(i, currentUs[i]);
      }
      isMoving = false;
      setLed(0, 0, 255); // Blue: Standby
      Serial.println("DONE"); 
    } else {
      float progress = (float)elapsed / moveDuration;
      for (int i = 0; i < 5; i++) {
        if (startUs[i] != targetUs[i]) {
          currentUs[i] = startUs[i] + (targetUs[i] - startUs[i]) * progress;
          pwm.writeMicroseconds(i, currentUs[i]);
        }
      }
    }
  }
}