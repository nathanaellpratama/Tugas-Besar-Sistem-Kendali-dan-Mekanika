#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "DHT.h"

/* ===== PIN CONFIG ===== */
#define DHTPIN 8
#define DHTTYPE DHT11
#define FAN_PIN 9
#define BTN_PIN 12

/* ===== LIMITASI PWM ===== */
#define MAX_PWM 250  
#define MIN_PWM 40  

/* ===== LCD ===== */
LiquidCrystal_I2C lcd(0x27, 16, 2);

/* ===== SENSOR ===== */
DHT dht(DHTPIN, DHTTYPE);

/* ===== PID PARAM ===== */
double Kp = 50;
double Ki = 0.25;
double Kd = 0;

double setpoint = 28.0;
double error, lastError = 0;
double integral = 0;
double derivative;
double PIDValue;

int motorSpeed = 0;

/* ===== STABILITY PARAM ===== */
#define TEMP_HYST 0.5
#define FILTER_ALPHA 0.2
double tempFiltered = 0;

/* ===== BUTTON ===== */
bool systemON = false;
bool lastButtonState = HIGH;

void setup() {
  Serial.begin(9600);
  lcd.init();
  lcd.backlight();
  pinMode(FAN_PIN, OUTPUT);
  pinMode(BTN_PIN, INPUT_PULLUP);
  dht.begin();
}

void loop() {
  /* ===== BUTTON TOGGLE ===== */
  bool buttonState = digitalRead(BTN_PIN);
  if (lastButtonState == HIGH && buttonState == LOW) {
    systemON = !systemON;
    delay(200);
  }
  lastButtonState = buttonState;

  /* ===== READ TEMPERATURE ===== */
  float tempRaw = dht.readTemperature();
  if (!isnan(tempRaw)) {
    if (tempFiltered == 0) tempFiltered = tempRaw;
    else tempFiltered = FILTER_ALPHA * tempRaw + (1 - FILTER_ALPHA) * tempFiltered;
  }

  /* ===== LCD DISPLAY ===== */
  lcd.setCursor(0, 0);
  lcd.print(systemON ? "System ON   " : "System OFF  ");
  lcd.setCursor(0, 1);
  lcd.print("Temp: ");
  lcd.print(tempFiltered, 1);
  lcd.print(" C    ");

  /* ===== PID LOGIC ===== */
  if (systemON) {
    // Kipas mulai bekerja jika suhu > setpoint - hyst
    if (tempFiltered > (setpoint - TEMP_HYST)) {
      error = tempFiltered - setpoint;

      if (motorSpeed < MAX_PWM) {
        integral += error;
      }
      integral = constrain(integral, -30, 30);
      derivative = error - lastError;

      // Hitung PID
      PIDValue = Kp * error + Ki * integral + Kd * derivative;
      
      // Batasi output antara MIN_PWM (80) dan MAX_PWM (230)
      motorSpeed = constrain(PIDValue, MIN_PWM, MAX_PWM);

      lastError = error;
    } else {
      // Jika suhu di bawah ambang batas, matikan total (40)
      integral *= 0.85;
      motorSpeed = 40;
    }
  } else {
    motorSpeed = 0;
    integral = 0;
    lastError = 0;
  }

  analogWrite(FAN_PIN, motorSpeed);

 /* ===== SERIAL PLOTTER ===== */
  Serial.print("Setpoint:");
  Serial.print(setpoint);       // Garis lurus target suhu
  Serial.print(",");            // Pemisah
  
  Serial.print("Suhu:");
  Serial.print(tempFiltered);   // Garis suhu aktual
  Serial.print(",");            // Pemisah
  
  Serial.print("PWM_Motor:");
  Serial.println(motorSpeed);   // Garis kecepatan motor

  delay(1000);
}