#include "HX711.h"
#include <Servo.h>
#include <SPI.h>
#include <SD.h>

// --- KONFIGURACJA PINÓW ---
const int HX711_dout = 3;
const int HX711_sck  = 2;
const int BUTTON_PIN = 5;
const int SD_CS_PIN  = 10;
const int PIN_CURRENT = A0; // Pin dla przewodu "C"
const int PIN_VOLTAGE = A2; // Pin dla dzielnika napięcia VBAT

const int ESC1_PIN = 6;
const int ESC2_PIN = 7;
const int ESC3_PIN = 8;
const int ESC4_PIN = 9;

// --- PARAMETRY KALIBRACYJNE (DOSTOSUJ!) ---
float scale_calibration_factor = 400.0; // Wartość z kalibracji ciężarkiem
float current_multiplier = 0.01;        // V/A z noty ESC (np. 10mV na Amper)
// Współczynnik dzielnika napięcia: (R1 + R2) / R2. 
// Dla 47k i 10k: (47000 + 10000) / 10000 = 5.7
float voltage_divider_ratio = 5.7;      

HX711 scale;
Servo esc1, esc2, esc3, esc4;
File logFile;

bool test_running = false;
int current_pwm = 1000;
int pwm_direction = 1; 
unsigned long last_step_time = 0;
unsigned long last_print_time = 0;

const int STEP_DELAY_MS = 100; // Czas kroku testu
const int PWM_STEP = 10;       // Przyrost mocy
const int PWM_MAX = 2000;

void setup() {
  Serial.begin(115200);
  Serial.println("\n--- PROFESJONALNA HAMOWNIA V2.0 ---");

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  scale.begin(HX711_dout, HX711_sck);
  scale.set_scale(scale_calibration_factor);
  scale.tare();

  Serial.print("Inicjalizacja SD... ");
  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("BLAD! Brak karty.");
    while(1);
  }
  Serial.println("OK.");

  esc1.attach(ESC1_PIN, 1000, 2000);
  esc2.attach(ESC2_PIN, 1000, 2000);
  esc3.attach(ESC3_PIN, 1000, 2000);
  esc4.attach(ESC4_PIN, 1000, 2000);
  stopMotors();
  
  Serial.println("Uzbrajanie ESC... Czekaj 3 sekundy.");
  delay(3000);
  Serial.println("GOTOWE! Tryb podgladu na zywo. Pstryknij przelacznik, aby zaczac test.");
}

void loop() {
  bool switch_on = (digitalRead(BUTTON_PIN) == LOW);

  // --- TRYB PODGLĄDU I KALIBRACJI (Przed testem) ---
  if (!test_running && !switch_on) {
    if (millis() - last_print_time >= 500) { // Odświeżaj co 0.5 sekundy
      last_print_time = millis();
      
      float thrust = scale.is_ready() ? scale.get_units(3) : 0;
      float current = readCurrent();
      float voltage = readVoltage();
      
      Serial.print("[IDLE] Ciag: "); Serial.print(thrust, 1); Serial.print(" g | ");
      Serial.print("Prad: "); Serial.print(current, 2); Serial.print(" A | ");
      Serial.print("Napiecie: "); Serial.print(voltage, 2); Serial.println(" V");
    }
  }

  // --- START TESTU ---
  if (switch_on && !test_running) {
    test_running = true;
    current_pwm = 1000;
    pwm_direction = 1;
    
    logFile = SD.open("test.csv", FILE_WRITE);
    if (logFile) {
      logFile.println("Czas_ms,PWM,Ciag_g,Napiecie_V,Prad_A");
      Serial.println("\n>>> TEST ROZPOCZETY! Logowanie danych... <<<");
    }
  }
  
  // --- PRZERWANIE AWARYJNE ---
  else if (!switch_on && test_running) {
    abortTest();
    Serial.println("\n>>> TEST PRZERWANY PRZEZ UZYTKOWNIKA! <<<");
  }

  // --- WYKONYWANIE TESTU ---
  if (test_running) {
    if (millis() - last_step_time >= STEP_DELAY_MS) {
      last_step_time = millis();

      // Pomiary telemetryczne
      float thrust = scale.is_ready() ? scale.get_units(1) : 0;
      float current = readCurrent();
      float voltage = readVoltage();

      setMotors(current_pwm);

      // Zapis do terminala
      Serial.print("PWM: "); Serial.print(current_pwm);
      Serial.print(" | Ciag: "); Serial.print(thrust, 1);
      Serial.print("g | V: "); Serial.print(voltage, 2);
      Serial.print(" | A: "); Serial.println(current, 2);

      // Zapis na SD
      if (logFile) {
        logFile.print(millis()); logFile.print(",");
        logFile.print(current_pwm); logFile.print(",");
        logFile.print(thrust, 1); logFile.print(",");
        logFile.print(voltage, 2); logFile.print(",");
        logFile.println(current, 2);
      }

      // Aktualizacja profilu lotu
      current_pwm += (PWM_STEP * pwm_direction);

      if (current_pwm >= PWM_MAX) {
        current_pwm = PWM_MAX;
        pwm_direction = -1;
        Serial.println("--- MAKSIMUM OSIAGNIETE. HAMOWANIE ---");
      }
      
      if (current_pwm <= 1000 && pwm_direction == -1) {
        abortTest();
        Serial.println("\n>>> TEST ZAKONCZONY POMYSLNIE. <<<");
      }
    }
  }
}

// --- Funkcje Telemetryczne ---
float readVoltage() {
  analogRead(PIN_VOLTAGE); // Ślepy odczyt - przełącza multiplekser i ładuje kondensator
  delay(2);                // Dajemy mu 2 milisekundy na ustabilizowanie fizyczne
  int raw_v = analogRead(PIN_VOLTAGE); // Właściwy pomiar
  
  float pin_voltage = (raw_v / 1023.0) * 5.0;
  return pin_voltage * voltage_divider_ratio; 
}

float readCurrent() {
  analogRead(PIN_CURRENT); // Ślepy odczyt dla pinu prądowego
  delay(2);                // Czekamy na zrzucenie resztek ładunku z pinu napięcia
  int raw_c = analogRead(PIN_CURRENT); // Właściwy pomiar
  
  float pin_voltage = (raw_c / 1023.0) * 5.0;
  return pin_voltage / current_multiplier; 
}

// --- Funkcje Silników ---
void setMotors(int pwm) {
  esc1.writeMicroseconds(pwm);
  esc2.writeMicroseconds(pwm);
  esc3.writeMicroseconds(pwm);
  esc4.writeMicroseconds(pwm);
}

void stopMotors() {
  setMotors(1000);
}

void abortTest() {
  test_running = false;
  stopMotors();
  if (logFile) {
    logFile.close();
  }
}