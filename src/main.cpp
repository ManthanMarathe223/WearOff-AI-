#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <arduinoFFT.h>
#include "mock_sensor_data.h"
#include "RandomForestModel.h" 

// --- HARDWARE DEFINITIONS ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define MED_BUTTON 18
#define ACK_BUTTON 19
#define BUZZER 25

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Eloquent::ML::Port::WearOffModel rf_model;

// --- GLOBAL SHARED STATE ---
volatile bool wearOffAlert = false;
volatile bool medicationTaken = false;
volatile double displayTremor = 0.0; 
volatile int displaySeverity = 1;

// Patient Context 
volatile float current_kinesia = 2.0;    
volatile float hours_since_dose = 1.0;   

// --- FFT CONFIGURATION ---
const uint16_t samples = 256;          
const double samplingFrequency = 100.0; 
const double freqResolution = samplingFrequency / samples;

double vRealX[samples], vImagX[samples];
double vRealY[samples], vImagY[samples];
double vRealZ[samples], vImagZ[samples];

ArduinoFFT<double> FFTX = ArduinoFFT<double>(vRealX, vImagX, samples, samplingFrequency);
ArduinoFFT<double> FFTY = ArduinoFFT<double>(vRealY, vImagY, samples, samplingFrequency);
ArduinoFFT<double> FFTZ = ArduinoFFT<double>(vRealZ, vImagZ, samples, samplingFrequency);

TickType_t xLastWakeTime;
const TickType_t xFrequency = pdMS_TO_TICKS(10); // 10ms = 100Hz

// --- BACKGROUND ML TASK ---
void sampleTask(void *pvParameters) {
  xLastWakeTime = xTaskGetTickCount();
  int currentIndex = 0;
  int windowIndex = 0;
  int windowCount = 1; 
  
  while (1) {
    // 1. Populate arrays with 100Hz data
    vRealX[windowIndex] = mock_data[currentIndex][0];
    vRealY[windowIndex] = mock_data[currentIndex][1];
    vRealZ[windowIndex] = mock_data[currentIndex][2];
    
    vImagX[windowIndex] = 0.0;
    vImagY[windowIndex] = 0.0;
    vImagZ[windowIndex] = 0.0;
    
    windowIndex++;
    currentIndex++;
    
    if (currentIndex >= DATA_ROWS) {
      currentIndex = 0;
    }
    
    // 2. Process the full 2.56-second window
    if (windowIndex == samples) {
      
      // Time Domain Features
      double sumX = 0, sumY = 0, sumZ = 0, magSum = 0;
      for(int i = 0; i < samples; i++) {
          sumX += vRealX[i]; sumY += vRealY[i]; sumZ += vRealZ[i];
          magSum += sqrt(pow(vRealX[i], 2) + pow(vRealY[i], 2) + pow(vRealZ[i], 2));
      }
      
      double meanX = sumX / samples, meanY = sumY / samples, meanZ = sumZ / samples;
      double avgMagnitude = magSum / samples;
      
      double varX = 0, varY = 0, varZ = 0;
      for(int i = 0; i < samples; i++) {
          varX += pow(vRealX[i] - meanX, 2);
          varY += pow(vRealY[i] - meanY, 2);
          varZ += pow(vRealZ[i] - meanZ, 2);
      }
      double stdX = sqrt(varX / samples), stdY = sqrt(varY / samples), stdZ = sqrt(varZ / samples);

      // Frequency Domain Features (FFT)
      FFTX.windowing(FFT_WIN_TYP_HANN, FFT_FORWARD);
      FFTY.windowing(FFT_WIN_TYP_HANN, FFT_FORWARD);
      FFTZ.windowing(FFT_WIN_TYP_HANN, FFT_FORWARD);
      
      FFTX.compute(FFT_FORWARD); FFTY.compute(FFT_FORWARD); FFTZ.compute(FFT_FORWARD);
      FFTX.complexToMagnitude(); FFTY.complexToMagnitude(); FFTZ.complexToMagnitude();
      
      double tremorX = 0, tremorY = 0, tremorZ = 0;
      for (int i = 0; i < (samples / 2); i++) {
        double currentFreq = i * freqResolution;
        if (currentFreq >= 3.5 && currentFreq <= 7.5) {
          tremorX += vRealX[i]; tremorY += vRealY[i]; tremorZ += vRealZ[i];
        }
      }

      // Update UI Variables based on ML Extraction
      displayTremor = tremorX + tremorY + tremorZ; 
      if (displayTremor < 10) displaySeverity = 1;
      else if (displayTremor < 25) displaySeverity = 2;
      else if (displayTremor < 40) displaySeverity = 3;
      else displaySeverity = 4;

      // --- INFERENCE ---
      // Dynamically shift the mock context based on which window is processing
      if (windowCount % 2 != 0) {
          // Odd Windows (1, 3, 5): Simulating the STABLE data block
          current_kinesia = 2.0;    
          hours_since_dose = 1.0; 
      } else {
          // Even Windows (2, 4, 6): Simulating the WORSENING data block
          current_kinesia = -2.0;    
          hours_since_dose = 4.5; // Meds wearing off
      }

      // Construct feature array EXACTLY matching the Python training columns
      float features[9] = {
          (float)current_kinesia,
          (float)hours_since_dose,
          (float)stdX, 
          (float)stdY, 
          (float)stdZ, 
          (float)avgMagnitude,
          (float)tremorX, 
          (float)tremorY, 
          (float)tremorZ
      };

      // Execute Native ML Prediction
      int prediction = rf_model.predict(features);
      
      Serial.printf("\n--- Window %d ---\n", windowCount);
      Serial.printf("Tremor Energy X: %.2f | Y: %.2f | Z: %.2f\n", tremorX, tremorY, tremorZ);
      
      // TRIGGER THE IoT ALERTS
      if (prediction == 1) {
          wearOffAlert = true; 
          Serial.println(">> FORECAST: WORSENING (Impending OFF State Detected) <<");
      } else {
          wearOffAlert = false; // <--- ADDED: Auto-clears the OLED alert when movement is STABLE
          Serial.println(">> FORECAST: STABLE <<");
      }
      
      windowIndex = 0;
      windowCount++;
    }
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// --- MAIN SETUP ---
void setup() {
  Serial.begin(115200);
  
  // Initialize UI Pins
  pinMode(MED_BUTTON, INPUT_PULLUP);
  pinMode(ACK_BUTTON, INPUT_PULLUP);
  pinMode(BUZZER, OUTPUT);
  digitalWrite(BUZZER, LOW);

  // Initialize I2C for OLED (Pins 21 SDA, 22 SCL)
  Wire.begin(21, 22);
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1306 allocation failed");
    for(;;);
  }
  
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(25, 25);
  display.println("WearOff AI Ready");
  display.display();
  delay(2000);
  
  // Launch ML Pipeline on Core 1
  xTaskCreatePinnedToCore(sampleTask, "SampleData", 16384, NULL, 1, NULL, 1);
}

// --- MAIN LOOP (UI & Buttons) ---
void loop() {
  
  // 1. Check Medication Button
  if (digitalRead(MED_BUTTON) == LOW) {
    medicationTaken = true;
    wearOffAlert = false;
    digitalWrite(BUZZER, LOW);
    
    display.clearDisplay();
    display.setCursor(10, 25);
    display.println("Medication Taken");
    display.display();
    
    Serial.println("MEDICATION LOGGED");
    delay(1000); // Debounce
  }

  // 2. Check Acknowledge Button
  if (digitalRead(ACK_BUTTON) == LOW) {
    wearOffAlert = false;
    digitalWrite(BUZZER, LOW);
    Serial.println("ALERT ACKNOWLEDGED");
    delay(1000); // Debounce
  }

  // 3. Trigger Buzzer based on ML Output
  if (wearOffAlert) {
    digitalWrite(BUZZER, HIGH);
  } else {
    digitalWrite(BUZZER, LOW);
  }

  // 4. Update OLED Display
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  
  display.setCursor(25, 2);
  display.println("WearOff AI");

  display.setCursor(5, 17);
  display.print("Tremor En: ");
  display.println(displayTremor, 1);

  display.setCursor(5, 30);
  display.print("Severity:  ");
  display.println(displaySeverity);

  if (wearOffAlert) {
    display.setCursor(5, 45);
    display.println("POTENTIAL WEAR-OFF!");
    display.setCursor(5, 56);
    display.println("Press ACK");
  } 
  else if (medicationTaken) {
    display.setCursor(5, 45);
    display.println("Medication Active");
  } 
  else {
    display.setCursor(5, 45);
    display.println("Monitoring...");
  }
  
  display.display();
  
  // Refresh UI every 100ms
  delay(100);
}