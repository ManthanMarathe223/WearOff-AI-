#include <Arduino.h>
#include <arduinoFFT.h>
#include "mock_sensor_data.h"
#include "RandomForestModel.h" 

// Instantiate the Random Forest model
Eloquent::ML::Port::WearOffModel rf_model;

// FFT Configuration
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

void sampleTask(void *pvParameters) {
  xLastWakeTime = xTaskGetTickCount();
  int currentIndex = 0;
  int windowIndex = 0;
  int windowCount = 1; // Tracks continuous predictions
  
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
    
    // Loop the dataset infinitely to simulate continuous real-time streaming
    if (currentIndex >= DATA_ROWS) {
      currentIndex = 0;
    }
    
    // 2. Process the full 2.56-second window
    if (windowIndex == samples) {
      
      // --- TIME DOMAIN FEATURES ---
      double sumX = 0, sumY = 0, sumZ = 0, magSum = 0;
      for(int i = 0; i < samples; i++) {
          sumX += vRealX[i];
          sumY += vRealY[i];
          sumZ += vRealZ[i];
          magSum += sqrt(pow(vRealX[i], 2) + pow(vRealY[i], 2) + pow(vRealZ[i], 2));
      }
      
      double meanX = sumX / samples;
      double meanY = sumY / samples;
      double meanZ = sumZ / samples;
      double avgMagnitude = magSum / samples;
      
      double varX = 0, varY = 0, varZ = 0;
      for(int i = 0; i < samples; i++) {
          varX += pow(vRealX[i] - meanX, 2);
          varY += pow(vRealY[i] - meanY, 2);
          varZ += pow(vRealZ[i] - meanZ, 2);
      }
      
      double stdX = sqrt(varX / samples);
      double stdY = sqrt(varY / samples);
      double stdZ = sqrt(varZ / samples);

      // --- FREQUENCY DOMAIN FEATURES (FFT) ---
      // Apply Hann windowing to reduce spectral leakage
      FFTX.windowing(FFT_WIN_TYP_HANN, FFT_FORWARD);
      FFTY.windowing(FFT_WIN_TYP_HANN, FFT_FORWARD);
      FFTZ.windowing(FFT_WIN_TYP_HANN, FFT_FORWARD);
      
      // Compute FFT
      FFTX.compute(FFT_FORWARD);
      FFTY.compute(FFT_FORWARD);
      FFTZ.compute(FFT_FORWARD);
      
      // Convert complex numbers to magnitudes
      FFTX.complexToMagnitude();
      FFTY.complexToMagnitude();
      FFTZ.complexToMagnitude();
      
      // Extract 3.5 - 7.5 Hz Parkinsonian Tremor Band
      double tremorX = 0, tremorY = 0, tremorZ = 0;
      for (int i = 0; i < (samples / 2); i++) {
        double currentFreq = i * freqResolution;
        if (currentFreq >= 3.5 && currentFreq <= 7.5) {
          tremorX += vRealX[i];
          tremorY += vRealY[i];
          tremorZ += vRealZ[i];
        }
      }

      // --- INFERENCE ---
      // Context variables (Mocked for testing)
      float current_kinesia = 2.0;    
      float hours_since_dose = 1.0;   

      // Construct feature array EXACTLY matching the Python training columns
      float features[9] = {
          current_kinesia,
          hours_since_dose,
          (float)stdX, 
          (float)stdY, 
          (float)stdZ, 
          (float)avgMagnitude,
          (float)tremorX, 
          (float)tremorY, 
          (float)tremorZ
      };

      // Execute ML Prediction
      int prediction = rf_model.predict(features);
      
      Serial.printf("\n--- Window %d ---\n", windowCount);
      Serial.printf("Tremor Energy X: %.2f | Y: %.2f | Z: %.2f\n", tremorX, tremorY, tremorZ);
      Serial.printf("Variance X: %.2f | Y: %.2f | Z: %.2f\n", stdX, stdY, stdZ);
      
      if (prediction == 1) {
          Serial.println(">> FORECAST: WORSENING (Impending OFF State Detected) <<");
      } else {
          Serial.println(">> FORECAST: STABLE <<");
      }
      
      // Reset for the next 2.56-second window
      windowIndex = 0;
      windowCount++;
    }
    
    // Maintain strict 100Hz timing
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void setup() {
  Serial.begin(115200);
  
  // Allocate 16KB stack to safely handle 3 parallel FFT arrays
  xTaskCreatePinnedToCore(sampleTask, "SampleData", 16384, NULL, 1, NULL, 1);
}

void loop() {
  // Core 0 processes background Wi-Fi/System tasks
}