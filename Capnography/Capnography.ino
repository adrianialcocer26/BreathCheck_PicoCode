/**
 * ============================================================
 * AUTHOR  : Adrian Alcocer
 * PROJECT : BreathCheck (ROVER) 
 * VERSION : 12.0 — High-Speed Capnography (Stream-Only Architecture)
 * HARDWARE: RPi Pico W, Kamoer KVP04 Pump, Sensirion STC3x/SHT4x
 * ============================================================
 * FUNCTION MANUAL:
 * - toggleValve(): Manually flips the mechanical state of the valve and updates the status LED.
 * - MotorState(float): Safely controls the inverted PWM pump. Includes dead-zone protection (82-99%) and restart kickstarts.
 * - stabilizeSensors(): Runs the Sensirion I2C heaters for 20 seconds to reach thermal equilibrium.
 * - calculateSoftwareOffset(): Samples ambient air for 10 seconds to establish a baseline 0% CO2 offset.
 * - setup(): Initializes pins, prompts for starting motor speed, and begins sensor calibration.
 * - loop(): Processes Serial commands, runs the 10Hz breath-trigger valve logic, and streams live data over USB.
 * ============================================================
 */

#include <Arduino.h>
#include <SensirionI2cSht4x.h>
#include <SensirionI2cStc3x.h>
#include <Wire.h>

// ================================================================
// 1. TUNING PARAMETERS (EASILY CHANGEABLE)
// ================================================================

// Capnography Settings
const float CO2_VALVE_THRESHOLD = 3.0;       // CO2 % required to trigger the exhalation valve
const unsigned long SENSOR_INTERVAL_MS = 100; // 10Hz Sampling (Absolute Hardware Maximum for STC31-C)

// Pump Safety Nets (Inverted PWM: 100 = OFF, 0 = MAX)
const float PUMP_OFF_PWM = 100.0;
const float PUMP_MAX_SAFE_PWM = 82.0;    // Anything between 82 and 99 will stall the hardware
const float PUMP_KICKSTART_PWM = 60.0;   // Drops to 60% to break static friction on restart

// Motor Ramping Settings
const int RAMP_DELAY_MS = 20;   // Milliseconds between motor step increments
const float RAMP_STEP   = 0.5;  // PWM % to increase/decrease per step 

// ================================================================
// 2. HARDWARE CONFIGURATION
// ================================================================

// Pins
const int VALVE_PIN = 12;         
const int PWM_Motor_PIN = 13;
const int STATUS_LED = LED_BUILTIN; 
const int I2C_SDA_PIN = 20;        
const int I2C_SCL_PIN = 21;        

// ================================================================
// 3. GLOBAL VARIABLES
// ================================================================

SensirionI2cStc3x stc3x_sensor;
SensirionI2cSht4x sht4x_sensor;

// State Tracking
float currentDutyCyclePct = 100.0; 
bool isValveOpen = false;
bool manualMode = false; 

// Timing Tracking
unsigned long previousSensorMillis = 0;

// Sensor Data Tracking
float currentCO2 = 0.0;
float currentTemp = 0.0;
float currentHum = 0.0;
float co2Offset = 0.0; 

static int16_t error;

#ifdef NO_ERROR
#undef NO_ERROR
#endif
#define NO_ERROR 0

// ================================================================
// 4. MOTOR & VALVE CONTROL MODULE
// ================================================================

void toggleValve() {
    isValveOpen = !isValveOpen;
    digitalWrite(VALVE_PIN, isValveOpen ? HIGH : LOW);
    digitalWrite(STATUS_LED, isValveOpen ? HIGH : LOW);
    
    Serial.print("EVENT,VALVE_MANUAL_TOGGLE,");
    Serial.println(isValveOpen ? "OPEN" : "CLOSED");
}

void MotorState(float targetPWM_Pct) {
    float safeTarget = constrain(targetPWM_Pct, 0.0, 100.0);

    // 1. SAFETY NET: Intercept the stutter zone (83% - 99%)
    if (safeTarget > PUMP_MAX_SAFE_PWM && safeTarget < PUMP_OFF_PWM) {
        Serial.println("WARNING,TARGET_IN_STUTTER_ZONE. Snapping to OFF (100%).");
        safeTarget = PUMP_OFF_PWM; 
    }

    // 2. RESTART SEQUENCE: If turning ON from an OFF/Stalled state
    if (currentDutyCyclePct > PUMP_MAX_SAFE_PWM && safeTarget <= PUMP_MAX_SAFE_PWM) {
        Serial.println("SYSTEM,EXECUTING_PUMP_RESTART_SEQUENCE");
        
        analogWrite(PWM_Motor_PIN, 4095); 
        delay(250); 
        
        float kickstart = (safeTarget > PUMP_KICKSTART_PWM) ? safeTarget : PUMP_KICKSTART_PWM;
        Serial.print("EVENT,KICKSTARTING_TO,");
        Serial.println(kickstart, 1);
        
        currentDutyCyclePct = kickstart;
        analogWrite(PWM_Motor_PIN, (currentDutyCyclePct / 100.0) * 4095.0);
        delay(300); 
    }

    // 3. SMOOTH RAMPING
    Serial.print("EVENT,RAMPING_START,");
    Serial.println(safeTarget, 1);

    while (abs(currentDutyCyclePct - safeTarget) > 0.01) {
        if (currentDutyCyclePct < safeTarget) {
            currentDutyCyclePct += RAMP_STEP;
            if (currentDutyCyclePct > safeTarget) currentDutyCyclePct = safeTarget;
        } else {
            currentDutyCyclePct -= RAMP_STEP;
            if (currentDutyCyclePct < safeTarget) currentDutyCyclePct = safeTarget;
        }

        analogWrite(PWM_Motor_PIN, (currentDutyCyclePct / 100.0) * 4095.0);
        delay(RAMP_DELAY_MS);
    }
    
    Serial.print("EVENT,PWM_STABLE,");
    Serial.println(currentDutyCyclePct, 1);
}

// ================================================================
// 5. SENSOR CALIBRATION
// ================================================================

void stabilizeSensors() {
    Serial.println(">> WARM-UP: Stabilizing heater for 20 seconds...");
    float dummyCo2, dummyTemp, hum, temp;
    for (int i = 0; i < 20; i++) { 
        sht4x_sensor.measureLowestPrecision(temp, hum);
        stc3x_sensor.setRelativeHumidity(hum);
        stc3x_sensor.setTemperature(temp);
        stc3x_sensor.measureGasConcentration(dummyCo2, dummyTemp);
        Serial.print("."); 
        delay(1000); 
    }
    Serial.println("\n>> WARM-UP COMPLETE.");
}

void calculateSoftwareOffset() {
    Serial.println(">> CALIBRATION: Sampling background CO2 for 10 seconds...");
    float totalCo2 = 0.0;
    float co2, gasTemp, ambTemp, ambHum;
    int validSamples = 0;

    for (int i = 0; i < 10; i++) {
        error = sht4x_sensor.measureLowestPrecision(ambTemp, ambHum);
        if (error == NO_ERROR) {
            stc3x_sensor.setRelativeHumidity(ambHum);
            stc3x_sensor.setTemperature(ambTemp);
            error = stc3x_sensor.measureGasConcentration(co2, gasTemp);
            if (error == NO_ERROR) {
                totalCo2 += co2;
                validSamples++;
                Serial.print(".");
            }
        }
        delay(1000); 
    }

    if (validSamples > 0) {
        co2Offset = totalCo2 / validSamples;
        Serial.print("\n>> SUCCESS: Software offset calculated at ");
        Serial.print(co2Offset, 4);
        Serial.println("% CO2.");
    } else {
        Serial.println("\n>> CRITICAL: Failed to collect baseline samples.");
    }
}

// ================================================================
// 6. MAIN SETUP
// ================================================================

void setup() {
    Serial.begin(115200);
    while (!Serial) { delay(10); }

    pinMode(VALVE_PIN, OUTPUT);
    digitalWrite(VALVE_PIN, LOW); 
    pinMode(STATUS_LED, OUTPUT);
    
    pinMode(PWM_Motor_PIN, OUTPUT);
    analogWriteResolution(12);   
    analogWriteFreq(20000);      
    
    currentDutyCyclePct = PUMP_OFF_PWM;
    analogWrite(PWM_Motor_PIN, 4095); 

    Serial.println("\nSYSTEM,READY");
    Serial.println("PROMPT,PLEASE_ENTER_INITIAL_PWM_VALUE (0 = MAX, 100 = OFF):");

    while (Serial.available() == 0) { delay(10); }

    String initInput = Serial.readStringUntil('\n');
    initInput.trim();
    float initTarget = constrain(initInput.toFloat(), 0.0, 100.0);
    
    MotorState(initTarget);

    Serial.println("\n--- STARTING SENSOR CALIBRATION SEQUENCE ---");
    Wire.setSDA(I2C_SDA_PIN);
    Wire.setSCL(I2C_SCL_PIN);
    Wire.setClock(400000); 
    Wire.begin();

    stc3x_sensor.begin(Wire, STC31_C_I2C_ADDR_29);
    sht4x_sensor.begin(Wire, SHT40_I2C_ADDR_44);
    stc3x_sensor.setBinaryGas(19); 

    stabilizeSensors();           
    calculateSoftwareOffset();    

    Serial.println("\nSYSTEM,RUNNING");
    Serial.println("INFO,Commands: [Number]=Set PWM | v=Toggle Valve | a=Auto Valve Mode");
    
    previousSensorMillis = millis();
}

// ================================================================
// 7. MAIN LOOP
// ================================================================

void loop() {
    // --- 1. HANDLE SERIAL COMMANDS ---
    if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');
        input.trim(); 

        if (input.length() > 0) {
            if (input.equalsIgnoreCase("v")) {
                manualMode = true; 
                toggleValve();
            }
            else if (input.equalsIgnoreCase("a")) {
                manualMode = false;
                Serial.println("EVENT,MODE_SWITCH,AUTO_VALVE_TRIGGER_ENABLED");
            }
            else {
                float userInput = input.toFloat();
                if (userInput != 0.0 || input == "0" || input == "0.0" || input == "100" || input == "100.0") {
                    manualMode = true; 
                    MotorState(userInput);
                } else {
                    Serial.println("ERROR,INVALID_COMMAND");
                }
            }
        }
    }

    // --- 2. FAST SENSOR READING, VALVE TRIGGER & GUI STREAM (10Hz) ---
    if (millis() - previousSensorMillis >= SENSOR_INTERVAL_MS) {
        previousSensorMillis = millis();

        float co2, gasTemp, ambTemp, ambHum;

        // Read SHT4x
        if (sht4x_sensor.measureLowestPrecision(ambTemp, ambHum) == NO_ERROR) {
            stc3x_sensor.setRelativeHumidity(ambHum);
            stc3x_sensor.setTemperature(ambTemp);

            // Read STC3x
            if (stc3x_sensor.measureGasConcentration(co2, gasTemp) == NO_ERROR) {
                
                currentCO2 = co2 - co2Offset;
                if (currentCO2 < 0.0) currentCO2 = 0.0; 
                currentTemp = ambTemp;
                currentHum = ambHum;

                // Dynamic Valve Trigger Logic
                if (!manualMode) {
                    if (currentCO2 >= CO2_VALVE_THRESHOLD && !isValveOpen) {
                        isValveOpen = true;
                        digitalWrite(VALVE_PIN, HIGH);
                        digitalWrite(STATUS_LED, HIGH);
                    } 
                    else if (currentCO2 < CO2_VALVE_THRESHOLD && isValveOpen) {
                        isValveOpen = false;
                        digitalWrite(VALVE_PIN, LOW);
                        digitalWrite(STATUS_LED, LOW);
                    }
                }

                // -> CONTINUOUS SERIAL STREAMING (No Flash Overhead) <-
                char streamBuffer[128];
                snprintf(streamBuffer, sizeof(streamBuffer), "%lu,%d,%.1f,%.4f,%.2f,%.2f", 
                         millis(), (isValveOpen ? 1 : 0), currentDutyCyclePct, currentCO2, currentHum, currentTemp);
                Serial.println(streamBuffer); 
            }
        }
    }
}