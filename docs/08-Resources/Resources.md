---
title: Resources
---

## Overview

This page has the code and MPLAB project files



#include "mcc_generated_files/system/system.h"
#include "mcc_generated_files/system/pins.h"
#include "mcc_generated_files/uart/uart1.h"
#include "mcc_generated_files/uart/uart2.h"
#include "mcc_generated_files/uart/uart3.h"

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#define pi 3.1415

#define IR_1        0xFFA25D
#define IR_2        0xFF629D
#define IR_3        0xFFE21D
#define IR_4        0xFF22DD
#define IR_5        0xFF02FD
#define IR_6        0xFFC23D
#define IR_7        0xFFE01F
#define IR_8        0xFFA857
#define IR_9        0xFF906F
#define IR_0        0xFF9867
  
#define IR_Hash     0xFFB04F
#define IR_Star     0xFF6897

#define IR_up       0xFF18E7
#define IR_left     0xFF10EF
#define IR_ok       0xFF38C7
#define IR_right    0xFF5AA5
#define IR_down     0xFF4AB5
#define None     0x000000

volatile uint32_t IR_IN = 0;

bool JointControl = false;
bool WorldFrame = false;

float rx1Data;
float rx2Data;
float rx3Data;

double L1;
double L2;
double L3;

double the0;
double the1;
double the2;


float px;
float py;
float pz;

double r, X, D;
double theta0, theta1, theta2;
double solution_1j1, solution_1j2, solution_1j3, solution_2j1, solution_2j2, solution_2j3;

double Forward_Kinematics(double the0, double the1, double the2, double L1, double L2, double L3)
{
    px = cos(the0)*(L1 + L2*cos(the1) + L3*cos(the1 - the2));
    py = sin(the0)*(L1 + L2*cos(the1) + L3*cos(the1 - the2));
    pz = L2*sin(the1) - L3*sin(the1 - the2);
    return (px, py, pz);
}

// Convert radians to degrees
double radToDeg(double rad)
{
    return rad * (180.0 / pi);
}

// Inverse Kinematics
// Returns 1 if reachable, 0 if unreachable
// Returns 1 if reachable, 0 if unreachable
int inverseKinematics(double PX, double PY, double PZ, double L1, double L2, double L3)
{
    r = sqrt(PX * PX + PY * PY);
    theta0 = atan2(PY, PX);

    X = r - L1;
    D = (X * X + PZ * PZ - L2 * L2 - L3 * L3) / (2.0 * L2 * L3);

    // Check if target is reachable
    if (D < -1.0 || D > 1.0)
    {
        return 0;
    }

    // Solution 1: Positive elbow configuration
    theta2 = acos(D);
    theta1 = atan2(PZ, X) - atan2(L3 * sin(theta2), L2 + L3 * cos(theta2));

    solution_1j1 = radToDeg(theta0);
    solution_1j2 = radToDeg(theta1);
    solution_1j3 = radToDeg(theta2);

    // Solution 2: Negative elbow configuration
    theta2 = -acos(D);
    theta1 = atan2(PZ, X) - atan2(L3 * sin(theta2), L2 + L3 * cos(theta2));

    solution_2j1 = radToDeg(theta0);
    solution_2j2 = radToDeg(theta1);
    solution_2j3 = radToDeg(theta2);

    return 1;
}


uint32_t Read_IR(void)
{
    uint32_t code = 0;
    uint16_t timeout = 0;

    // 1. Wait for 9ms LOW start pulse (with timeout so it never hangs)
    while (IO_RA2_GetValue() == 0) {
        __delay_us(100);
        if (++timeout > 110) return 0; // >11ms = invalid noise
    }
    if (timeout < 70) return 0; // <7ms = too short to be NEC start pulse

    // 2. Wait for 4.5ms HIGH space
    timeout = 0;
    while (IO_RA2_GetValue() == 1) {
        __delay_us(100);
        if (++timeout > 60) return 0; // >6ms = invalid or repeat code
    }
    if (timeout < 30) return 0; // <3ms = repeat code (button held down)

    // 3. Read all 32 bits
    for (uint8_t i = 0; i < 32; i++) {
        // Wait out the 560us LOW burst
        timeout = 0;
        while (IO_RA2_GetValue() == 0) {
            __delay_us(50);
            if (++timeout > 20) return 0;
        }

        // Measure how long the HIGH pulse lasts
        timeout = 0;
        while (IO_RA2_GetValue() == 1) {
            __delay_us(50);
            if (++timeout > 45) return 0;
        }

        // Shift previous bits left
        code <<= 1;

        // If HIGH lasted longer than ~1.1ms (22 * 50us), it's a '1'
        if (timeout > 22) {
            code |= 1;
        }
    }

    return code;
}

// Helper function: converts IR hex code to digit 0-9 (returns -1 if not a number)
int8_t IR_To_Digit(uint32_t code) {
    switch (code) {
        case IR_0: return 0;
        case IR_1: return 1;
        case IR_2: return 2;
        case IR_3: return 3;
        case IR_4: return 4;
        case IR_5: return 5;
        case IR_6: return 6;
        case IR_7: return 7;
        case IR_8: return 8;
        case IR_9: return 9;
        default:   return -1;
    }
}



int main(void)
{
    SYSTEM_Initialize();
    
    // Starting mode select
    while(1){
        IO_RF3_SetLow();
        
        // Check if IR sensor on RA3 pulled the line LOW (signal starting)
        if (IO_RA2_GetValue() == 0)
        {
            IR_IN = Read_IR();
        }

        // Check which button was pressed
        if (IR_IN == IR_left)
        { 
            JointControl = true;
            WorldFrame = false; 
            
            IO_RA6_SetHigh();
            IO_RA7_SetLow(); 
            IR_IN = 0; // Reset after handling
        } 
        else if (IR_IN == IR_right) 
        { 
            JointControl = false; 
            WorldFrame = true; 
            
            IO_RA6_SetLow(); 
            IO_RA7_SetHigh(); 
            IR_IN = 0; // Reset after handling
        }

        //_________________________________________

        // Joint control system
        while (JointControl == true)
        {
            // 1. Poll RA2 continuously (NO __delay_ms at bottom of loop!)
            if (IO_RA2_GetValue() == 0) {
                IR_IN = Read_IR();
            }

            // 2. Check if user pressed RIGHT to switch to WorldFrame mode
            if (IR_IN == IR_right) {
                JointControl = false;
                WorldFrame = true;

                IO_RA6_SetLow();
                IO_RA7_SetHigh();
                IR_IN = 0;
                break; // Exits the JointControl while-loop cleanly
            }

            // 3. If user pressed STAR (*), enter 3 joint angles via keypad + OK
            if (IR_IN == IR_Star)
            {
                IR_IN = 0;
                float enteredValues[3] = {0.0f, 0.0f, 0.0f};

                // Quick 200ms blink on RA6 to confirm STAR (*) entered keypad mode
                IO_RA6_SetLow();
                __delay_ms(200);
                IO_RA6_SetHigh();

                for (uint8_t joint = 0; joint < 3; joint++) {
                    float currentNumber = 0.0f;
                    float sign = 1.0f; // 1.0 for positive, -1.0 for negative

                    // Read digits until user presses OK for this joint
                    while (1) {
                        if (IO_RA2_GetValue() == 0) {
                            IR_IN = Read_IR();
                        }

                        if (IR_IN == IR_ok) {
                            IR_IN = 0;

                            // Two distinct 150ms blinks on RA6 to confirm OK saved this joint
                            IO_RA6_SetLow();
                            __delay_ms(150);
                            IO_RA6_SetHigh();
                            __delay_ms(150);
                            IO_RA6_SetLow();
                            __delay_ms(150);
                            IO_RA6_SetHigh();
                            break; // Done entering this joint angle, move to next
                        }

                        // Press HASH (#) to toggle negative sign (-)
                        if (IR_IN == IR_Hash) {
                            sign = -sign;
                            IR_IN = 0;

                            // Single 150ms blink to confirm HASH (#) flipped sign
                            IO_RA6_SetLow();
                            __delay_ms(150);
                            IO_RA6_SetHigh();
                        }

                        int8_t digit = IR_To_Digit(IR_IN);
                        if (digit >= 0) {
                            currentNumber = (currentNumber * 10.0f) + digit;
                            IR_IN = 0;

                            // Single 150ms blink to confirm DIGIT (0-9) registered
                            IO_RA6_SetLow();
                            __delay_ms(150);
                            IO_RA6_SetHigh();
                        }
                        else if (IR_IN != 0) {
                            // Button was read by sensor, but hex code didn't match 0-9, #, or OK!
                            // Three rapid 50ms flickers on RA6 warn you that this button's #define is wrong
                            for (uint8_t w = 0; w < 3; w++) {
                                IO_RA6_SetLow();
                                __delay_ms(50);
                                IO_RA6_SetHigh();
                                __delay_ms(50);
                            }
                            IR_IN = 0;
                        }
                    }
                    enteredValues[joint] = currentNumber * sign;
                }

                // Save the 3 entered joint angles (in degrees)
                rx1Data = enteredValues[0];
                rx2Data = enteredValues[1];
                rx3Data = enteredValues[2];

                // Update current joint angles in radians and run Forward Kinematics
                the0 = rx1Data * (pi / 180.0);
                the1 = rx2Data * (pi / 180.0);
                the2 = rx3Data * (pi / 180.0);
                Forward_Kinematics(the0, the1, the2, L1, L2, L3);

                // 4. Send updated joint angles once over UART1, UART2, and UART3
                while (!UART1_IsTxReady());
                while (!UART2_IsTxReady());
                while (!UART3_IsTxReady());

                UART1_Write((uint8_t)rx1Data);
                UART2_Write((uint8_t)rx2Data);
                UART3_Write((uint8_t)rx3Data);
            }
        }
        // end of joint control system


        
        // World frame control system
        while (WorldFrame == true)
        {
            // 1. Poll RA2 continuously (NO __delay_ms at bottom of loop!)
            if (IO_RA2_GetValue() == 0) {
                IR_IN = Read_IR();
            }

            // 2. Check if user pressed LEFT to switch back to JointControl mode
            if (IR_IN == IR_left) {
                JointControl = true;
                WorldFrame = false;

                IO_RA6_SetHigh();
                IO_RA7_SetLow();
                IR_IN = 0;
                break; // Exits the WorldFrame while-loop cleanly
            }

            // 3. If user pressed STAR (*), enter X, Y, Z coordinates via keypad + OK
            if (IR_IN == IR_Star)
            {
                IR_IN = 0;
                float enteredCoords[3] = {0.0f, 0.0f, 0.0f};

                // Quick 200ms blink on RA7 to confirm STAR (*) entered coordinate mode
                IO_RA7_SetLow();
                __delay_ms(200);
                IO_RA7_SetHigh();

                for (uint8_t axis = 0; axis < 3; axis++) {
                    float currentNumber = 0.0f;
                    float sign = 1.0f; // 1.0 for positive, -1.0 for negative

                    // Read digits until user presses OK for this axis (X, Y, then Z)
                    while (1) {
                        if (IO_RA2_GetValue() == 0) {
                            IR_IN = Read_IR();
                        }

                        if (IR_IN == IR_ok) {
                            IR_IN = 0;

                            // Two distinct 150ms blinks on RA7 to confirm OK saved this axis
                            IO_RA7_SetLow();
                            __delay_ms(150);
                            IO_RA7_SetHigh();
                            __delay_ms(150);
                            IO_RA7_SetLow();
                            __delay_ms(150);
                            IO_RA7_SetHigh();
                            break; // Done entering this coordinate, move to next axis
                        }

                        // Press HASH (#) to toggle negative sign (-)
                        if (IR_IN == IR_Hash) {
                            sign = -sign;
                            IR_IN = 0;

                            // Single 150ms blink to confirm HASH (#) flipped sign
                            IO_RA7_SetLow();
                            __delay_ms(150);
                            IO_RA7_SetHigh();
                        }

                        int8_t digit = IR_To_Digit(IR_IN);
                        if (digit >= 0) {
                            currentNumber = (currentNumber * 10.0f) + digit;
                            IR_IN = 0;

                            // Single 150ms blink to confirm DIGIT (0-9) registered
                            IO_RA7_SetLow();
                            __delay_ms(150);
                            IO_RA7_SetHigh();
                        }
                        else if (IR_IN != 0) {
                            // Unrecognized button: 3 rapid 50ms flickers on RA7
                            for (uint8_t w = 0; w < 3; w++) {
                                IO_RA7_SetLow();
                                __delay_ms(50);
                                IO_RA7_SetHigh();
                                __delay_ms(50);
                            }
                            IR_IN = 0;
                        }
                    }
                    enteredCoords[axis] = currentNumber * sign;
                }

                // Save entered X, Y, Z target coordinates
                px = enteredCoords[0];
                py = enteredCoords[1];
                pz = enteredCoords[2];

                // Run Inverse Kinematics to find required joint angles
                int reachable = inverseKinematics(px, py, pz, L1, L2, L3);

                if (reachable == 1) {
                    // Use Solution 1 joint angles (in degrees) for the 3 motors
                    rx1Data = (float)solution_1j1;
                    rx2Data = (float)solution_1j2;
                    rx3Data = (float)solution_1j3;

                    // Update current joint angles in radians
                    the0 = solution_1j1 * (pi / 180.0);
                    the1 = solution_1j2 * (pi / 180.0);
                    the2 = solution_1j3 * (pi / 180.0);

                    // 4. Send calculated joint angles once over UART1, UART2, and UART3
                    while (!UART1_IsTxReady());
                    while (!UART2_IsTxReady());
                    while (!UART3_IsTxReady());

                    UART1_Write((uint8_t)rx1Data);
                    UART2_Write((uint8_t)rx2Data);
                    UART3_Write((uint8_t)rx3Data);

                    // One long 500ms blink on RA7 to confirm IK math passed & UART sent!
                    IO_RA7_SetLow();
                    __delay_ms(500);
                    IO_RA7_SetHigh();
                } 
                else {
                    // Target out of reach: 4 rapid blinks on RA7 as an error alert
                    for (uint8_t b = 0; b < 4; b++) {
                        IO_RA7_SetLow();
                        __delay_ms(60);
                        IO_RA7_SetHigh();
                        __delay_ms(60);
                    }
                }
            }
        }
        // end of world frame control system
    }
}

## Resouces

The code as a Zip folder of the project [*here*](RobotLeg.X.zip).