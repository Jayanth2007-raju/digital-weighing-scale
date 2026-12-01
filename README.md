# Digital Weighing Scale using ESP8266

A digital weighing scale developed during the **Skill Palaver Hackathon** using ESP8266, a 10 kg Load Cell, and HX711 Amplifier Module.

## Project Overview

The Digital Weighing Scale measures the weight of objects and displays the readings on a 16×2 I2C LCD. The system uses a load cell to detect weight and an HX711 module to process the sensor signals.

## Problem Statement

Traditional weighing methods may require manual reading and adjustment. This project provides a simple digital solution to measure weight and display the result electronically.

## Objectives

- Measure the weight of objects digitally.
- Display weight in grams and kilograms.
- Implement a tare function to reset the reading to zero.
- Calibrate the system using a known weight.

## Components Used

- ESP8266 NodeMCU
- 10 kg Load Cell
- HX711 Load Cell Amplifier Module
- 16×2 I2C LCD Display
- Push Button
- Jumper Wires

## Key Features

- Maximum load cell capacity: 10 kg
- Weight resolution: 10 g
- Weight display in grams and kilograms
- Tare functionality
- Calibration using a known weight
- LCD-based output

## Working Principle

1. The load cell senses the weight applied to it.
2. The HX711 module amplifies and converts the load cell signal into digital data.
3. The ESP8266 reads the data from the HX711.
4. The microcontroller calculates the weight using a calibration factor.
5. The measured weight is displayed on the LCD.
6. The push button is used for the tare operation.

## Project Photograph

![Digital Weighing Scale Prototype](prototype.jpg)

## Technologies Used

- Embedded C/C++
- ESP8266
- HX711
- Load Cell Interfacing
- I2C Communication

## Learning Outcomes

- Microcontroller programming
- Sensor interfacing
- Weight measurement and calibration
- LCD interfacing
- Hardware troubleshooting

## Developed During

**Skill Palaver Hackathon**

## Project Category

Embedded Systems | IoT | Electronics

## Author

Add your name and GitHub profile link here.
