# hardware/motors.py
from gpiozero import DigitalOutputDevice, PWMOutputDevice
import time

# PWM 'nsleep' pins keep drivers awake
nsleep1 = PWMOutputDevice(12, frequency=1000, initial_value=1)
nsleep2 = PWMOutputDevice(13, frequency=1000, initial_value=1)

an11 = DigitalOutputDevice(17)
an12 = DigitalOutputDevice(27)
bn11 = DigitalOutputDevice(22)
bn12 = DigitalOutputDevice(23)
an21 = DigitalOutputDevice(24)
an22 = DigitalOutputDevice(25)
bn21 = DigitalOutputDevice(26)
bn22 = DigitalOutputDevice(16)

_all = (an11, an12, bn11, bn12, an21, an22, bn21, bn22)

def setup_gpio():
    for d in _all: d.off()

def forward():
    an11.on(); an12.off(); bn11.on(); bn12.off()
    an21.on(); an22.off(); bn21.on(); bn22.off()

def backward():
    an11.off(); an12.on(); bn11.off(); bn12.on()
    an21.off(); an22.on(); bn21.off(); bn22.on()

def left_rotation():
    an11.off(); an12.on(); bn11.on(); bn12.off()
    an21.on(); an22.off(); bn21.off(); bn22.on()

def right_rotation():
    an11.on(); an12.off(); bn11.off(); bn12.on()
    an21.off(); an22.on(); bn21.on(); bn22.off()

def stop_motors():
    for d in _all: d.off()
