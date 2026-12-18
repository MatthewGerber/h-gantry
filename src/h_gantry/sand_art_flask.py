import logging
import os
from datetime import timedelta
from os.path import dirname, join
from threading import Lock, Thread
from time import sleep
from typing import cast

import RPi.GPIO as gpio
import microcontroller
import neopixel
import serial
from serial import Serial

from h_gantry.core import HGantry
from raspberry_py.gpio import CkPin, setup
from raspberry_py.gpio.communication import LockingSerial
from raspberry_py.gpio.displays import Lcd1602
from raspberry_py.gpio.lights import FrameLedStrip, LedStrip
from raspberry_py.gpio.motors import Stepper, StepperMotorDriverArduinoA4988
from raspberry_py.rest.application import app
from raspberry_py.utils import get_local_ip_address, get_cpu_temp

logger = logging.getLogger(__name__)

setup(gpio.BCM)

STEPPER_FULL_STEPS_PER_REVOLUTION = 200
STEPPER_OUTPUT_ROTOR_RATIO = 1.0 / 1.0

locking_serial = LockingSerial(
    connection=Serial(
        port='/dev/serial0',
        baudrate=115200,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        bytesize=serial.EIGHTBITS
    ),
    throughput_step_size=0.05,
    manual_buffer=False
)
locking_serial.synchronize_remote_epoch_time(4)
locking_serial.manual_buffer = True

left_stepper = Stepper(
    full_steps_per_revolution=STEPPER_FULL_STEPS_PER_REVOLUTION,
    output_rotor_ratio=STEPPER_OUTPUT_ROTOR_RATIO,
    driver=StepperMotorDriverArduinoA4988(
        driver_pin=5,
        disable_pin=10,
        direction_pin=6,
        identifier=0,
        serial=locking_serial,
        asynchronous=True,
        float_scale=1000
    ),
    reverse=False
)

right_stepper = Stepper(
    full_steps_per_revolution=STEPPER_FULL_STEPS_PER_REVOLUTION,
    output_rotor_ratio=STEPPER_OUTPUT_ROTOR_RATIO,
    driver=StepperMotorDriverArduinoA4988(
        driver_pin=7,
        disable_pin=11,
        direction_pin=8,
        identifier=1,
        serial=locking_serial,
        asynchronous=True,
        float_scale=1000
    ),
    reverse=False
)

gantry = HGantry(
    joystick_z_pin=CkPin.GPIO17,
    left_stepper=left_stepper,
    right_stepper=right_stepper,
    left_limit_switch_arduino_pin=3,
    right_limit_switch_arduino_pin=4,
    bottom_limit_switch_arduino_pin=2,
    top_limit_switch_arduino_pin=12,
    arduino_serial=locking_serial,
    timing_pulley_dia_mm=12.97,
    state_path=os.path.expanduser('~/Desktop/h-gantry-state.pickle'),
    cursive_alphabet_data_path=join(dirname(str(__file__)), 'cursive_alphabet_data.json'),
    mjpg_streamer_home='/home/matthewgerber/Repos/mjpg-streamer/mjpg-streamer-experimental',
    mjpg_streamer_port=8082
)
gantry.id = 'gantry-1'
app.add_component(gantry)

gantry.event(lambda s: logger.debug(f'Gantry state:  {s}'))

# configure lighting as an event on the gantry state change
pixels = neopixel.NeoPixel(microcontroller.Pin(int(CkPin.MOSI)), 288 - 15, brightness=0.1, auto_write=False)
led_strip = FrameLedStrip(
    pixels,
    7.0,
    482.6,
    482.6,
    illuminated_width_height_x_off_y_off_mm=(
        7.9375,
        7.9375,
        36.0,
        36.0
    )
)
led_lock = Lock()
lcd_state = None
def update_led_strip_on_gantry_update(
        gantry_state: HGantry.State
):
    """
    Update the LED strip when the gantry state changes.

    :param gantry_state: Gantry state.
    """

    global lcd_state

    if led_lock.acquire(blocking=False):
        try:
            if gantry_state.calibration_status == HGantry.CalibrationStatus.CALIBRATING:
                lcd_state = 'Calibrating'
                led_strip.theater_chase_rainbow(
                    timedelta(milliseconds=20),
                    lambda _: (
                        cast(HGantry.State, gantry.state).calibration_status !=
                        HGantry.CalibrationStatus.CALIBRATING
                    )
                )
            elif (
                gantry_state.started and
                gantry_state.enabled and
                gantry_state.calibration_status == HGantry.CalibrationStatus.CALIBRATED
            ):
                led_strip.cross_point(gantry_state.x_est, gantry_state.y_est, FrameLedStrip.GREEN)
                lcd_state = 'Ready'
            elif not gantry_state.started:
                led_strip.cross_point(gantry_state.x_est, gantry_state.y_est, FrameLedStrip.RED)
                lcd_state = 'Unstarted'
            elif not gantry_state.enabled:
                led_strip.cross_point(gantry_state.x_est, gantry_state.y_est, FrameLedStrip.YELLOW)
                lcd_state = 'Disabled'
            else:
                lcd_state = 'Uncalibrated'
                led_strip.turn_off()
        except LedStrip.InvalidPixelError as e:
            logger.error(f'Error while setting LED strip:  {e}')
        finally:
            led_lock.release()

gantry.event(update_led_strip_on_gantry_update, synchronous=False)

lcd = Lcd1602.init_lcd(2, None)
run_lcd_display_thread = True

def display_lcd_info():
    """
    Display the current local IP address.
    """

    logger.info('Started LCD display thread.')

    while run_lcd_display_thread:

        message_display_sec = [
            (f'IP address:\n{get_local_ip_address()}', 2.0),
            (f'CPU temp (F):\n{get_cpu_temp(False):.0f}', 2.0)
        ]
        if lcd_state is not None:
            message_display_sec.append((f'Status:\n{lcd_state}', 2.0))

        for message, display_sec in message_display_sec:
            try:
                lcd.clear()
                lcd.message(message)
                sleep(display_sec)
            except Exception as e:
                logger.error(f'Failed to display message:  {e}')
    else:
        logger.info('LCD display thread is exiting.')

    lcd.clear()
    lcd.pcf8574.destroy()

lcd_thread = Thread(target=display_lcd_info, daemon=True)
lcd_thread.start()

def on_exit():
    """
    Clean up, save state, etc.
    """

    global run_lcd_display_thread
    run_lcd_display_thread = False
    lcd_thread.join()
    logger.info('LCD display thread exited.')

    gantry.stop()

app.register_on_exit_callback(on_exit)
app.start(__name__)

gantry.start()
