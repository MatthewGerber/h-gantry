import logging
import os.path
import time
from os.path import dirname, join
from typing import cast

import serial
from matplotlib import pyplot as plt
from serial import Serial

from h_gantry.core import HGantry
from raspberry_py.gpio import setup, cleanup, CkPin
from raspberry_py.gpio.communication import LockingSerial
from raspberry_py.gpio.motors import Stepper, StepperMotorDriverArduinoA4988

logger = logging.getLogger(__name__)

def main():
    """
    Gantry demonstration.
    """

    setup()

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

    stepper_full_steps_per_revolution = 200
    stepper_output_rotor_ratio = 1.0 / 1.0

    left_stepper = Stepper(
        full_steps_per_revolution=stepper_full_steps_per_revolution,
        output_rotor_ratio=stepper_output_rotor_ratio,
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
        full_steps_per_revolution=stepper_full_steps_per_revolution,
        output_rotor_ratio=stepper_output_rotor_ratio,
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
        mjpg_streamer_home='/home/matthewgerber/Repos/mjpg-streamer/mjpg-streamer-experimental'
    )
    gantry.event(lambda s: logger.debug(f'Gantry position:  {s}'))

    # gantry.x = 20
    # gantry.y = 20
    # points = gantry.get_cursive_points('hello', 100.0, True)
    # plt.plot(
    #     [x for x, _ in points],
    #     [y for _, y in points]
    # )
    # plt.show()
    # return

    gantry.start()

    # investigating position loss at slow speeds
    gantry.center(100.0, True)
    for _ in range(20):
        gantry.move_to_offset(20.0, 0.0, 50.0, False)
        gantry.move_to_offset(0.0, 20.0, 50.0, False)
        gantry.center(50.0, False)
    gantry.center(100.0, True)

    # investigating drift due to uncoordinated acceleration
    # gantry.move_to_point(0.0, gantry.y, 150.0, False, False)
    # gantry.move_to_offset(150.0, 0.0, 200.0, True)
    # gantry.move_to_offset(-150.0, 0.0, 200.0, True)
    # gantry.move_to_point(gantry.left_right_mm, gantry.y, 150.0, False, False)
    # gantry.center(100.0, True)
    # gantry.move_to_offset(30.0, 0.0, 100.0,  True)
    # time.sleep(1.0)
    # gantry.move_to_left_limit(100.0, 100.0)
    # gantry.set_state(cast(HGantry.State, gantry.state).set(calibration_status=HGantry.CalibrationStatus.CALIBRATING))
    # gantry.move_to_top_limit(100.0, 100.0)
    # gantry.move_to_offset(10.0, 0.0, 100.0, True, False)
    # gantry.move_to_offset_limit(1.0, 1.0, 10.0)
    # gantry.move_to_offset(0.0, 10.0, 100.0, False, True)
    # gantry.move_to_offset(0.0, 10.0, 100.0, False, True)
    # gantry.clear_move_buffer()
    # gantry.move_to_point(0.0, gantry.y, 100.0, True, False)
    # gantry.move_to_point(gantry.left_right_mm, gantry.y, 100.0, True, False)
    # gantry.move_to_offset(0.0, -10.0, 10.0, True, True)
    # gantry.move_to_offset(0.0, 0.0, 1.0, True)
    # gantry.calibrate(125.0)
    # gantry.center(150.0, True, True)
    # gantry.move_to_top_limit(10.0)
    # circle_points = generate_circle_points(gantry.x, gantry.y, 50.0, 0.5)
    # gantry.move_to_points(circle_points, 10.0, True)
    # for i in range(30):
    #     gantry.joystick.update_state()
    #     time.sleep(0.5)
    #     print(f'Joystick update {i}')
    # try:
    #     time.sleep(1000.0)
    # except KeyboardInterrupt:
    #     pass

    # try:
    #     time.sleep(1000.0)
    # except KeyboardInterrupt:
    #     pass

    # gantry.calibrate(200.0)
    # gantry.center(200.0, True)
    # gantry.draw_spirograph_from_params(
    #     350,
    #     200,
    #     100,
    #     0.01,
    #     0.5,
    #     200.0,
    #     True,
    #     True,
    #     5
    # )

    # gantry.draw_spiral(
    #     300.0,
    #     7.0,
    #     5.0,
    #     150.0,
    #     False,
    #     True,
    #     True,
    #     5.0
    # )

    gantry.stop()

    cleanup()


if __name__ == '__main__':
    main()
