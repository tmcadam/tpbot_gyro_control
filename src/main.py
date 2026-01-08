
import utime
import radio
from microbit import *
from TPBot import *
import music

class App:

    def __init__(self):

        self.tasks = []

        radio.config(group=1, channel=7)
        self.__last_radio_value = 0

        self.tp = TPBOT()
        self.tp.set_motors_speed(0,0)
        self.tp.calibrate_gyro()
        self.tp.set_car_light_random()
        music.play(['c4:2'], wait=False)

        self.tasks.append(Task(self.tp.tick, run_once=False, name="tp_tick"))
        self.tasks.append(Task(self.print_log, interval_ms=500, run_once=False, name="print_log"))
        self.tasks.append(Task(self.check_buttons, interval_ms=100, run_once=False, name="check_buttons"))
        self.tasks.append(Task(self.check_radio, interval_ms=50, run_once=False, name="check_radio"))


    def print_log(self):
        print("Roll: %.1f Pitch: %.1f Yaw: %.1f Dist: %.0f" % (self.tp.roll, self.tp.pitch, self.tp.yaw, self.tp.get_distance()))
        return False

    def check_tasks(self):
        for task in self.tasks[:]:
            if task.should_run():
                remove = task.run()
                if remove:
                    self.tasks.remove(task)

    def check_buttons(self):
        if button_a.was_pressed():
            self.tp.zero_yaw()
            display.show(Image.ARROW_N)

    def check_radio(self):

        incoming = radio.receive_bytes()
        if incoming:
            radio_value = int(incoming[12])
            if radio_value != self.__last_radio_value and radio_value > 0:
                print("Radio value: ", radio_value)
                if radio_value == 9:
                    self.tp.set_car_light_random()
                elif radio_value == 5:
                    # left turn
                    self.tp.turn(-90, speed=50)
                elif radio_value == 8:
                    # right turn
                    self.tp.turn(90, speed=50)
                elif radio_value == 1:
                    target_yaw = self.tp.yaw
                    self.tp.heading(self.tp.yaw, speed=60)
                elif radio_value == 2:
                    self.tp.heading_stop()
                elif radio_value == 3:
                    self.tp.target_heading -= 1
                elif radio_value == 4:
                    self.tp.target_heading += 1
            self.__last_radio_value = radio_value

    def run(self):
        while True:
            self.check_tasks()
            utime.sleep_ms(2)

app = App()
app.run()
