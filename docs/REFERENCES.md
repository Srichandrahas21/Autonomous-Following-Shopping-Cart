# References

**Libraries the code uses**

- [Ultralytics tracking mode](https://docs.ultralytics.com/modes/track/): YOLO11n and BoT-SORT
- [OpenCV VideoCapture](https://docs.opencv.org/4.x/d8/dfe/classcv_1_1VideoCapture.html)
- [Arduino-ESP32 Wi-Fi](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/wifi.html), [LEDC PWM](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html) and [2.x to 3.0 migration](https://docs.espressif.com/projects/arduino-esp32/en/latest/migration_guides/2.x_to_3.0.html)

**Hardware**

- [Cytron MDD10A user's manual](https://makermotor.com/content/cytron/pn00218-cyt4/MDD10A%20User%27s%20Manual.pdf) and [Arduino examples](https://github.com/CytronTechnologies/Arduino_MDD10A)
- [DFRobot FIT0186 motor](https://wiki.dfrobot.com/fit0186/)
- [TI SN74LVC245A datasheet](https://www.ti.com/lit/ds/symlink/sn74lvc245a.pdf)

**Control techniques**

- [Combining feedforward and feedback](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/combining-feedforward-feedback.html) (WPILib)
- [Slew rate limiting](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/filters/slew-rate-limiter.html) (WPILib)

The encoder decoding, wheel controllers, filtering and UDP protocol are written directly in this project, without external Arduino libraries.
