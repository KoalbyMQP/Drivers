To configure a Raspberry Pi for uploading to the Teensy (i.e. first time loading from the Pi):

    sudo apt update
    sudo apt upgrade
    cd /tmp
    wget https://www.pjrc.com/teensy/00-teensy.rules
    sudo cp 00-teensy.rules /etc/udev/rules.d/
    sudo chmod 644 /etc/udev/rules.d/00-teensy.rules
    sudo udevadm control --reload-rules
    sudo udevadm trigger

To upload this code to the Teensy, open the teensy-motor-drivers folder in PlatformIO then build and upload in PlatformIO

To monitor the serial output, in a terminal run: 

    ~/.platformio/penv/bin/pio device list
    ~/.platformio/penv/bin/pio device monitor

After clicking upload, return from the upload terminal to this terminal to see the output