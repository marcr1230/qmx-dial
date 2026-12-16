| Supported Targets | ESP32 | ESP32-C2 | ESP32-C3 | ESP32-C5 | ESP32-C6 | ESP32-C61 | ESP32-H2 | ESP32-H21 | ESP32-H4 | ESP32-P4 | ESP32-S2 | ESP32-S3 | Linux |
| ----------------- | ----- | -------- | -------- | -------- | -------- | --------- | -------- | --------- | -------- | -------- | -------- | -------- | ----- |

# QMX-DIAL

## How to flash the DIAL
Get the latest bin file from the releases page
https://github.com/marcr1230/qmx-dial/releases

The binary can be loaded to the dial via a browser ( load from address 0x0)

The tool to load is at:
https://espressif.github.io/esptool-js/

!!!! MAKE SURE YOU SET THE LOAD ADDRESS to 0x000000 BEFORE HITTING THE PROGRAM BUTTON !!!!

Or you will slightly brick your M5Stack Dial. The device sits in a bootloop and the USB serial comes and goes.
To escape this remove the USB cable. Hold down the reset button in the middle of the bottom sticker (fiddly), sert the USB cable and keep holding the reset button for 5 seconds.

## How to build source

### Install Build environment (windows)
Use the Universal Online Installer from here

https://dl.espressif.com/dl/esp-idf/?idf=4.4

Run and keep all the defaults. I ended up with v5.5.6 of the ESP-IDF

### Build code
You will need the sdkconfig.defaults file from this repo.
Start the ESP-IDF 5.5 Powershell and cd to this repo base direcetory

idf.py set-target esp32s3
idf.py build

If you get errors about binary not fitting you need the sdkconfig.defaults file.

This will flash the code to your dial. Change the COM port number to match your system. Device manager is your friend here.

idf.py -p COM11 flash 

## general info

Follow detailed instructions provided specifically for this example.

Select the instructions depending on Espressif chip installed on your development board:

- [ESP32 Getting Started Guide](https://docs.espressif.com/projects/esp-idf/en/stable/get-started/index.html)
- [ESP32-S2 Getting Started Guide](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s2/get-started/index.html)


## Example folder contents


ESP-IDF projects are built using CMake. The project build configuration is contained in `CMakeLists.txt` files that provide set of directives and instructions describing the project's source files and targets (executable, library, or both).

Below is short explanation of remaining files in the project folder.


For more information on structure and contents of ESP-IDF projects, please refer to Section [Build System](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/build-system.html) of the ESP-IDF Programming Guide.

## Troubleshooting

* Program upload failure

    * Hardware connection is not correct: run `idf.py -p PORT monitor`, and reboot your board to see if there are any output logs.
    * The baud rate for downloading is too high: lower your baud rate in the `menuconfig` menu, and try again.

## Technical support and feedback

Please use the following feedback channels:

* For issues with the Dial code your could try raising an issue here https://github.com/marcr1230/qmx-dial/issues
* For technical queries, go to the [esp32.com](https://esp32.com/) forum
* For a feature request or bug report, create a [GitHub issue](https://github.com/espressif/esp-idf/issues)

We will get back to you as soon as possible.
