<!-- Improved compatibility of back to top link -->
<a id="readme-top"></a>




<!-- PROJECT LOGO -->
<br />
<div align="center">

<h3 align="center">ESP32 Face Tracker</h3>

  <p align="center">
    Real-time face detection on an ESP32-CAM using ESP-DL, built to drive a self-adjusting monitor.
    <br />
    Hackathon project (NEECathon'26)
    <br />
    <br />
    <a href="https://github.com/itzhrqz/esp32-face-tracker"><strong>Explore the project »</strong></a>
    <br />
    <br />
    <a href="https://github.com/itzhrqz/esp32-face-tracker/issues">Report Bug</a>
    &middot;
    <a href="https://github.com/itzhrqz/esp32-face-tracker/issues">Request Feature</a>
  </p>
</div>



<!-- TABLE OF CONTENTS -->
<details>
  <summary>Table of Contents</summary>
  <ol>
    <li>
      <a href="#about-the-project">About The Project</a>
      <ul>
        <li><a href="#built-with">Built With</a></li>
      </ul>
    </li>
    <li>
      <a href="#getting-started">Getting Started</a>
      <ul>
        <li><a href="#hardware">Hardware</a></li>
        <li><a href="#prerequisites">Prerequisites</a></li>
        <li><a href="#compilation">Compilation</a></li>
        <li><a href="#flashing">Flashing</a></li>
      </ul>
    </li>
    <li><a href="#usage">Usage</a></li>
    <li><a href="#project-structure">Project Structure</a></li>
    <li><a href="#roadmap">Roadmap</a></li>
    <li><a href="#contributors">Contributors</a></li>
  </ol>
</details>



<!-- ABOUT THE PROJECT -->
## About The Project

This repository contains the vision part of a monitor that follows its user. A camera mounted on the monitor changes it's yaw and pitch based on where the user's face is, keeping the center of the screen aligned to them.

The firmware runs on an ESP32-CAM. It grabs frames from the camera, detects faces with a two-stage neural network from ESP-DL and outputs the square that fits around the closest face, along with how far that face is from the center of the image.

Features included in the project:
* Face detection running entirely on the ESP32, no computer needed
* Two-stage pipeline: `HumanFaceDetectMSR01` finds candidates and `HumanFaceDetectMNP01` refines them
* Square bounding box around the biggest face in the frame
* Normalized horizontal and vertical offset from the frame center, ready to drive pan/tilt servos
* Raw RGB565 frames passed directly to the model, with no image conversion step

Note: this is face *detection* (finding where a face is), not face *recognition* (identifying who it is).

<p align="right">(<a href="#readme-top">back to top</a>)</p>


### Built With

* C++
* ESP-IDF 5.0.x
* [ESP-DL v2.0](https://github.com/espressif/esp-dl)
* [esp32-camera](https://github.com/espressif/esp32-camera)
* CMake / Ninja


<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- GETTING STARTED -->
## Getting Started

### Hardware

* ESP32-CAM (AI-Thinker, with PSRAM)
* ESP32-CAM-MB programmer base, or a USB-serial adapter
* A stable 5V supply (a weak one causes brownouts and camera errors)

Camera pins follow the AI-Thinker layout. If your board is different, edit the `CAM_PIN_*` defines in `src/main.cpp`.

### Prerequisites

The project uses ESP-IDF **5.0.x**, because ESP-DL v2.0 only supports that version.

```sh
git clone -b v5.0.6 --recursive https://github.com/espressif/esp-idf.git ~/esp-idf-5.0
cd ~/esp-idf-5.0
./install.sh esp32
```

Clone this repository with its submodules:
```sh
git clone --recursive https://github.com/itzhrqz/esp32-face-tracker.git
```

Or, if you already cloned it:
```sh
git submodule update --init --recursive
```

The submodules must be on the following versions:
* `submodules/esp-dl` on tag `v2.0` (v3 does not contain the models used here)
* `submodules/esp32-camera` on a release that does not depend on the `esp_mm` component (that component only exists in ESP-IDF 5.1 or newer)

```sh
git -C submodules/esp-dl checkout v2.0
git -C submodules/esp32-camera checkout <tag>
```

### Compilation

Load the ESP-IDF environment in every new terminal, then build:

```sh
. ~/esp-idf-5.0/export.sh
idf.py set-target esp32
idf.py build
```

A successful build ends with `Project build complete`.

### Flashing

1. Connect IO0 to GND to enter flash mode.
2. Flash and open the serial monitor:
```sh
idf.py -p /dev/ttyUSB0 flash monitor
```
3. Press the RST button when it says `Connecting...`.
4. After flashing, remove the IO0 jumper and press RST again.

Exit the monitor with `Ctrl+]`.

If you use WSL, the USB device has to be attached to it first with [usbipd-win](https://github.com/dorssel/usbipd-win).

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- USAGE EXAMPLES -->
## Usage

After flashing, the board starts the camera and the detector on its own. Results are printed on the serial monitor, one line per frame.

Example output:

```text
I (3120) face_tracker: no face
I (3290) face_tracker: face: x=110 y=60 size=95 score=0.93 | err_x=+0.02 err_y=-0.15
I (3460) face_tracker: face: x=150 y=58 size=96 score=0.91 | err_x=+0.28 err_y=-0.15
...
```

* `x`, `y` and `size` describe the square around the face, in pixels (frame is 320x240)
* `err_x` is positive when the face is to the right of the center of the image
* `err_y` is positive when the face is below the center of the image

To control hardware with the result, add your own code to the `on_face()` function in `src/main.cpp`. It is called once per frame.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- PROJECT STRUCTURE -->
## Project Structure

```text
esp32-face-tracker/
├── CMakeLists.txt          Project definition and component paths
├── sdkconfig.defaults      PSRAM and CPU settings
├── src/
│   ├── CMakeLists.txt      App component
│   └── main.cpp            Camera setup and face detection
└── submodules/
    ├── esp-dl/             Neural network library and face models
    └── esp32-camera/       Camera driver
```

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- ROADMAP -->
## Roadmap

- [x] Camera capture on the ESP32-CAM
- [x] Face detection with ESP-DL
- [x] Square bounding box and offset from the frame center
- [x] Servo control for yaw and pitch
- [ ] Smoothing / PID so the monitor moves without jitter

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- CONTRIBUTORS -->
## Contributors

Developed by:

* Henrique Carvalho ([@itzhrqz](https://github.com/itzhrqz))

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- LICENSE -->
## License

This project is licensed under the MIT License.

Feel free to use, modify, distribute, or incorporate this code into your own projects, including commercial ones. If you do, please keep the original copyright notice and license.

See the LICENSE file for the full license text.

<p align="right">(<a href="#readme-top">back to top</a>)</p>