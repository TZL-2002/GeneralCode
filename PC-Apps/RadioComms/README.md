# RadioComms
This is the PC application used for communicating with the Crazyflie via the Crazyradio PA.

## Setup
### Cloning
Clone the code

```bash
git clone https://github.com/muellerlab/GeneralCode.git
```
and then checkout the Gene_comms branch.

Then use the following command

```bash
git submodule update --init
```
once in GeneralCode and once in GeneralCode/PC-Apps/RadioComms/cfbridge to sync submodule dependencies.

* Note: if you're working on the lab's virtual machine, SmartGit may hang when updating the lib/Firmware submodule, in which case you'll need to quit SmartGit and update the submodules manually using the above steps.

<br>
### Install libusb-1.0
#### Linux

```bash
sudo apt-get install libusb-1.0-0-dev
```

#### OS X
Using Homebrew,

```bash
brew install libusb
```
<br>
### Install Pygame
#### Linux

```bash
sudo apt-get install python-pygame
```

#### OS X
Follow the directions here: http://pygame.org/wiki/macintosh


## Usage
To use the app, follow the below steps:

* Connect a joystick or controller to your PC.
* If the cfbridge binary has not yet been built, run the following commands starting from the RadioComms directory:

```bash
cd cfbridge
make build
```

* CD back into the RadioComms directory and start the cfbridge in the background.

```bash
./cfbridge/build/bridge &
```

* Now start the python client.

```bash
python js_to_radio.py
```

The radio will now periodically send the position of the joystick to the Crazyflie.

To read this data on the Crazyflie, subscribe to the "raw\_radio" uORB topic. An example application can be found in GeneralCode/Embedded/Apps/raw\_radio.
