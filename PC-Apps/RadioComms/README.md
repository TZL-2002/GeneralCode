# RadioComms

## Getting started

This is the PC application used for communicating with the Crazyflie via the Crazyradio PA. Follow the below steps:

* Connect a joystick or controller to your PC.
* Starting from the RadioComms directory, run the following commands to build the cfbridge binary:

```bash
cd cfbridge
make build
```

* CD back into the RadioComms directory and start the python client:

```bash
python js_to_radio.py
```

The radio will now periodically send the position of the joystick to the Crazyflie.

To read this data on the Crazyflie, subscribe to the "raw\_radio" uORB topic. An example application can be found in GeneralCode/Embedded/Apps/raw\_radio.