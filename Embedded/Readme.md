# Embedded code
To get the embedded code to work, pull the repo at ''git@github.com:muellerlab/PX4-firmware.git''. Best is to place it at the same level as GeneralCode. 

We now need to create some symbolic links to connect the two repositories, for both the Common and Component libraries:
NOTE: you'll probably have to change the paths...

    ln -s ~/Documents/Repos/LabCode/GeneralCode/Common/Common/ ~/Documents/Repos/LabCode/PX4-firmware/src/lib/Common/Common
    ln -s ~/Documents/Repos/LabCode/GeneralCode/Embedded/LinkCMakeLists/Common/CMakeLists.txt  ~/Documents/Repos/LabCode/PX4-firmware/src/lib/Common/CMakeLists.txt
    ln -s ~/Documents/Repos/LabCode/GeneralCode/Components/Components/ ~/Documents/Repos/LabCode/PX4-firmware/src/lib/Components/Components
    ln -s ~/Documents/Repos/LabCode/GeneralCode/Embedded/LinkCMakeLists/Components/CMakeLists.txt  ~/Documents/Repos/LabCode/PX4-firmware/src/lib/Components/CMakeLists.txt


Finally, link the Apps folder:

    ln -s ~/Documents/Repos/LabCode/GeneralCode/Embedded/Apps  ~/Documents/Repos/LabCode/PX4-firmware/src/Apps
    
## Flashing the Crazyflie

After setting up the PX4 development environment, follow these steps to put the PX4 software on the CF2. 

### Flashing the bootloader
You only need to flash the bootloader once, on a new crazyflie:
  * Grab source code of the PX4 Bootloader: https://github.com/PX4/Bootloader
  * Compile using `make crazyflie_bl`
  * Put the CF2 into DFU mode:
    * Ensure it is initially unpowered
    * Hold down button
    * Plug into computer's USB port
    * After a second, the blue LED should start blinking and after 5 seconds should start blinking faster
    * Release button
    * Flash bootloader using dfu-util: `sudo dfu-util -d 0483:df11 -a 0 -s 0x08000000 -D crazyflie_bl.bin` and unplug CF2 when done 
      * If successful, then the yellow LED should blink when plugging in again

### Flashing the firmware
You can now compile & upload the embedded code for the Crazyflie:

   * `cd` into the `PX4-firmware` folder
   * Type `make crazyflie_default` -- you should see a lot of text going by
   * Type `make crazyflie_default upload` to upload the firmware.
   * When prompted to plug in device, plug in CF2: the green LED should start blinking indicating bootloader mode. Then the red LED should turn on indicating that the flashing process has started.

### IMPORTANT NOTE

NB: The first time you build the project, the GeneralCode things are not included. This is due to a bug, to be fixed (TODO, FIXME). 
The workaround is as follows:

  * On a clean repo, run "make crazyflie_default": this should build without errors.
  * Next, open "Embedded/Apps/apps.cmake", and add a space (or empty line), and run "make crazyflie_default" again. Should now work. 
  * For future builds, you don't need to repeat these steps (unless you do a clean). If you can't find the apps after flashing a vehicle, you'll have to modify the makefile again.
