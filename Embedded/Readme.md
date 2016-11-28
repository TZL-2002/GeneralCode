To get the embedded code to work, pull the repo at ''git@github.com:muellerlab/PX4-firmware.git''. Best is to place it at the same level as GeneralCode. 

We now need to create some symbolic links to connect the two repositories, for both the Common and Component libraries:
NOTE: you'll probably have to change the paths...

    ln -s ~/Documents/Repos/LabCode/GeneralCode/Common/Common/ ~/Documents/Repos/LabCode/PX4-firmware/src/lib/Common/Common
    ln -s ~/Documents/Repos/LabCode/GeneralCode/Embedded/LinkCMakeLists/Common/CMakeLists.txt  ~/Documents/Repos/LabCode/PX4-firmware/src/lib/Common/CMakeLists.txt
    ln -s ~/Documents/Repos/LabCode/GeneralCode/Components/Components/ ~/Documents/Repos/LabCode/PX4-firmware/src/lib/Components/Components
    ln -s ~/Documents/Repos/LabCode/GeneralCode/Embedded/LinkCMakeLists/Components/CMakeLists.txt  ~/Documents/Repos/LabCode/PX4-firmware/src/lib/Components/CMakeLists.txt


Finally, link the Apps folder:

    ln -s ~/Documents/Repos/LabCode/GeneralCode/Embedded/Apps  ~/Documents/Repos/LabCode/PX4-firmware/src/Apps

NB: The first time you build the project, the GeneralCode things are not included. This is due to a bug, to be fixed (TODO, FIXME). 
The workaround is as follows:

  * On a clean repo, run "make crazyflie_default": this should build without errors.
  * Next, open "Embedded/Apps/apps.cmake", and add a space (or empty line), and run "make crazyflie_default" again. Should now work. 
  * For future builds, you don't need to repeat these steps (unless you do a clean). If you can't find the apps after flashing a vehicle, you'll have to modify the makefile again.
