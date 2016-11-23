To get the embedded code to work, pull the repo at ''git@github.com:muellerlab/PX4-firmware.git''. Best is to place it at the same level as GeneralCode. 

We now need to create some symbolic links to connect the two repositories.

Then, follow the instructions in the two Readme files in ''LinkCMakeLists" folder. 
Finally, link the Apps folder:
ln -s ~/Documents/Repos/LabCode/GeneralCode/Embedded/Apps  ~/Documents/Repos/LabCode/PX4-firmware/src/Apps
