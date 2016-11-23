# GeneralCode

This is the main repository for the lab's code. Follow the below steps first:

    * Clone the main repo somewhere convenient: ''git clone git@github.com:muellerlab/GeneralCode.git''
    * Run the CMake Gui (to get it, run ''sudo apt install cmake-qt-gui'')
        * Specify the repo's location for the "source code", and specify a Build directory that's a subfolder to the repo location (e..g. GeneralCode/Build) for "Where to build the binaries"
        * Click Configure, then:
            * Select "Unix makefiles" and "Use default native compilers"
            * Click configure until the red items disappear
            * Click Generate
    * In Eclipse, File > Import, choose "Existing Code as Makefile Project", and browse to the SOURCE folder.
    * Right-click on the newly created project in the "Project Explorer", select properties:
        * Under "C/C++ Build", for "Build location", under "Builder Settings", specify the Build folder (for me: ${workspace_loc:/GeneralCode}/Build )
        * Under "C/C++ Build", for "Build location", under "Behaviour", enable parallel build.

If you're also working on embedded code (anything that does not run on a PC, but on a vehicle), you'll need to follow the steps described in Embedded/Readme.md.