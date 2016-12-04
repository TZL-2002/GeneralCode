#Here we define our own apps, is included by the file "nuttx_crazyflie_default.cmake"

#HACK! Not sure why this is necessary, but we need to first do a build without our custom modules:
if(EXISTS "${CMAKE_SOURCE_DIR}/build_crazyflie_default/mwmCMakeHack")

    set(config_module_list
        ${config_module_list}
        Apps/dw1000ranging
        Apps/QuadcopterLogic
        Apps/TestApp
        Apps/cf_motors
        Apps/CalibrateIMU

        lib/Common
        lib/Components
        )
else()
	MESSAGE( [WARN] " You will have to run make again!")
    file(WRITE "${CMAKE_SOURCE_DIR}/build_crazyflie_default/mwmCMakeHack" "A hack for labcode" )
endif()
