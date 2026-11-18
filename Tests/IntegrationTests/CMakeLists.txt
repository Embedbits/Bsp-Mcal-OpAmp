#===================== Integration tests configuration ========================#
# Integration tests of OpAmp module on target (Nucleo board). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_OpAmp.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_OpAmp.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

IntegrationTesting_Add_Test(
    NAME            OpAmp
    TEST_SOURCE     ItTest_OpAmp.c
    SOURCES         ItTarget_OpAmp.c    # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset, SysTick handler
                    OpAmp_Lib
                    Dac_Lib             # Stimulus of the non-inverting input
                    Adc_Lib             # Measurement of the output
                    Dwt_Lib             # Cycle counter (time base of the waits of the module)
                    Rcc_Lib             # SysTick interval
    TIMEOUT         60
)
