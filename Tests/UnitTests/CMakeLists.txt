#======================== Unit tests configuration ============================#
# Unit tests of OpAmp module. Registered in module CMakeLists.txt by
# UnitTesting_AddPath() and created by UnitTesting_Generate() in "UnitTest"
# build (see EmBi_Platform/CMake/UnitTesting/README.md).

get_filename_component(OPAMP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(MCAL_DIR "${OPAMP_DIR}/.." ABSOLUTE)

# The two sources of the module are compiled for every line: OpAmp.c and OpAmp_Reg.c hold the
# code of the lines with OPAMP1, on the lines without it every function of OpAmp.c returns the
# error value. The calibration and the read-back verification use the HW model of RegMem
# (comparator output following the trimming code, register bits which do not stay as written) -
# executed serially where the model runs in a thread
UnitTesting_Add_Test(
    NAME            OpAmp
    TEST_SOURCE     Test_OpAmp.c
    UUT_SOURCES     ${OPAMP_DIR}/OpAmp.c
                    ${OPAMP_DIR}/OpAmp_Reg.c
    MOCK_HEADERS    ${MCAL_DIR}/Rcc/Rcc_Port.h
                    ${MCAL_DIR}/Gpio/Gpio_Port.h
                    ${MCAL_DIR}/Core/Dwt/Dwt_Port.h
    INCLUDE_DIRS    ${OPAMP_DIR}
                    ${MCAL_DIR}/Rcc
                    ${MCAL_DIR}/Gpio
                    ${MCAL_DIR}/Core/Dwt
    LINK_LIBS       ut_RegMem                           # Registers in host memory
                    ut_CmsisHost                        # CMSIS core intrinsics on host
    FORCE_INCLUDES  ${UNIT_TESTING_CMSIS_HOST_HEADER}   # Replaces cmsis_gcc.h
    HOST_LIBS       Ral_Lib                             # ST LL compiled for host
    COVERAGE_EXCLUDE ".*/Ral/.*"
    RUN_SERIAL
)
