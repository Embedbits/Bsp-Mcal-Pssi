#===================== Integration tests configuration ========================#
# Integration tests of Pssi module on target (Nucleo board). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Pssi.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Pssi.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

IntegrationTesting_Add_Test(
    NAME            Pssi
    TEST_SOURCE     ItTest_Pssi.c
    SOURCES         ItTarget_Pssi.c     # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget)
                    Pssi_Lib
                    Gpio_Lib            # Pin configuration
                    Dma_Lib             # Transfer stream (classic STM32H7 lines)
                    Gpdma_Lib           # Transfer channel (STM32H7R / STM32H7S)
                    Rcc_Lib             # Peripheral clock
    TIMEOUT         60
)
