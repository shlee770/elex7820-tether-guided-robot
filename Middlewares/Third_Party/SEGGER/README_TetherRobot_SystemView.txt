Tether Robot - Minimal SEGGER SystemView Integration
===================================================

Target: STM32F767ZI (Cortex-M7)
RTOS:   FreeRTOS 10.2.0/10.2.1 STM32Cube package

This folder contains only the target files required for the first
SystemView checkpoint. The sources came from the official SystemView-main
and RTT-main packages. SEGGER_SYSVIEW_Config_FreeRTOS.c was customized for:

  Application name: Tether Robot
  Device name:      STM32F767ZI
  RAM base:         0x20000000

The SEGGER FreeRTOS kernel patch is intentionally NOT included in this first
checkpoint. The unpatched kernel can provide a basic but useful task trace.
After live recording works, the kernel can be instrumented separately if
more detailed ready/blocked-state and ISR information is required.

Copy the SEGGER folder to:

  <project>/Middlewares/Third_Party/SEGGER

Add these include directories to BOTH the Debug C compiler and assembler:

  ../Middlewares/Third_Party/SEGGER/Config
  ../Middlewares/Third_Party/SEGGER/RTT
  ../Middlewares/Third_Party/SEGGER/SEGGER
  ../Middlewares/Third_Party/SEGGER/SYSVIEW
  ../Middlewares/Third_Party/SEGGER/FreeRTOS

The assembler paths are needed because this package uses the official
SEGGER_RTT_ASM_ARMv7M.S implementation selected by default for Cortex-M7.

FreeRTOSConfig.h, inside USER CODE BEGIN Defines:

  #define INCLUDE_xTaskGetIdleTaskHandle  1
  #define USE_LEGACY_TRACE_API            1

  #include "SEGGER_SYSVIEW_FreeRTOS.h"

main.c, inside USER CODE BEGIN PFP:

  extern void SEGGER_SYSVIEW_Conf(void);

main.c, at the start of USER CODE BEGIN 2, after clock and peripheral
initialization and before queues/tasks are created:

  SEGGER_SYSVIEW_Conf();

Then clean and rebuild the Debug configuration. Verify that these sources
appear in the build console:

  SEGGER_RTT.c
  SEGGER_RTT_ASM_ARMv7M.S
  SEGGER_SYSVIEW.c
  SEGGER_SYSVIEW_Config_FreeRTOS.c
  SEGGER_SYSVIEW_FreeRTOS.c

Do not copy or compile the other SEGGER sample RTOS folders; they define
alternative adapters and configuration functions.
