# GNU Make reads this file before CubeMX's Makefile.
.DEFAULT_GOAL := all

ifeq ($(MAKECMDGOALS),clean)
.PHONY: clean
clean:
ifeq ($(OS),Windows_NT)
	powershell.exe -NoProfile -Command "if (Test-Path -LiteralPath 'build') { Get-ChildItem -LiteralPath 'build' -File | Remove-Item -Force }"
else
	$(RM) build/*.o build/*.d build/*.lst build/*.elf build/*.hex build/*.bin build/*.map
endif
else
include Makefile
JLINK_DEVICE := STM32H723VG

# Application directories maintained by the chassis project. CubeMX owns the HAL and RTOS lists.
RTT_DIR := Middlewares/Third_Party/SEGGER/RTT
BSP_DIRS := bsp $(addprefix bsp/,can dwt gpio iic log pwm spi usart usb)
MODULE_DIRS := $(addprefix modules/,algorithm alarm bluetooth BMI088 buffer can_comm daemon imu message_center motor oled power_meter remote super_cap)
MOTOR_DIRS := $(addprefix modules/motor/,DJImotor DMmotor GOmotor HTmotor LKmotor servo_motor step_motor)
APP_DIRS := application application/chassis $(BSP_DIRS) $(MODULE_DIRS) $(MOTOR_DIRS) $(RTT_DIR)
APP_C := $(foreach dir,$(APP_DIRS),$(wildcard $(dir)/*.c))
APP_INCLUDES := $(addprefix -I,$(APP_DIRS) modules modules/referee modules/master_machine Middlewares/ST/ARM/DSP/Inc Middlewares/ST/ARM/DSP/Include/dsp Middlewares/Third_Party/SEGGER/Config)
ADDED_INCLUDES := $(filter-out $(C_INCLUDES),$(APP_INCLUDES))
C_INCLUDES += $(ADDED_INCLUDES)
APP_DEFS := -DARM_MATH_CM7 -DDISABLE_LOG_SYSTEM
ADDED_DEFS := $(filter-out $(C_DEFS),$(APP_DEFS))
C_DEFS += $(ADDED_DEFS)
RTT_ASM := $(RTT_DIR)/SEGGER_RTT_ASM_ARMv7M.s
ifeq ($(filter $(RTT_ASM),$(ASM_SOURCES)),)
ASM_SOURCES += $(RTT_ASM)
vpath %.s $(sort $(dir $(ASM_SOURCES)))
$(BUILD_DIR)/$(TARGET).elf: $(BUILD_DIR)/SEGGER_RTT_ASM_ARMv7M.o
endif
ifeq ($(filter -larm_cortexM7lfdp_math,$(LIBS)),)
LIBDIR += -LDrivers/CMSIS/DSP/Lib/GCC
LIBS += -larm_cortexM7lfdp_math
endif

# The generated Makefile expands its original ELF prerequisites during include.
# Add the user objects here as prerequisites as well as to its link command.
ADDED_C := $(filter-out $(C_SOURCES),$(APP_C))
C_SOURCES += $(ADDED_C)
vpath %.c $(sort $(dir $(C_SOURCES)))
$(BUILD_DIR)/$(TARGET).elf: $(addprefix $(BUILD_DIR)/,$(notdir $(ADDED_C:.c=.o))) GNUmakefile
$(OBJECTS): GNUmakefile

ifeq ($(OS),Windows_NT)
JLINK ?= JLink.exe
else
JLINK ?= JLinkExe
endif
.PHONY: flash download_jlink
flash download_jlink: $(BUILD_DIR)/$(TARGET).hex
	"$(JLINK)" -device $(JLINK_DEVICE) -if SWD -speed 4000 -AutoConnect 1 -ExitOnError 1 -CommanderScript flash.jlink
endif
