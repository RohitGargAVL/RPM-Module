################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
AMS_Drivers/Application/%.obj: ../AMS_Drivers/Application/%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Building file: "$<"'
	@echo 'Invoking: C2000 Compiler'
	"C:/ti/ccs1271/ccs/tools/compiler/ti-cgt-c2000_22.6.1.LTS/bin/cl2000" -v28 -ml -mt --cla_support=cla0 --float_support=fpu32 --vcu_support=vcu0 --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/System/include" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Drivers/fpu32" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Devices/HD44780" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Devices/PCF8574" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Devices/PushButton" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Drivers/CPU TIMER" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Drivers/FILTER" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Drivers/SPI" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Drivers/SCI" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Drivers/RingBuffer" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/AMS_Drivers/RpmCALC" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/AMS_Drivers/RpmDisplay" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/AMS_Drivers/Application" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/AMS_Drivers/RpmADXL" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Devices/ADXL359" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Drivers/ECAP" --include_path="C:/Projects/RPM_meter/ccs1271_project/RPM_V1.48/Drivers/I2C" --include_path="C:/ti/ccs1271/ccs/tools/compiler/ti-cgt-c2000_22.6.1.LTS/include" --include_path="C:/ti/c2000/C2000Ware_5_01_00_00/device_support/f2806x/headers/include" --include_path="C:/ti/c2000/C2000Ware_5_01_00_00/libraries/math/IQmath/c28/include" --include_path="C:/ti/c2000/C2000Ware_5_01_00_00/libraries/math/FPUfastRTS/c28/include" --define=_DEBUG --define=LARGE_MODEL -g --diag_suppress=10063 --diag_warning=225 --issue_remarks --verbose_diagnostics --quiet --preproc_with_compile --preproc_dependency="AMS_Drivers/Application/$(basename $(<F)).d_raw" --obj_directory="AMS_Drivers/Application" $(GEN_OPTS__FLAG) "$<"
	@echo 'Finished building: "$<"'
	@echo ' '


