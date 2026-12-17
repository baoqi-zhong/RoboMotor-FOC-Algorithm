# Motor.mk
#
# @author:
#	- baoqi-zhong (zzhongas@connect.ust.hk)
#
# RoboMotor FOC Algorithm Library Makefile
# ----------------

C_INCLUDES += \
-I$(FOCAlgorithmDir) \
-I$(FOCAlgorithmDir)/Control \
-I$(FOCAlgorithmDir)/Control/Comm \
-I$(FOCAlgorithmDir)/Control/PID \
-I$(FOCAlgorithmDir)/Control/Interboard \
-I$(FOCAlgorithmDir)/Drivers \
-I$(FOCAlgorithmDir)/HAL \
-I$(FOCAlgorithmDir)/Utils \
-I$(FOCAlgorithmDir)/Sensor

CPP_SOURCES +=  \
$(wildcard $(FOCAlgorithmDir)/Control/Calibrator.cpp) \
$(wildcard $(FOCAlgorithmDir)/Control/ErrorHandler.cpp) \
$(wildcard $(FOCAlgorithmDir)/Control/FOC.cpp) \
$(wildcard $(FOCAlgorithmDir)/Control/Motor.cpp) \
$(wildcard $(FOCAlgorithmDir)/Control/MotorSnapshot.cpp) \
$(wildcard $(FOCAlgorithmDir)/Control/MotionController.cpp) \
$(wildcard $(FOCAlgorithmDir)/Control/Comm/*.cpp) \
$(wildcard $(FOCAlgorithmDir)/Control/PID/*.cpp) \
$(wildcard $(FOCAlgorithmDir)/Utils/*.cpp) \
$(wildcard $(FOCAlgorithmDir)/Sensor/*.cpp)
