
# Relevant files/directories

+ Common:
  - class provided header/c files
  - **BNO055ext.h** - Extension library header file
  - **BNO055ext.c** - Extension library implementation
  - **BNO055.h** - slightly modified library header file
  - **BNO055.c** - slightly modified library implementation
  - **I2C.h** - slightly modified I2C header file
  - **I2C.h** - slightly modified I2C implementation

+ MATLAB:
  - **printpath.m** - displays step estimation and error
  - **doubleIntegral.m** - displays plots for double integration position tracking
  - **stepEstimateAndDoubleIntegral.m** - displays plots for step estimation and double integration

+ FinalProject:
  - **/src**
    - **main.c** - main program where sensor was configured and position tracking functions were called.
    - **PositionTracking.h** - header file for the position tracking library
    - **PositionTracking.c** - implementation of the position tracking library
    - **StepEstimation.h** - header file for the step estimation position tracking library
    - **StepEstimation.c** - implementation of the step estimation position tracking library

+ EulerDemo:
  - **EulerDemo.pde** - Processing program rotate object on screen with Euler angles from the microcontroller
  - **/windows-amd64** Folder containing precompiled executable for Windows