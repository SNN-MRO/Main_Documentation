# DOCUMENTATION  
## ROS 2 - HUMBLE (UBUNTU 22)
- installation: https://docs.ros.org/en/humble/Installation.html

## ROS2 - RAISA PACKAGE
- we can find the packages that we use in ```raisa_bringup``` package. There's launch file (```raisa.launch.py```) that contains all packages that we'll build & launch
<img width="300" height="200" alt="image" src="https://github.com/user-attachments/assets/e3a32bfc-9ad9-4c5a-8e08-14eaf489ffc5" />
<img width="300" height="170" alt="image" src="https://github.com/user-attachments/assets/1f071bb1-a1be-464b-b1b5-9ff9f7fccbdd" />     
those are the packages that we'll use for controlling raisa.
     
-  ```io_stm32``` package = communication package from ROS to STM (using UDP)   
-  ```ds4_driver_node ``` package = joystick package to control (output: vx, vy, w)   
- STM32 runs kinematics from this function

```c
void RodaForwardKine(int16_t Vx, int16_t Vy, int16_t Vz)
{

  Roda[0].MotorSP_Speed = (int32_t)((cosf(45*0.01745) * Vx) + sinf(45*0.01745) * Vy + Vz);
  Roda[1].MotorSP_Speed = (int32_t)((cosf(135*0.01745) * Vx) + sinf(135*0.01745) * Vy + Vz);
  Roda[2].MotorSP_Speed = (int32_t)((cosf(225*0.01745) * Vx) + sinf(225*0.01745) * Vy + Vz);
  Roda[3].MotorSP_Speed = (int32_t)((cosf(315*0.01745) * Vx) + sinf(315*0.01745) * Vy + Vz);

    vel[1] = (float)Roda[1].MotorSP_Speed * 0.008666667;
    vel[2] = (float)Roda[2].MotorSP_Speed * 0.008666667;
    vel[3] = (float)Roda[3].MotorSP_Speed * 0.008666667;
    vel[0] = (float)Roda[0].MotorSP_Speed * 0.008666667;

    ZL8051_VelSP[0] = vel[3] * 60.0;
    ZL8051_VelSP[1] = vel[2] * 60.0;
    ZL8051_VelSP[2] = vel[0] * 60.0;
    ZL8051_VelSP[3] = vel[1] * 60.0;
}
```
those are the common 4 wheels omni kinematics starting from 0 degree on top right wheel then counter clockwise until 315 degree    
- then those values are sent to ZL8051 driver for every wheels' speed

## GSL PACKAGE - 1
- first node that should be running is ```serial_node``` which bridge the communication between STM32 and ROS2 using USB CDC with 100Hz frequency   
- ```serial_node``` publishes topic called ```sensor/olfaction``` which further used in other packages (the messages inside this topic can be seen in ```snn_messages``` package)    
- the main package of GSL is ```snn_process```  which process the input data from serial_node (in mV) to produce spikes   
- ```snn_process``` subscribes to ```/sensor/olfaction``` node and publishes ```sensor/distance```      
- all process to generate spikes, indicator, and distance are in ```distance_snn``` node   
- the ```distance_snn``` node uses ```sensor/olfaction``` data to be processed into distance value   

## Program for GSL Robot
https://github.com/SNN-MRO/GSL-ROS2 

## FIRMWARE - STM32 (Olfaction Sensor Node)
[https://github.com/<org>/olfaction_sensor_node](https://github.com/SNN-MRO/olfaction_sensor_node.git)
- this repo is the firmware source for the `sensor/olfaction` topic (read by `serial_node` via USB CDC @100Hz)
- acquisition runs in two independent modes, not blended: internal STM32 ADC (`ADC1`, 16 channels, DMA circular mode) for TGS sensors, and 3x external `ADS1115` (`hads1115`, `hads2`, `hads3`) via I2C1/I2C2/I2C3 — 4 channels each (AIN0-AIN3), 12 gas-sensor channels total
- if the `ADS1115` path has issues, the system falls back to reading straight off the internal `ADC1`
- `TIM6` @ 4000 Hz (250 µs) → runs `ADS1115_ProcessAll()`, state machine for scheduling + watchdog on all three ADS1115 in parallel (round-robin per channel, no ALERT/RDY pin used)
- `TIM7` @ 100 Hz → runs `send_tgs()`, sends packed sensor data over USB CDC to PC/ROS

```c
void send_tgs(void)
{
	uint16_t sensor_mv[12];
	for (uint8_t ch = 0; ch < 4; ch++) sensor_mv[ch]   = ADS1115_GetAverage_mV(&hads1115, ch);
	for (uint8_t ch = 0; ch < 4; ch++) sensor_mv[4+ch] = ADS1115_GetAverage_mV(&hads2,    ch);
	for (uint8_t ch = 0; ch < 4; ch++) sensor_mv[8+ch] = ADS1115_GetAverage_mV(&hads3,    ch);
	...
	CDC_Transmit_FS(stm_to_pc, sizeof(stm_to_pc));
}
```

- USB CDC packet layout (`stm_to_pc[64]`): bytes 3-18 = 8 selected TGS channels (from the 16-channel `ADC1`), bytes 19+ = 12 `ADS1115` channels (in mV), 2 bytes per channel
- GPIO `PE7/PE8/PE9` were originally wired for EXTI (ADS1115 ALERT/RDY) but are no longer used — acquisition timing is fully handled by the `TIM6` state machine
- I2C1/I2C2/I2C3 run at 400 kHz (fast mode), each with DMA RX/TX for non-blocking communication with each `ADS1115`
- for full driver/firmware detail, see the `olfaction_sensor_node` repo above
