# ECEN4638_Fall27_FinalProject_PlankInvertedPendulum
Second iteration of "Plank" the inverted pendulum by Andrew Spencer | Fall 2027

**Author:** Andrew Spencer  
**GitHub Repository:** [Insert GitHub repository link]

## 1. Introduction

### Project Overview

For my final project, I designed and implemented an inverted pendulum control system using an Arduino, an MPU6050 accelerometer and gyroscope, a Monster Moto motor shield, and two DC motors. The goal of this project was to create a system that could actively balance itself by moving the base of the pendulum in response to changes in its angle.

The inverted pendulum is a naturally unstable system, meaning that even a small disturbance will eventually cause the pendulum to fall without some form of active control. The main challenge of this project was developing a controller that could respond quickly enough to these disturbances while also providing smooth and accurate motor corrections.

I chose this project because it allowed me to apply several of the control systems concepts that we learned throughout the semester to an actual physical system. Unlike a simulated system, the physical pendulum introduced additional challenges such as sensor noise, motor friction, processing delays, and uneven weight distribution.

### Project Objectives

The main objectives of this project were to:

- Design and construct a functional inverted pendulum.
- Implement a real-time PID-based control system.
- Determine the pendulum's angle using accelerometer and gyroscope measurements.
- Predict the direction and speed at which the pendulum is falling.
- Achieve a control loop frequency of approximately 450 Hz.
- Reduce oscillations and excessive movement in one direction.
- Fine-tune the controller through physical testing.

### Theoretical Background

The inverted pendulum is a common example of an unstable control system. Unlike a normal pendulum, its desired equilibrium point is located above its pivot point. Gravity causes the pendulum to move away from this equilibrium whenever it experiences a disturbance.

For a simplified inverted pendulum with a moving base, the angular motion can be approximated by:

\[
ml^2\ddot{\theta}=mgl\sin(\theta)-ml\ddot{x}\cos(\theta)
\]

Where:

- \(m\) is the mass of the pendulum.
- \(l\) is the distance from the pivot to the center of mass.
- \(g\) is gravitational acceleration.
- \(\theta\) is the pendulum angle.
- \(\ddot{x}\) is the acceleration of the base.

Using the small-angle approximation near the upright position:

\[
\sin(\theta)\approx\theta
\]

\[
\cos(\theta)\approx1
\]

The equation becomes:

\[
\ddot{\theta}\approx\frac{g}{l}\theta-\frac{\ddot{x}}{l}
\]

This equation helps explain why moving the base in the direction that the pendulum is falling can bring the system back toward equilibrium.

Rather than developing a complete mathematical model of every physical component, I decided to implement a PID-based controller and experimentally tune the system based on its actual behavior.

## 2. Methodology

### 2.1 System Design

The overall design consists of an Arduino receiving measurements from an MPU6050 located at the top of the pendulum. The Arduino processes these measurements to determine the current angle, angular velocity, and angular acceleration of the pendulum.

These values are then used by a predictive PID controller to determine the direction and amount of power that should be applied to the motors. The motors move the base of the pendulum, which changes its physical position and angle. This change is measured again by the MPU6050, creating a closed-loop feedback system.

The final design also includes a directional drift compensation algorithm to help prevent the system from continuously driving in one direction.

**Figure 1: Control System Block Diagram**

[Insert control system block diagram here]

### 2.2 Hardware

The hardware used for this project consisted of the following components:

| Component | Purpose |
|---|---|
| Arduino | Main processing and control system |
| MPU6050 | Measures acceleration and angular velocity |
| Monster Moto Shield | Controls motor power and direction |
| Two DC motors | Move the base of the pendulum |
| Battery/power supply | Provides power to the system |
| Pendulum structure | Physical system being controlled |
| Wheels and chassis | Allow the base to move horizontally |

The MPU6050 was placed at the top of the pendulum and communicates with the Arduino through I2C. The sensor provides acceleration measurements along three axes as well as angular velocity measurements.

The Monster Moto Shield receives digital direction signals and PWM signals from the Arduino. This allows the controller to independently determine the direction and power applied to the motors.

Both motors receive the same signed control command so that the base can move forward and backward to balance the pendulum.

The following pin assignments were used in the final program:

| Connection | Arduino Pin |
|---|---|
| Motor 1 INA | 7 |
| Motor 1 INB | 8 |
| Motor 1 PWM | 5 |
| Motor 2 INA | 4 |
| Motor 2 INB | 9 |
| Motor 2 PWM | 6 |
| MPU6050 SDA | SDA |
| MPU6050 SCL | SCL |

The MPU6050 uses an I2C address of `0x68`, and the I2C communication frequency is set to 400 kHz.

**Figure 2: Circuit Diagram**

[Insert circuit diagram here]

**Figure 3: Completed Inverted Pendulum**

[Insert picture of completed project here]

### 2.3 Software Design

The software was written in C++ using the Arduino IDE. The program uses the Arduino Wire library along with the Adafruit MPU6050 and Adafruit Unified Sensor libraries.

The main software functions include:

- IMU calibration
- Accelerometer and gyroscope measurements
- Complementary filtering
- Angular acceleration calculations
- Accelerometer jerk calculations
- Predictive angle calculations
- PID control
- Directional drift compensation
- PWM motor control
- Serial telemetry and safety protection

The final program was designed to execute its control loop at approximately 450 Hz. This gives the controller a target update period of:

\[
T_s=\frac{1}{450}=2.22\text{ ms}
\]

This allows the controller to make approximately 450 motor corrections per second, assuming the Arduino can complete the required calculations within the specified period.

I increased the control frequency throughout the development of the project because the pendulum could become unstable very quickly. Reducing the time between measurements and motor corrections helped reduce the amount of time the system spent reacting to outdated information.

### 2.4 IMU Calibration

When the program first starts, the pendulum must be held upright and stationary. The Arduino collects 400 measurements from the MPU6050 and calculates the average accelerometer angle and gyroscope offset.

The average gyroscope offset is subtracted from future gyroscope measurements to reduce the effect of sensor bias.

The initial accelerometer angle is also stored as an offset so that the position used during calibration becomes the reference angle of zero degrees.

This calibration process is important because even a small error in the reference angle can cause the motors to continuously drive in one direction.

### 2.5 Accelerometer and Gyroscope Filtering

One of the main challenges of this project was accurately determining the angle of the pendulum while it was moving.

The accelerometer angle is calculated using:

\[
\theta_{acc}=
\tan^{-1}\left(
\frac{-a_x}{\sqrt{a_y^2+a_z^2}}
\right)
\]

The gyroscope provides angular velocity, which can be integrated over time to estimate the angle:

\[
\theta_{gyro}[k]=\theta[k-1]+\omega[k]\Delta t
\]

Both sensors have their own advantages and disadvantages. The accelerometer provides a reference to gravity but is affected by the acceleration of the motors. The gyroscope responds well to rapid angular movement but can drift over time due to measurement errors.

To account for these issues, I implemented a complementary filter that combines the two measurements:

\[
\theta[k]=\alpha
\left(\theta[k-1]+\omega[k]\Delta t\right)
+(1-\alpha)\theta_{acc}[k]
\]

The final program also adjusts how much it trusts the accelerometer based on the magnitude of the measured acceleration.

\[
a_{mag}=\sqrt{a_x^2+a_y^2+a_z^2}
\]

When the measured acceleration magnitude differs significantly from gravitational acceleration, the controller reduces the influence of the accelerometer.

This is useful because the acceleration caused by the motors can otherwise be incorrectly interpreted as a change in the angle of the pendulum. However, this method does not completely eliminate acceleration-related measurement errors.

### 2.6 PID Controller

The main control strategy used in this project was based on a proportional-integral-derivative controller.

The standard PID control equation is:

\[
u(t)=K_pe(t)+K_i\int e(t)dt+
K_d\frac{de(t)}{dt}
\]

Where:

- \(u(t)\) is the motor control output.
- \(e(t)\) is the difference between the desired and measured angle.
- \(K_p\) is the proportional gain.
- \(K_i\) is the integral gain.
- \(K_d\) is the derivative gain.

The proportional term determines how strongly the motors respond to an error in the angle. The integral term helps correct small errors that remain over time, and the derivative term responds to the rate at which the error is changing.

The final PID gains that I selected were:

| Gain | Final Value |
|---|---:|
| Proportional, \(K_p\) | 36.0 |
| Integral, \(K_i\) | 5.7 |
| Derivative, \(K_d\) | 0.0 |

I determined these values by repeatedly testing the physical pendulum and fine-tuning the gains based on how the system responded. Increasing the proportional gain made the corrections stronger, while the integral gain helped compensate for smaller persistent errors.

Although the final derivative gain was set to zero, the controller still uses angular velocity and angular acceleration through its predictive angle calculations. This provides a form of derivative-like feedback without requiring a separate derivative term in the PID controller.

### 2.7 Predictive Angle Control

One of the problems I encountered during testing was that the motors would sometimes react too late to catch the pendulum. By the time the pendulum had reached a noticeable angle, it was already falling at a significant speed.

To improve this, I implemented a predictive angle calculation using the current angle, angular velocity, and angular acceleration.

Angular acceleration is calculated from the change in angular velocity:

\[
\ddot{\theta}[k]=
\frac{\omega[k]-\omega[k-1]}{\Delta t}
\]

The predicted angle is then calculated using the second-order Taylor polynomial:

\[
\theta_{pred}=
\theta+\dot{\theta}T+
\frac{1}{2}\ddot{\theta}T^2
\]

The prediction time used in the final program was:

\[
T=0.025\text{ s}
\]

This means that the controller estimates where the pendulum will be approximately 25 milliseconds into the future.

The predicted change in angle is limited to six degrees to prevent excessive corrections caused by sudden changes or noisy sensor measurements.

Instead of using only the current angle error for the proportional term, the final controller uses the predicted angle error:

\[
e_{pred}=\theta_{ref}-\theta_{pred}
\]

\[
P=K_pe_{pred}
\]

This allows the motors to start correcting based on how quickly the pendulum is falling rather than waiting for the actual angle to become larger.

For example, if the pendulum is currently tilted by two degrees and falling at 80 degrees per second, with an angular acceleration of 300 degrees per second squared:

\[
\theta_{pred}=
2+80(0.025)+
\frac{1}{2}(300)(0.025)^2
\]

\[
\theta_{pred}=4.094^\circ
\]

The controller would respond to an estimated angle of approximately 4.09 degrees instead of only two degrees.

This was one of the main design choices used to improve the responsiveness of the system.

### 2.8 Accelerometer Jerk and Stability Detection

Another idea I implemented was monitoring how quickly the accelerometer measurements were changing. When the pendulum is relatively stable, I would expect these measurements to change less than when it is falling or experiencing large motor corrections.

The rate of change of acceleration is known as jerk.

\[
j_x=\frac{a_x[k]-a_x[k-1]}{\Delta t}
\]

The same calculation is performed for the Y and Z axes. The magnitude is then calculated using:

\[
j=\sqrt{j_x^2+j_y^2+j_z^2}
\]

Since taking the derivative of a sensor measurement can amplify noise, the calculated jerk is passed through a low-pass filter.

The program uses jerk, angular velocity, and angular acceleration to calculate a general stability indicator.

\[
S=|\dot{\theta}|+
0.02|\ddot{\theta}|+0.1j
\]

A smaller stability value generally indicates that the pendulum is experiencing less movement.

Originally, I also experimented with automatically adjusting the balance point based on these measurements. However, I disabled automatic balance point adjustment in the final version to prevent it from interfering with the directional drift compensation.

Although jerk is still calculated and monitored in the final program, it does not directly control the motor output. A small jerk measurement does not necessarily mean that the pendulum is perfectly balanced.

### 2.9 Directional Drift Compensation

One of the largest issues I encountered was that the pendulum would balance for a short period of time before slowly leaning in one direction. The motors would then continuously drive in that direction until the system eventually became unstable.

Since the motors do not have encoders, I could not directly measure the velocity or position of the base. Instead, I implemented an algorithm that monitors the direction and duration of the motor commands.

If the motor output remains above a specified threshold in the same direction for more than 0.3 seconds, the controller gradually introduces an opposing correction.

The magnitude of this correction is calculated using:

\[
u_{drift}=
K_{drift}(t_{direction}-t_{start})
\]

The correction is applied in the opposite direction of the sustained motor command and is limited to prevent it from overpowering the primary controller.

The final drift compensation parameters were:

| Parameter | Value |
|---|---:|
| Time before drift correction | 0.30 s |
| Drift gain | 45 |
| Maximum opposing PWM | 65 |
| Minimum PWM detection threshold | 25 |
| Drift filter time constant | 0.10 s |
| Drift angle threshold | 5° |
| Drift angular velocity threshold | 25°/s |

The opposing correction is also reduced as the pendulum's predicted angle error or angular velocity increases.

This ensures that the main balancing controller has priority when the pendulum is actively falling. Immediately reversing the motors during a fall could make the system even more unstable.

The drift compensation acts as an approximate secondary feedback system. It is not actual velocity feedback because it monitors motor commands rather than measuring the movement of the base.

### 2.10 Integral Windup Prevention

Another issue that can occur with a PID controller is integral windup. This happens when the integral term continues accumulating error even when the motors are unable to provide any additional power.

To reduce this issue, I limited the integral contribution to a maximum magnitude of 35 PWM units.

The final program also gradually reduces the accumulated integral term using:

\[
I[k]=I[k-1](1-\lambda\Delta t)
\]

Where the integral decay constant is:

\[
\lambda=1.5
\]

The integral term is only allowed to accumulate when the pendulum is relatively close to its desired angle, its angular velocity is low, and the motors have not been driving in the same direction for an extended period.

This helps prevent previous errors from continuing to influence the motor output after the condition that caused the error has changed.

### 2.11 Motor Control

The final motor output is determined by combining the predictive PID controller with the directional drift compensation.

\[
u=P+I+D+u_{drift,active}
\]

The output is limited to a range of -255 to 255. The sign determines the direction of the motors, while the magnitude determines the PWM duty cycle.

Another issue with the motors is that a small PWM signal may not provide enough torque to overcome friction. To account for this, I implemented a smooth friction compensation function:

\[
PWM_{comp}=
25\frac{|u|}{|u|+10}
\]

This compensation is added to the magnitude of the motor command before applying the final PWM limit.

Rather than immediately jumping to a fixed minimum PWM value, this function gradually increases the compensation as the requested motor power increases. The goal is to provide smoother corrections near the balance point while still allowing the motors to provide full power when necessary.

### 2.12 Safety Features

Several safety features were implemented to prevent the motors from continuing to operate when the system becomes unstable.

The motors are disabled if:

- The estimated pendulum angle exceeds 35 degrees.
- The control loop experiences a delay greater than 20 milliseconds.
- Invalid sensor or calculated values are detected.
- A detected I2C communication timeout occurs.
- The character `s` is received through the serial monitor.

Once a safety condition is triggered, the motors remain disabled until the Arduino is reset.

### 2.13 Final Design Specifications

| Parameter | Final Value |
|---|---:|
| Target control frequency | 450 Hz |
| Control period | 2.222 ms |
| I2C communication frequency | 400 kHz |
| Configured IMU sample rate | 1,000 Hz |
| Accelerometer filter bandwidth | Approximately 184 Hz |
| Accelerometer range | ±4 g |
| Gyroscope range | ±500°/s |
| Proportional gain | 36.0 |
| Integral gain | 5.7 |
| Derivative gain | 0.0 |
| Prediction time | 25 ms |
| Maximum predicted angle change | 6° |
| Maximum PWM | 255 |
| Integral limit | ±35 |
| Maximum drift correction | 65 PWM |
| Fall protection angle | 35° |
| Serial baud rate | 250000 |
| Target telemetry frequency | 10 Hz |

### 2.14 Validation and Testing

Most of the validation for this project was performed through physical testing of the pendulum.

I started by testing the motors independently to make sure that the motor shield, wiring, and direction signals were working correctly. Once the motors were functioning, I began testing the accelerometer and gyroscope measurements to determine how the sensor responded to changes in the angle.

After implementing the initial PID controller, I repeatedly adjusted the gains and observed the response of the system. I looked at how quickly the motors reacted, how much the pendulum oscillated, and whether the system was able to remain upright.

Throughout testing, I increased the target control frequency from 100 Hz to 250 Hz, then to 400 Hz, and finally to 450 Hz.

I also monitored the sensor measurements and controller output through the Arduino serial monitor. This allowed me to observe the calculated angle, predicted angle, angular velocity, jerk, motor output, drift correction, and estimated control frequency.

The final PID gains were selected through experimental fine-tuning rather than through an analytical PID tuning method.

### 2.15 Reproducing the Project

To reproduce this project:

1. Construct the pendulum structure and attach it to the motorized base.
2. Mount the MPU6050 securely at the top of the pendulum.
3. Connect the MPU6050 and Monster Moto Shield according to the circuit diagram.
4. Install the Arduino IDE and the required libraries:
   - Wire
   - Adafruit MPU6050
   - Adafruit Unified Sensor
   - Adafruit BusIO
5. Upload the source code provided in this repository.
6. Set the serial monitor baud rate to 250000.
7. Hold the pendulum upright and stationary during startup calibration.
8. With the pendulum supported and the wheels clear of the ground, verify that the motors respond in the direction that the pendulum is falling.
9. Adjust the controller gains if necessary based on the weight, dimensions, and motor characteristics of the constructed system.
10. Perform balancing tests in a clear area with an accessible motor power cutoff.

The final gains used in my project may not work exactly the same on another pendulum because differences in weight distribution, motor torque, friction, and physical dimensions will affect the dynamics of the system.

## 3. Results and Discussion

### 3.1 Experimental Results

Throughout the development of this project, I was able to get the pendulum to actively respond to changes in its angle and balance itself for short periods of time.

The initial controller was relatively slow and would sometimes fail to provide a correction before the pendulum had already fallen too far. Increasing the control frequency and implementing predictive angle control were changes made to address this issue.

The final controller was designed to operate at approximately 450 Hz and uses the experimentally determined PID gains of 36.0, 5.7, and 0.0.

| Design Feature | Initial Design | Final Design |
|---|---|---|
| Target control frequency | 100 Hz | 450 Hz |
| Control period | 10 ms | 2.22 ms |
| Control strategy | Basic PID | Predictive PID |
| Sensor filtering | Complementary filter | Adaptive complementary filter |
| Angular acceleration feedback | No | Yes |
| Jerk monitoring | No | Yes |
| Directional drift compensation | No | Yes |
| Integral decay | No | Yes |
| Motor friction compensation | Fixed minimum PWM | Smooth compensation |

The final target control frequency is 4.5 times higher than the initial controller frequency. This reduces the intended time between motor corrections by approximately 77.8%.

**Figure 4: Pendulum Angle During Testing**

[Insert serial plot or experimental data here]

**Figure 5: Motor PWM and Drift Compensation During Testing**

[Insert serial plot or experimental data here]

### 3.2 Technical Challenges

The largest challenge throughout this project was getting the system to respond quickly enough without making the corrections too aggressive.

Increasing the proportional gain made the motors respond more strongly, but excessive corrections could also cause the pendulum to oscillate. On the other hand, if the motor power was too low, the controller would not be able to catch the pendulum before it fell.

Another major issue was that the accelerometer measurements were affected by the movement of the motors. Since the accelerometer was located at the top of the pendulum, its measurements contained the effects of both gravity and the movement of the system. This made it difficult to determine the exact angle using only the accelerometer.

The complementary filter helped address this problem by combining accelerometer measurements with gyroscope measurements. Predictive angle control was also introduced to account for the speed at which the pendulum was falling.

The lack of motor encoders was another significant limitation. Without encoders, I was unable to directly determine the position or velocity of the base. This made it difficult to prevent the pendulum from slowly traveling in one direction.

The directional drift compensation algorithm was developed as an attempt to reduce this issue using the hardware that was already available.

### 3.3 Interpretation of Results

One of the main things I learned from this project was that increasing the PID gains alone is not necessarily enough to improve the stability of a system.

The speed of the control loop, accuracy of the sensor measurements, filtering delays, and physical characteristics of the motors all have a significant effect on how the system responds.

The predictive controller is particularly useful because it accounts for how quickly the angle is changing. Even though my final derivative gain is zero, the proportional controller is responding to a predicted angle that already contains angular velocity and angular acceleration information.

The directional drift compensation also demonstrates why controlling the angle of an inverted pendulum is not necessarily the same as controlling the entire system. It is possible for the pendulum to remain close to upright while the base continues moving in one direction.

A complete control system would ideally account for four state variables:

\[
\mathbf{x}=
\begin{bmatrix}
x\\
\dot{x}\\
\theta\\
\dot{\theta}
\end{bmatrix}
\]

These represent the position, velocity, angle, and angular velocity of the system.

My final controller primarily focuses on controlling the angle and angular velocity while using motor command history as an approximation of base movement.

### 3.4 Limitations

Although the project demonstrated active balancing, there are still several limitations to the current design.

- The motors do not have encoders, preventing direct position and velocity feedback.
- The accelerometer is affected by the linear and rotational acceleration of the pendulum.
- The predictive angle calculation assumes approximately constant angular acceleration over a short period.
- The drift compensation algorithm cannot directly determine the actual movement of the base.
- The PID gains were determined experimentally rather than through a complete mathematical model.
- The actual control frequency depends on the processing time of the Arduino.
- The system does not have a guaranteed ability to recover from large disturbances.

The project was primarily evaluated through physical testing rather than through a complete mathematical simulation. Because of this, a quantitative comparison between theoretical, simulated, and experimental performance was not completed.

## 4. Conclusion

For this project, I designed and implemented an inverted pendulum that uses a predictive PID-based controller to actively balance itself. The system combines accelerometer and gyroscope measurements to estimate the angle of the pendulum and uses this information to determine the direction and power of two DC motors.

Throughout the development of the project, I made several improvements to the original controller, including increasing the control frequency, implementing predictive angle control, improving sensor filtering, adding integral windup prevention, and developing a directional drift compensation algorithm.

The final PID gains of 36.0, 5.7, and 0.0 were determined through repeated testing and fine-tuning of the physical device.

Overall, I was able to demonstrate active balancing and apply several of the control systems concepts that we learned throughout the semester. However, maintaining stable balancing for an extended period of time and preventing the base from continuously moving remain challenges with the current hardware.

If I were to continue working on this project, the first improvement I would make would be adding motor encoders. This would allow me to directly measure the position and velocity of the base rather than estimating movement from motor commands.

I would also look into implementing a full-state feedback controller or a linear quadratic regulator (LQR). These control methods would allow the controller to account for the position, velocity, angle, and angular velocity of the system at the same time.

This project gave me a better understanding of the differences between designing a theoretical control system and implementing one on an actual physical device. It also demonstrated the importance of sensor accuracy, real-time processing, feedback, and experimental tuning when designing a control system.

## 5. References

[1] K. Ogata, *Modern Control Engineering*, 5th ed. Prentice Hall, 2010.

[2] University of Michigan, Control Tutorials for MATLAB and Simulink, “Inverted Pendulum: System Modeling.”  
https://ctms.engin.umich.edu/CTMS/index.php?example=InvertedPendulum&section=SystemModeling

[3] InvenSense, *MPU-6000 and MPU-6050 Product Specification*.

[4] Adafruit, “Adafruit MPU6050 Arduino Library.”  
https://github.com/adafruit/Adafruit_MPU6050

[5] Arduino, “analogWrite() Reference.”  
https://docs.arduino.cc/language-reference/en/functions/analog-io/analogWrite/

[6] SparkFun Electronics, “Monster Moto Shield.”  
https://www.sparkfun.com/products/10182

[7] Arduino, “Wire Library.”  
https://docs.arduino.cc/language-reference/en/functions/communication/wire/

[8] OpenAI, ChatGPT, assistance with Arduino controller development, debugging, and project documentation, December 2026.
