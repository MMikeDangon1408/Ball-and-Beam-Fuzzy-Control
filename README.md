# Ball & Beam Fuzzy Control

A course project for **Introduction to Intelligent Control** at Ho Chi Minh City University of Technology, VNU-HCM. The STM32F407 measures the cart's position along the beam with an HC-SR04 ultrasonic sensor, computes a PD or Sugeno fuzzy control command, and drives the MG995 servo with PWM. The repository includes the Keil and STM32CubeMX firmware project, a Simulink model, and a MATLAB GUI for sending commands, monitoring the response, and saving logs.

## Firmware flowcharts

- **Version included with the firmware.** Download the HTML file and open it in a browser. Its 14 flowcharts cover peripheral initialization in `main()`, USART2 commands, ECHO measurement, sample validation, PD control, Sugeno inference, stall compensation, and PWM updates on TIM1. Select a function name in a diagram to view its source code. [Open the HTML file in the repository][flow-html]
- **Online version.** This version illustrates the same program flow and shows the PD setting used when the page was created, $K_p=5.8$. The HTML file in the repository shows the current firmware setting of $K_p=3.8$. [View the online flowcharts][flow-online]

~~~mermaid
flowchart TD
    A["main() initializes peripherals"] --> B["Beam_Task() handles USART2"]
    R["Position setpoint r_mm"] --> C["update() validates position and filters velocity"]
    B -->|"Measurement due"| S["Sonar_ReadUs() measures ECHO with TIM2"]
    S --> C
    C -->|"Mode P, valid sample"| P["PD control"]
    C -->|"Mode F, valid sample"| F["Sugeno control, stall compensation, and angle rate limiting"]
    P --> M["Servo_CommandRad()"]
    F --> M
    M -->|"TIM1 CH1 generates PWM"| X["MG995 tilts the beam"]
    X -->|"New cart position"| S
~~~

## Repository structure

| Component | Files and folders |
| --- | --- |
| Flowcharts and source browser | [docs/index.html][flow-html] |
| STM32F407 firmware | [Ball_and_Beam_test][firmware] · [Keil project][keil] · [CubeMX configuration][ioc] |
| Sugeno simulation | [Car_and_Beam][simulation] · [FUzzy_Controller.slx][simulink] · [Fuzzy.fis][fis] |
| Control interface and data logging | [BallBeamGUI.m][gui] · [GUI guide][gui-guide] |
| Datasheets and course materials | [Datasheet][datasheet] · [Reference_Paper][papers] |

## STM32F407 firmware

| Hardware | Connections and configuration |
| --- | --- |
| HC-SR04 | TRIG on `PB0`, ECHO on `PB1`. TIM2 measures the ECHO pulse width with a 1 µs timer tick. |
| MG995 | `PE9`, `TIM1_CH1`. PWM runs at 50 Hz and the `CCR1` register sets the pulse width. |
| USB–UART adapter | USART2 TX on `PA2` and RX on `PA3`. **115200 baud, 8N1**. |

Timer and UART settings are defined in [tim.c][tim], [usart.c][usart], and [Ball_and_Beam_test.ioc][ioc].

### Position measurement and control

`Beam_Task()` schedules measurements at a nominal interval of **70 ms**. `Sonar_PositionMm()` converts ECHO pulse width to position by linear interpolation. Calibration point A is at 0 mm and point B is at 250 mm, as defined by `BB_SPAN_MM`. Given an ECHO pulse width $w$ and calibrated pulse widths $a$ and $b$, the position is $x_{\mathrm{mm}}=250(w-a)/(b-a)$.

`update()` estimates velocity from the position difference between two valid samples and applies a first-order filter to obtain $\hat v$. Both controllers use a position error in meters, $e=10^{-3}(r_{\mathrm{mm}}-x_{\mathrm{mm}})$, and a velocity feedback term $\mathrm{de}=-\hat v$.

| Mode | Angle calculation |
| --- | --- |
| `P` | Discrete-time PD control with $\theta_P=-K_pe+K_d\hat v$. The default gains are $K_p=3.8$ and $K_d=1.8$. |
| `F` | Normalize the inputs using $E=e/0.048$ and $\mathrm{DE}=\mathrm{de}/0.109$, then clamp both to $[-1,1]$. The Sugeno FIS evaluates **25 rules**. The firmware converts its output $u$ to an angle in radians using $\theta_{\mathrm{FIS}}=-0.4363323u$. |

In mode `F`, `stuck_update()` monitors the filtered position to detect a stuck cart and uses separate settings for the raised section of the track at **80–120 mm**. The firmware adds the compensation angle to the fuzzy command, limits the angle's slew rate to **1.5 rad/s**, and then adds the kick angle. `Servo_CommandRad()` maps the commanded angle to a PWM pulse width by interpolating between two calibrated endpoints around the default level pulse of **1470 µs**.

| Source file | Purpose |
| --- | --- |
| [main.c][main-c] · [ball_beam.c][beam-c] | Peripheral setup, command handling, sample validation, control, and stall compensation. |
| [hcsr04.c][sonar-c] · [mg995.c][servo-c] | ECHO measurement, position interpolation, and angle-to-PWM conversion. |
| [beam_config.h][beam-config] | Calibration points, servo settings, gains, measurement interval, and stall compensation thresholds. |
| [beam_fis_table.h][fis-header] | Membership function parameters for the two inputs and the table of constant consequents for the 25 rules. Both `BB_HAS_FIS` and `BB_FIS_MF` are enabled. |

### Build and operate

1. Open [Ball_and_Beam_test.uvprojx][keil] in **Keil µVision 5**, select **Build Target**, and flash the firmware to the STM32. The project uses **Arm Compiler 5.06 update 6** and **Keil STM32F4xx_DFP 3.1.1** for the STM32F407VGTx.
2. Connect over UART at **115200 baud, 8N1**. Send `?` to display the command list and `S` to return the servo to its level position.
3. To calibrate, place the cart at A and send `A`, then place it at B and send `B`. Use `V` to check the reading at a known position. Each calibration run attempts 21 measurements and uses the median when at least 17 are valid.
4. Set a target position. For example, send `R100;` to command 100 mm from A. Once the board has a valid position sample, send `P` or `F` to start closed-loop control.

| Command | Action |
| --- | --- |
| `A`, `B`, `V` | Capture the two ECHO calibration points or verify a calibrated position reading. |
| `R<mm>;` | Set the target in millimeters, for example `R100;`. The startup setpoint is 125 mm. |
| `1`, `2`, `3` | Recall preset setpoints. By default, `2` selects 200 mm and `3` selects 50 mm. Set `BB_REF1_MM` before using `1`. |
| `P`, `F` | Run PD or Sugeno fuzzy control. |
| `K` | Toggle stall compensation and the kick in mode `F`. |
| `N`, `+`, `-` | Return to level or adjust the servo pulse width in manual mode. |
| `S`, `X` | Stop closed-loop control. `S` commands the level pulse and `X` disables PWM. |

In automatic mode, the firmware holds the previous PWM command on the first invalid ECHO sample. After two consecutive invalid samples, it returns the servo to its level position and switches to mode `M`. The standard log contains `t_ms`, `r_mm`, `x_mm`, `v_mm_s`, `ok`, and `pwm_us`. Mode `F` also logs `E_milli`, `DE_milli`, `u_milli`, and angle values in millidegrees for the requested fuzzy angle, rate-limited angle, compensation angle, and kick angle. [Program flow and logging details][flow-html]

## Simulation and MATLAB GUI

**Simulink.** From the repository root in MATLAB R2024b, run the commands below and select **Run** in Simulink. `thongso.m` loads the cart-and-beam model parameters and declares a sample period of $T_s=0.01$ s. The included Sugeno FIS has two inputs, `e` and `de`, and 25 rules. [Model and parameter files][simulation]

~~~matlab
cd(fullfile('Ball-and-Beam-Fuzzy-Control', 'Ball_Beam', ...
            'Ball-and-Beam-Fuzzy-Control', 'Car_and_Beam'))
thongso
open_system('FUzzy_Controller')
~~~

**MATLAB GUI.** Return to the repository root and run the commands below, or open `Mo_Ball_Beam_GUI.cmd` in the `Ball_Beam` folder. Use demo mode to preview simulated data. For live measurements, close Hercules if it is using the COM port, connect the board, and use the GUI to set the target position, monitor the response, export a CSV file, or save a figure. The FIS tab requires **Fuzzy Logic Toolbox**. [GUI guide][gui-guide]

~~~matlab
cd(fullfile('Ball-and-Beam-Fuzzy-Control', 'Ball_Beam'))
BallBeamGUI
~~~

## References and licenses

- Cristiano Osinski et al., *Control of Ball and Beam System Using Fuzzy PID Controller*, INDUSCON 2018. [DOI 10.1109/INDUSCON.2018.8627251](https://doi.org/10.1109/INDUSCON.2018.8627251)
- [Repository MIT License][license]
- Bundled library licenses. [STM32F4 HAL][hal-license] · [CMSIS][cmsis-license] · [CMSIS Device][device-license]

[flow-html]: docs/index.html
[flow-online]: https://so-do-stm32-ball-and-beam.juicygoat16.chatgpt.site
[firmware]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test
[keil]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/MDK-ARM/Ball_and_Beam_test.uvprojx
[ioc]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Ball_and_Beam_test.ioc
[simulation]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Car_and_Beam
[simulink]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Car_and_Beam/FUzzy_Controller.slx
[fis]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Car_and_Beam/Fuzzy.fis
[gui]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/BallBeamGUI.m
[gui-guide]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/HUONG_DAN_GUI.md
[datasheet]: Ball-and-Beam-Fuzzy-Control/Datasheet
[papers]: Ball-and-Beam-Fuzzy-Control/Reference_Paper
[main-c]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/main.c
[beam-c]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/ball_beam.c
[sonar-c]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/hcsr04.c
[servo-c]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/mg995.c
[tim]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/tim.c
[usart]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/usart.c
[beam-config]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Inc/beam_config.h
[fis-header]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Inc/beam_fis_table.h
[license]: LICENSE
[hal-license]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Drivers/STM32F4xx_HAL_Driver/LICENSE.txt
[cmsis-license]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Drivers/CMSIS/LICENSE.txt
[device-license]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt
