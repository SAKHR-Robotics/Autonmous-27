# Mars Rover — Embedded Drive Control System

ROS 2 Jazzy · Jetson Orin Nano · STM32 · micro-ROS · Hoverboard FOC

> **Status:** Implementation and bench-testing guide, not a validated production controller. The external STM32 model, hoverboard PCB revision, battery ratings and motor ratings must be recorded before wiring or flashing. Steering actuator control is outside this drive-system guide.

## 1. System architecture

```mermaid
flowchart TD
    A[ROS 2 navigation / teleoperation] -->|cmd_vel| B[Rover kinematics]
    B -->|Four wheel commands| C[micro-ROS Agent on Jetson]
    C <-->|USB CDC / XRCE-DDS| D[External STM32]
    D <-->|UART 1| E[Front hoverboard FOC controller]
    D <-->|UART 2| F[Rear hoverboard FOC controller]
    E --> FL[Front left BLDC]
    E --> FR[Front right BLDC]
    F --> RL[Rear left BLDC]
    F --> RR[Rear right BLDC]
    B --> G[Separate steering subsystem]
    H[Hardware emergency stop] --> I[Drive power / safety interlock]
    I --> E
    I --> F
```

The Jetson computes motion targets; the external STM32 translates them into motor-controller packets and supervises communications; each hoverboard controller performs its own FOC and reads motor Hall sensors. USB carries micro-ROS traffic, while UART carries the hoverboard-specific binary protocol. Do not connect motor phases to the external STM32.

| Layer | Interface | Responsibility |
|---|---|---|
| Jetson | ROS 2 Jazzy | Navigation, kinematics, command publication |
| External STM32 | USB CDC, two UARTs | micro-ROS client, packet generation, watchdog |
| Two hoverboard boards | UART, phases, Hall signals | Closed-loop motor control and telemetry |
| Steering subsystem | To be defined | Four independent steering angles |

## 2. Hardware and software prerequisites

- Jetson Orin Nano Developer Kit with ROS 2 Jazzy already installed; Ubuntu laptop with Jazzy for first tests.
- External STM32 with native USB device support, sufficient RAM/flash for FreeRTOS and micro-ROS, and two available UARTs.
- Two compatible dual-motor hoverboard mainboards, four matched BLDC motors and Hall harnesses.
- ST-Link SWD programmer, USB data cable, multimeter, ideally a logic analyzer.
- Rated motor supply, fuse, BMS compatible with regeneration, emergency stop and suitable power switching/protection.

| Tool | Runs on | Purpose |
|---|---|---|
| [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html) | Development PC | Write/build/debug external STM32 firmware |
| [STM32CubeMX](https://www.st.com/en/development-tools/stm32cubemx.html) | Development PC | Select MCU, pins, clocks and middleware; integrated in many CubeIDE versions |
| [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html) | Development PC | Inspect, erase, program and verify supported STM32 devices |
| [Docker Desktop](https://docs.docker.com/desktop/) | Windows development PC | Build the micro-ROS static library |
| [Git](https://git-scm.com/) | PC / Jetson | Download and version source |
| [VS Code](https://code.visualstudio.com/) + [PlatformIO](https://platformio.org/install/ide?install=vscode) | Development PC | Build hoverboard firmware |
| micro-ROS Agent | Ubuntu / Jetson | Bridge MCU client to ROS 2 |

Record the exact MCU part numbers, PCB revisions, firmware commit hashes, UART pins, voltage levels, battery and motor ratings in the project log. Do not infer pinouts from wire colors.

## 3. Implementation order

1. Flash a blinking LED on the external STM32.
2. Enumerate its USB CDC interface on Ubuntu.
3. Build micro-ROS and control the LED from ROS 2.
4. Build and flash the compatible hoverboard controller firmware.
5. Verify the STM32 UART packets with a logic analyzer, then test one hoverboard with wheels raised.
6. Integrate ROS commands and the periodic UART task.
7. Add feedback, the second controller and coordinated safety handling.
8. Repeat tests on Jetson before ground operation.

## 4. Install and verify development tools

On Windows install CubeIDE, CubeProgrammer, Git, Docker Desktop (Linux containers, WSL 2 backend where supported), VS Code and its PlatformIO extension. Install the ST-Link driver if needed. Start Docker Desktop and run in PowerShell:

```powershell
docker version
docker run --rm hello-world
git --version
```

The hello-world output confirms Docker can run a container. Docker builds the library on the PC; it does not run on the STM32. The MCU runs compiled firmware. Jetson runs the Agent, not the STM32 library builder.

## 5. Configure the external STM32 with CubeMX / CubeIDE

Create a C project called `Rover_Drive_Controller`, selecting the actual MCU or board. Use the integrated configuration editor or generate a CubeIDE project with standalone CubeMX. In the `.ioc` file configure:

| Setting | Suggested configuration |
|---|---|
| SYS debug | Serial Wire (SWD) |
| LED GPIO | Output, label `TEST_LED`, actual board pin |
| USB / USB_OTG_FS | USB device / device-only |
| USB device middleware | CDC virtual COM port |
| USB clock | Valid 48 MHz clock using MCU-supported source |
| FreeRTOS | CMSIS-RTOS v2, micro-ROS task stack initially 16 KiB if RAM permits |
| HAL timebase | Separate supported timer, e.g. TIM6, if required by RTOS setup |
| USART1 | Asynchronous, 115200, 8N1, no flow control, TX/RX |
| USART2 | Same; reserved for rear controller |

USART numbers are examples on the external MCU, independent of the hoverboard's own USART numbering. Check pin conflicts and actual clock tree. Configure the FreeRTOS heap based on measured usage; check whether stack fields are in bytes or words. If your board only exposes ST-Link VCP, use the UART transport instead and reserve another UART for it. Do not combine the USB and UART transport implementations.

Generate code. Preserve custom changes inside USER CODE sections or separate files. Before enabling motor outputs, test the LED by toggling it every 500 ms in a temporary bare-metal loop or RTOS task:

```c
HAL_GPIO_TogglePin(TEST_LED_GPIO_Port, TEST_LED_Pin);
// HAL_Delay(500) in bare metal; osDelay(500) with a 1 kHz RTOS tick.
```

### 5.1 Flash external STM32 using CubeProgrammer

Connect ST-Link SWDIO, SWCLK, GND and the correct target voltage reference according to the board/programmer documentation. Power the target from a supported supply; avoid conflicting supplies. In CubeIDE build the project, find `Debug/Rover_Drive_Controller.elf`, then in CubeProgrammer choose ST-LINK, connect, open the ELF, program and verify. ELF includes load addresses; for raw binary use the correct target flash address (commonly `0x08000000`, but verify the linker script). Reset and confirm blinking. CubeIDE Run/Debug can also flash via ST-Link.

### 5.2 Verify USB CDC

Flash the generated USB CDC project; ensure `MX_USB_DEVICE_Init()` executes. On Ubuntu connect the MCU's **native USB data port**:

```bash
lsusb
ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
sudo dmesg -w
```

Expected: a new `/dev/ttyACM0` or similar. If absent, check clock configuration, cable, USB port, initialization and board schematic. Stop `dmesg` with Ctrl+C.

## 6. Build the micro-ROS library using Docker

Official integration repository: [micro_ros_stm32cubemx_utils, Jazzy](https://github.com/micro-ROS/micro_ros_stm32cubemx_utils/tree/jazzy).

From PowerShell in the CubeIDE project directory (the directory containing the `.ioc` file):

```powershell
git clone -b jazzy https://github.com/micro-ROS/micro_ros_stm32cubemx_utils.git
docker pull microros/micro_ros_static_library_builder:jazzy
```

Build the ordinary CubeIDE project once to generate compiler settings. Then run:

```powershell
docker run --rm -v "${PWD}:/project" --env MICROROS_LIBRARY_FOLDER=micro_ros_stm32cubemx_utils/microros_static_library_ide microros/micro_ros_static_library_builder:jazzy
```

Confirm that `micro_ros_stm32cubemx_utils/microros_static_library_ide/libmicroros/` contains `libmicroros.a` and `include/`. If the builder fails to find compiler flags, check the Jazzy repository instructions and generated build configuration; the library must match the target CPU/FPU/ABI. Do not reuse a library compiled for a different MCU.

In CubeIDE Project Properties → C/C++ Build → Settings → Tool Settings:

- MCU GCC Compiler → Include paths: add the generated `libmicroros/include` directory.
- MCU GCC Linker → Libraries: add `microros` (without `lib` or `.a`) and the `libmicroros` directory to the library search path.
- Compile the required utility files from `extra_sources`: `microros_time.c`, `microros_allocators.c`, `custom_memory_manager.c`, and `microros_transports/usb_cdc_transport.c`. Use linked source files or copy them into Core/Src, not both. Follow the branch's instructions for generated CDC callbacks; avoid duplicate strong definitions. Do not compile the other transport implementations.

Rebuild after any MCU, ABI or middleware configuration change. The upstream Jazzy sample is the authority for allocator and transport declarations. Keep the utility repository commit recorded in the project.

## 7. Install micro-ROS Agent on Ubuntu / Jetson

The native build is recommended because it uses the installed ROS distribution and host architecture. Run these commands on the Ubuntu laptop first and repeat on Jetson after the bench tests.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y git python3-rosdep python3-colcon-common-extensions
mkdir -p ~/microros_ws/src
cd ~/microros_ws
git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
# Only if rosdep has never been initialized:
# sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -y --rosdistro jazzy
colcon build
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/local_setup.bash
```

Give the Linux user access to serial devices, then log out and back in:

```bash
sudo usermod -aG dialout "$USER"
ls -l /dev/serial/by-id/ /dev/ttyACM* 2>/dev/null
```

Start the Agent in terminal 1 (substitute the actual device):

```bash
source /opt/ros/jazzy/setup.bash
source ~/microros_ws/install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -v6
```

Optional Linux Docker Agent, if an image exists for the host architecture and Docker is installed there:

```bash
docker run --rm -it --net=host --device=/dev/ttyACM0 microros/micro-ros-agent:jazzy serial --dev /dev/ttyACM0 -v6
```

Use one Agent per serial device; do not run both methods simultaneously. Use the same ROS_DOMAIN_ID for Agent and ROS nodes (default 0). A persistent `/dev/serial/by-id/` path is preferable where available. On Jetson verify `uname -m` and the ROS environment before building; do not reinstall the OS just for this guide.

## 8. First micro-ROS firmware: LED subscriber

Use the upstream [sample_main.c](https://github.com/micro-ROS/micro_ros_stm32cubemx_utils/blob/jazzy/sample_main.c) as the starting point for transport and allocator initialization. In the generated FreeRTOS source (`freertos.c` or equivalent), add the headers and callback below in USER CODE sections. Retain the sample's declarations for `cubemx_transport_*` and `microros_*` functions and the generated USB initialization. Replace the sample publisher/executor with the subscriber below.

```c
#include "main.h"
#include "cmsis_os2.h"
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/bool.h>

static std_msgs__msg__Bool led_msg;
static void led_callback(const void *input)
{
    const std_msgs__msg__Bool *m = input;
    HAL_GPIO_WritePin(TEST_LED_GPIO_Port, TEST_LED_Pin,
                      m->data ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
#define RCCHECK(call) do { if ((call) != RCL_RET_OK) Error_Handler(); } while (0)
```

In `StartDefaultTask`, after the generated USB initialization:

```c
rmw_uros_set_custom_transport(true, NULL,
    cubemx_transport_open, cubemx_transport_close,
    cubemx_transport_write, cubemx_transport_read);

rcl_allocator_t a = rcutils_get_zero_initialized_allocator();
a.allocate = microros_allocate;
a.deallocate = microros_deallocate;
a.reallocate = microros_reallocate;
a.zero_allocate = microros_zero_allocate;
if (!rcutils_set_default_allocator(&a)) Error_Handler();
while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) osDelay(500);
a = rcl_get_default_allocator();
rclc_support_t support;
rcl_node_t node = rcl_get_zero_initialized_node();
rcl_subscription_t sub = rcl_get_zero_initialized_subscription();
rclc_executor_t exec = rclc_executor_get_zero_initialized_executor();
RCCHECK(rclc_support_init(&support, 0, NULL, &a));
RCCHECK(rclc_node_init_default(&node, "rover_stm32", "", &support));
RCCHECK(rclc_subscription_init_default(&sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/led_control"));
RCCHECK(rclc_executor_init(&exec, &support.context, 1, &a));
RCCHECK(rclc_executor_add_subscription(&exec, &sub, &led_msg,
    led_callback, ON_NEW_DATA));
for (;;) {
    rclc_executor_spin_some(&exec, RCL_MS_TO_NS(10));
    osDelay(10);
}
```

Build and flash the external MCU. In terminal 2, with Agent running:

```bash
source /opt/ros/jazzy/setup.bash
ros2 node list
ros2 topic list
ros2 topic pub --once /led_control std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /led_control std_msgs/msg/Bool '{data: false}'
```

Expected: `/rover_stm32` appears and the LED changes state. Reverse the GPIO states if the LED is active-low. This demo does not implement automatic Agent reconnection.

## 9. Prepare the hoverboard FOC firmware

Use [EFeru hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC). Verify the actual MCU and PCB against supported hardware first. Some GD32 boards require a different programming tool; CubeProgrammer support must not be assumed.

```bash
git clone https://github.com/EFeru/hoverboard-firmware-hack-FOC.git
cd hoverboard-firmware-hack-FOC
git rev-parse HEAD
```

Open this folder in VS Code with PlatformIO. In `platformio.ini`, select `VARIANT_USART` as the default environment. In `Inc/config.h` edit existing definitions rather than creating duplicates:

```c
#define CTRL_TYP_SEL FOC_CTRL
#define CTRL_MOD_REQ SPD_MODE
```

Within the `VARIANT_USART` configuration enable:

```c
#define CONTROL_SERIAL_USART2 0
#define FEEDBACK_SERIAL_USART2
#define TANK_STEERING
```

Disable conflicting control/debug definitions on the same port. Verify `USART2_BAUD` is 115200, and review `I_MOT_MAX`, `I_DC_MAX`, `N_MOT_MAX`, direction settings, input calibration and field weakening. Leave field weakening disabled during initial testing. Set current and speed limits from the actual hardware ratings; no universal safe numerical setting can be provided without those ratings. `TANK_STEERING` means independent motor input channels, not that the rover must use skid steering.

Build in the PlatformIO terminal:

```bash
pio run -e VARIANT_USART
```

Expected binary: `.pio/build/VARIANT_USART/firmware.bin`.

### 9.1 Flash hoverboard firmware

Consult the [upstream flashing guide](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Compiling-and-flashing-the-firmware) for the exact board. Disconnect motor power while making wiring changes. Attach SWDIO, SWCLK and GND to the verified debugging header. Never power the hoverboard mainboard from the programmer's 3.3 V output. Use the board's rated power source and follow its power-latch procedure during flashing. Keep wheels restrained and lifted.

If supported by CubeProgrammer, select ST-LINK, connect, read device identification, back up original flash if readable, open `firmware.bin`, verify the flash base address (typically `0x08000000` on supported STM32F103 targets), program, verify and reset. Alternatively use PlatformIO upload if configured for the correct programmer/target. Readout protection removal can erase the original firmware; do not unlock until compatibility and loss of the original firmware are understood. Record the firmware hash and configuration for both boards.

## 10. Wire external STM32 to hoverboard

```text
External STM32 USART1             Front hoverboard USART2
TX ------------------------------ RX
RX ------------------------------ TX
GND ----------------------------- GND
                                  Sensor power: NOT CONNECTED

External STM32 USART2             Rear hoverboard USART2
TX ------------------------------ RX
RX ------------------------------ TX
GND ----------------------------- GND
                                  Sensor power: NOT CONNECTED
```

Verify both logic levels before connection. The sensor cable can carry about 15 V; even ground and power wire colors may be swapped on some boards. Never connect its supply pin to the STM32. Use short protected signal wiring for bench tests; evaluate differential or isolated UART extension for long/noisy rover wiring. Design grounding and power paths to avoid motor current flowing through signal grounds. Connect each motor's three phases and Hall harness to the matching controller outputs according to the verified board diagram. Do not hot-plug motor or Hall connections.

## 11. Hoverboard UART packet

The normal command frame has four 16-bit fields, transmitted little-endian at 115200 baud, 8 data bits, no parity, one stop bit. The first field is the synchronization word, followed by two signed commands and a checksum.

| Field | Type | Bytes | Meaning with independent control |
|---|---|---:|---|
| start | uint16_t | 2 | 0xABCD |
| steer | int16_t | 2 | First motor command (verify left mapping) |
| speed | int16_t | 2 | Second motor command (verify right mapping) |
| checksum | uint16_t | 2 | XOR of previous fields |

Example: left = 100, right = 200 (arithmetic example, not a first motor test).

```text
start    = 0xABCD
left     = 0x0064
right    = 0x00C8
checksum = 0xABCD XOR 0x0064 XOR 0x00C8 = 0xAB61
Wire bytes: CD AB | 64 00 | C8 00 | 61 AB
```

The lower byte of each word is transmitted first. A negative signed value uses two's complement (e.g. -100 = 0xFF9C). XOR detects some transmission errors, not all. The command range is nominally -1000 to +1000; it is not automatically an RPM value. Calibrate speed-mode scaling and physical direction.

| Left | Right | Frame (hex) |
|---:|---:|---|
| 0 | 0 | CD AB 00 00 00 00 CD AB |
| 20 | 0 | CD AB 14 00 00 00 D9 AB |
| 0 | 20 | CD AB 00 00 14 00 D9 AB |
| 100 | 200 | CD AB 64 00 C8 00 61 AB |
| 100 | -100 | CD AB 64 00 9C FF 35 54 |

Upstream source navigation: `Inc/config.h` (settings), `Inc/util.h` and `Src/util.c` (search `SerialCommand` and receive processing), `Src/main.c` (motor mapping and feedback), and the Arduino example linked from the [USART wiki](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Variant-USART). Check the exact checked-out revision rather than relying on fixed line numbers.

## 12. Implement the STM32 UART driver

Create `Core/Inc/hoverboard.h`:

```c
#ifndef HOVERBOARD_H
#define HOVERBOARD_H
#include "main.h"
#include <stdint.h>
HAL_StatusTypeDef Hoverboard_Send(UART_HandleTypeDef *uart,
                                int16_t left, int16_t right);
#endif
```

Create `Core/Src/hoverboard.c`:

```c
#include "hoverboard.h"
static int16_t clamp(int16_t x)
{
    if (x > 1000) return 1000;
    if (x < -1000) return -1000;
    return x;
}
static void put16(uint8_t *p, uint16_t x)
{
    p[0] = (uint8_t)(x & 0xFFu);
    p[1] = (uint8_t)(x >> 8);
}
HAL_StatusTypeDef Hoverboard_Send(UART_HandleTypeDef *uart,
                                int16_t left, int16_t right)
{
    const uint16_t start = 0xABCDu;
    uint16_t l = (uint16_t)clamp(left);
    uint16_t r = (uint16_t)clamp(right);
    uint16_t checksum = start ^ l ^ r;
    uint8_t packet[8];
    put16(packet, start);
    put16(packet + 2, l);
    put16(packet + 4, r);
    put16(packet + 6, checksum);
    return HAL_UART_Transmit(uart, packet, sizeof(packet), 5);
}
```

With motor power disconnected, use a logic analyzer set to 115200 8N1 to check the output of `Hoverboard_Send(&huart1, 0, 0)`. For a bench-only motor test send zero frames periodically, then use a small bounded command under supervision. Keep wheels raised, provide a hardware emergency stop, and return to zero immediately after each test. Confirm motor identity and direction separately. Do not use a loop that sends a nonzero command indefinitely.

## 13. Integrate micro-ROS and the motor driver

The prototype accepts four signed command values atomically in this order: front left, front right, rear left, rear right. Use `std_msgs/msg/Int16MultiArray` on `/rover/drive/commands`. This is a temporary raw-command interface; the final rover should use a documented fixed-size message in physical units.

### 13.1 Shared state and subscriber callback

In the FreeRTOS source, in user include and declaration sections, add:

```c
#include "hoverboard.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <std_msgs/msg/int16_multi_array.h>

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
#define BENCH_LIMIT 50
#define COMMAND_TIMEOUT_MS 200u
static std_msgs__msg__Int16MultiArray drive_msg;
static int16_t drive_buffer[4];
static int16_t target[4] = {0};
static uint32_t last_command;
static bool valid = false;

static void drive_callback(const void *input)
{
    const std_msgs__msg__Int16MultiArray *m = input;
    bool ok = m->data.size == 4;
    if (ok) {
        for (unsigned i = 0; i < 4; ++i)
            if (m->data.data[i] < -BENCH_LIMIT ||
                m->data.data[i] > BENCH_LIMIT) ok = false;
    }
    taskENTER_CRITICAL();
    for (unsigned i = 0; i < 4; ++i)
        target[i] = ok ? m->data.data[i] : 0;
    valid = ok;
    last_command = HAL_GetTick();
    taskEXIT_CRITICAL();
}
```

The small command limit is a provisional software restriction, not proof of safe torque or speed. The callback never sends UART directly. It updates a shared command snapshot protected by a critical section.

### 13.2 Replace the LED subscriber

Keep the transport, allocator, Agent ping, support, node and executor from Section 8. Before registering the drive subscriber, allocate storage for the incoming array. The example expects an empty layout and exactly four values; malformed or oversized serialized messages may be rejected by the middleware before the callback.

```c
drive_msg.data.data = drive_buffer;
drive_msg.data.capacity = 4;
drive_msg.data.size = 0;
drive_msg.layout.dim.data = NULL;
drive_msg.layout.dim.capacity = 0;
drive_msg.layout.dim.size = 0;
drive_msg.layout.data_offset = 0;
RCCHECK(rclc_subscription_init_best_effort(&sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16MultiArray),
    "/rover/drive/commands"));
RCCHECK(rclc_executor_init(&exec, &support.context, 1, &a));
RCCHECK(rclc_executor_add_subscription(&exec, &sub, &drive_msg,
    drive_callback, ON_NEW_DATA));
```

Do not initialize the same executor or subscriber twice. Keep the executor spin loop from Section 8. A fixed-size custom message is preferable to variable arrays for production firmware.

### 13.3 Create a periodic FreeRTOS motor task

In CubeMX → FreeRTOS → Tasks and Queues add `motorTask` with entry `StartMotorTask`, above-normal priority and a provisional stack of 2 KiB (check actual usage). Generate code. Put the following body in the generated task's user section. Both UARTs must be initialized before the task starts. For a one-controller test, leave the rear controller physically disconnected.

```c
void StartMotorTask(void *argument)
{
    uint32_t next = osKernelGetTickCount();
    const uint32_t period = osKernelGetTickFreq() / 50u;
    for (;;) {
        int16_t cmd[4] = {0};
        taskENTER_CRITICAL();
        if (valid && (uint32_t)(HAL_GetTick() - last_command)
                     <= COMMAND_TIMEOUT_MS) {
            for (unsigned i = 0; i < 4; ++i) cmd[i] = target[i];
        } else {
            valid = false;
        }
        taskEXIT_CRITICAL();
        HAL_StatusTypeDef front = Hoverboard_Send(&huart1, cmd[0], cmd[1]);
        HAL_StatusTypeDef rear = Hoverboard_Send(&huart2, cmd[2], cmd[3]);
        if (front != HAL_OK || rear != HAL_OK) {
            taskENTER_CRITICAL();
            valid = false;
            taskEXIT_CRITICAL();
            Hoverboard_Send(&huart1, 0, 0);
            Hoverboard_Send(&huart2, 0, 0);
        }
        next += period;
        osDelayUntil(next);
    }
}
```

This assumes the RTOS tick rate is at least 50 Hz; 1 kHz is a typical configuration. A production implementation must latch faults until explicitly rearmed, monitor feedback from each controller, handle task overruns and Agent reconnection, enforce acceleration limits, and supervise a hardware watchdog. `HAL_OK` only confirms local UART transmission, not remote acceptance. Zero command requests do not guarantee a particular physical braking distance.

### 13.4 Test from ROS 2

With wheels secured off the ground, start the Agent as in Section 7 and verify the topic:

```bash
ros2 node list
ros2 topic info /rover/drive/commands -v
```

Publish zero first:

```bash
ros2 topic pub -r 20 /rover/drive/commands std_msgs/msg/Int16MultiArray '{data: [0, 0, 0, 0]}'
```

Stop that publisher using Ctrl+C. Test one wheel with a small command (only after motor limits have been verified):

```bash
ros2 topic pub -r 20 /rover/drive/commands std_msgs/msg/Int16MultiArray '{data: [20, 0, 0, 0]}'
```

Stop the publisher and verify that the STM32 requests zero within its 200 ms watchdog plus scheduling/transmission delay. Repeat with the other wheel indices individually. Do not run multiple command publishers simultaneously. Verify the hoverboard's own timeout by interrupting its UART link under safe bench conditions. The upstream configuration currently describes `SERIAL_TIMEOUT 160` as approximately 0.8 seconds, not 160 milliseconds; measure the actual behavior on the built firmware.

## 14. Motor feedback and odometry

Enable UART reception using interrupt or circular DMA for each port. A standard feedback frame is 18 bytes when optional odometry fields are disabled; inspect the selected firmware build before fixing the parser length. Typical fields are start, two command fields, right and left measured RPM, battery voltage, temperature, LED/status and checksum. Verify scaling in the source (the standard example uses voltage / 100 and temperature / 10).

Implement a parser that searches for `CD AB`, collects the configured frame length, validates XOR over all preceding 16-bit words, extracts signed speed values, and timestamps each valid frame. Reject corrupted frames and track age independently for both boards. Transfer decoded snapshots to the micro-ROS task; do not publish from UART interrupts. If either controller stops providing valid feedback, the final controller should latch a coordinated drive fault.

Suggested ROS interfaces:

| Topic | Prototype type | Purpose |
|---|---|---|
| `/rover/drive/commands` | Int16MultiArray | Four raw targets |
| `/rover/drive/rpm` | Int16MultiArray | Four signed measured RPM values |
| `/rover/drive/battery_voltage` | Float32MultiArray | Board voltage readings |
| `/rover/drive/temperature` | Float32MultiArray | Controller temperatures |
| `/rover/drive/fault` | Bool or custom status | Coordinated fault indication |

Convert measured RPM to rad/s using `omega = RPM * 2*pi / 60`. Wheel linear speed is `v = omega * radius_m`. For four-wheel steering, odometry additionally needs measured steering angles, calibrated wheel geometry and treatment of wheel slip. The feedback parser and ROS publishers are implementation requirements, not completed code in this guide.

## 15. Deploy on Jetson and integrate with rover ROS workspace

Repeat Section 7 on Jetson; connect the STM32 to a Jetson USB host port using a data cable. Use a properly designed independent power supply where required, preventing USB VBUS backfeeding. Verify the Agent and run the same individual wheel tests before connecting navigation.

Suggested node responsibilities:

```text
/cmd_vel -> rover kinematics -> /rover/drive/commands -> STM32
                            -> steering angle targets -> steering subsystem
STM32 RPM feedback + steering feedback + IMU -> odometry / localization
```

Use ROS convention +X forward, +Y left, +Z up. The kinematics node must calculate speed and steering targets from the actual rover wheelbase, track width, wheel radius and steering limits. Convert physical wheel targets to the controller's calibrated raw units at the driver boundary. Do not treat a raw value of 100 as 100 RPM without verification.

After bench testing, integrate into the existing rover workspace and use a launch file or supervised service to start the Agent and nodes. Use stable serial identifiers and prevent automatic movement on startup/reconnection. The exact kinematics node and steering firmware are separate deliverables.

## 16. Safety and acceptance checklist

- [ ] Exact external MCU, controller PCB and motor/battery ratings documented.
- [ ] Hardware emergency stop and power protection reviewed and tested.
- [ ] LED blink, USB enumeration and ROS LED subscriber passed.
- [ ] Both hoverboard builds and configuration hashes recorded.
- [ ] UART pinout and logic voltages measured before connection.
- [ ] Zero and example packets verified with logic analyzer.
- [ ] Each wheel independently tested with correct sign and identity.
- [ ] Current, temperature, speed and regeneration limits validated.
- [ ] ROS publisher loss, USB loss and UART loss tested independently.
- [ ] Feedback checksum, stale-feedback handling and coordinated fault latch tested.
- [ ] Hardware watchdog, explicit rearm and reconnection tested.
- [ ] Steering limits and drive/steering coordination validated.
- [ ] Controlled low-speed ground tests approved after bench acceptance.

## 17. Troubleshooting

| Symptom | Check |
|---|---|
| ST-Link cannot connect | Target power, reference voltage, SWD wiring, reset, supported MCU |
| USB not detected | Native data connector, cable, 48 MHz clock, CDC initialization |
| Docker cannot mount project | Docker running, Windows path sharing, project root |
| Library build fails | Jazzy branch, generated compiler flags, CPU/FPU/ABI |
| Undefined micro-ROS references | Link library and search paths, required utility sources |
| Duplicate CDC callbacks | Select one transport, resolve generated callback conflicts per upstream |
| Agent sees no client | Serial permissions, correct device, transport, USB and task stack |
| Topic exists but no motion | Message size/range, publisher QoS, watchdog, UART packets |
| Controller beeps or rejects data | Correct firmware variant, start frame, checksum, baud, TX/RX |
| Both motors respond to one command | Independent control configuration and actual mapping |
| One controller stops | Faults, battery/current limits, timeout, feedback wiring |

## 18. Suggested repository organization

```text
rover-control/
├── README.md
├── firmware/
│   ├── stm32_drive/            # CubeIDE project, .ioc, custom drivers
│   └── hoverboard_config/      # Configuration patches and upstream commit
├── ros2/                      # Kinematics, driver interface, launch files
├── docs/                      # Wiring, pinout and hardware specifications
└── tests/                     # Packet vectors, logs and acceptance results
```

Commit source and configuration, not generated build caches. Preserve upstream license notices when distributing modified firmware. Record dependency versions and board-specific settings so another team member can reproduce the build.

## 19. References

- [micro-ROS STM32 CubeMX utilities](https://github.com/micro-ROS/micro_ros_stm32cubemx_utils) — library builder and transports.
- [micro-ROS setup](https://github.com/micro-ROS/micro_ros_setup) — Agent build.
- [micro-ROS Docker images](https://github.com/micro-ROS/docker) — container options.
- [Hoverboard FOC repository](https://github.com/EFeru/hoverboard-firmware-hack-FOC) — controller firmware.
- [Hoverboard USART protocol](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Variant-USART) — packet examples and wiring warnings.
- [Hoverboard config.h](https://github.com/EFeru/hoverboard-firmware-hack-FOC/blob/main/Inc/config.h) — configuration and timeout.
- [Hoverboard flashing guide](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Compiling-and-flashing-the-firmware) — programming procedure.
- [ROS 2 Jazzy documentation](https://docs.ros.org/en/jazzy/) — ROS environment and topics.

**Verification note:** The guide is a proposed implementation, not a record of completed hardware testing. The exact Jazzy utility branch could not be opened directly during documentation verification; the general upstream instructions and available Jazzy references were used. Check the checked-out branch's README before integrating its utility files. All example pin assignments and power arrangements remain conditional on the actual hardware.
