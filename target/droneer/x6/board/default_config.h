/******************************************************************************
 * Copyright 2023 The Firmament Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

/* Droneer X6 loads this built-in TOML directly in bsp_post_initialize().
 * Keep the explicit newline escapes. */

// clang-format off
static char* default_conf = STRING(
target = "Droneer X6"\n
[console]\n
[[console.devices]]\n
type = "serial"\n
name = "serial0"\n
baudrate = 57600\n
auto-switch = true\n
[[console.devices]]\n
type = "mavlink"\n
name = "mav_console"\n
auto-switch = true\n
[mavproxy]\n
[[mavproxy.devices]]\n
chan = 0\n
type = "serial"\n
name = "serial1"\n
baudrate = 57600\n
[[mavproxy.devices]]\n
chan = 0\n
type = "usb"\n
name = "usbd0"\n
auto-switch = true\n
[[mavproxy.devices]]\n
chan = 1\n
type = "serial"\n
name = "serial4"\n
baudrate = 115200\n
[[mavproxy.devices]]\n
chan = 2\n
type = "serial"\n
name = "serial6"\n
baudrate = 115200\n
[pilot-cmd]\n
stick-channel = [4,3,1,2]\n
[pilot-cmd.device]\n
type = "rc"\n
name = "rc"\n
protocol = "sbus"\n
channel-num = 16\n
sample-time = 0.05\n
range = [1000,2000]\n
[[pilot-cmd.mode]]\n
mode = 5\n
channel = 5\n
range = [1000,1300]\n
[[pilot-cmd.mode]]\n
mode = 4\n
channel = 5\n
range = [1400,1600]\n
[[pilot-cmd.mode]]\n
mode = 3\n
channel = 5\n
range = [1700,2000]\n
[[pilot-cmd.command]]\n
type = 1\n
cmd = 1002\n
channel = 6\n
range = [1800,2000]\n
[actuator]\n
[[actuator.devices]]\n
protocol = "pwm"\n
name = "aux_out"\n
freq = 400\n
[[actuator.devices]]\n
protocol = "pwm"\n
name = "main_out"\n
freq = 50\n
[[actuator.mappings]]\n
from = "control_out"\n
to = "aux_out"\n
chan-map = [[1,2,3,4,5,6,7,8],[1,2,3,4,5,6,7,8]]\n
[gnss]\n
[[gnss.devices]]\n
id = 0\n
protocol = "ublox"\n
type = "serial"\n
name = "serial2"\n
auto-config = true\n
baudrate = 0
);
// clang-format on
