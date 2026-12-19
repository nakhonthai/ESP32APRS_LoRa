"""Check power mode wiring and extract the firmware's task operations."""
from pathlib import Path
import re
import sys

project = Path(__file__).resolve().parents[2]
source = (project / 'src/main.cpp').read_text()
source = re.sub(r'//[^\n]*', '', source)
mode_a = source.split('if (config.pwr_mode == MODE_A)', 1)[1].split('else if (config.pwr_mode == MODE_B)', 1)[0]
mode_b = source.split('else if (config.pwr_mode == MODE_B)', 1)[1].split('else if (config.pwr_mode == MODE_C)', 1)[0]
assert 'vTaskResume(taskSensorHandle)' not in mode_b, 'Mode B resumes a deleted sensor task'
assert mode_a.count('vTaskSuspend(taskSensorHandle)') == 1
assert mode_a.count('vTaskResume(taskSensorHandle)') == 1
for op in ['vTaskSuspend', 'vTaskResume']:
    assert re.search(r'if \(taskSensorHandle\)\s+' + op + r'\(taskSensorHandle\);', mode_a)
assert mode_a.index('vTaskSuspend(') < mode_a.index('PowerOff();')
assert mode_a.index('PowerOn();') < mode_a.index('vTaskResume(')
# When integrated with the APRS-IS session, a busy client defers sleep.
if 'bool stopNetworkTask(' in source:
    before_stop = mode_b.split('stopSensorTask();', 1)[0]
    assert re.search(r'if \(!aprsClient\.stopNetworkTask\(taskNetworkHandle\)\)\s*'
                     r'\{\s*save_act = true;\s*return;\s*\}', before_stop)
assert mode_b.count('stopSensorTask();') == mode_b.count('startSensorTask();') == 1
order = ['stopSensorTask();', 'PowerOff();', 'esp_light_sleep_start();',
         'PowerOn();', 'sensorInit(false);', 'startSensorTask();']
offsets = [mode_b.index(item) for item in order]
assert offsets == sorted(offsets)
assert source.count('startSensorTask();') == 2
header = (project / 'include/main.h').read_text()
sizes = re.findall(r'^#define STACK_TASK_SENSOR (\d+)', header, re.M)
assert sizes == ['3584', '3072']
with Path(sys.argv[1]).open('w') as out:
    print('#ifdef __XTENSA__\n#define STACK_TASK_SENSOR 3584\n#else\n#define STACK_TASK_SENSOR 3072\n#endif', file=out)
    for action in ['startSensorTask', 'stopSensorTask']:
        print(re.search(r'^static void ' + action + r'\(\)\n\{.*?^\}', source, re.M | re.S).group(), file=out)
