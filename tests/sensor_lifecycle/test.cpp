#include <cassert>
#include <cstdio>
#include <cstring>

using TaskHandle_t = int *;
static TaskHandle_t taskSensorHandle;
static int worker, starts, stops, errors;
static bool fail;
constexpr int pdPASS = 1;
#define log_e(...) (++errors)
static void taskSensor(void *) {}
static int xTaskCreatePinnedToCore(void (*fn)(void *), const char *name, int stack,
                                   void *arg, int priority, TaskHandle_t *out, int core)
{
    assert(fn == taskSensor && !strcmp(name, "taskSensor") && !arg);
    assert(!*out && starts == stops);
#ifdef __XTENSA__
    assert(stack == 3584 && priority == 1 && core == 1);
#else
    assert(stack == 3072 && priority == 4 && core == 0);
#endif
    if (fail) return 0;
    *out = &worker;
    ++starts;
    return pdPASS;
}
static void vTaskDelete(TaskHandle_t handle)
{
    assert(handle == &worker && starts == stops + 1);
    ++stops;
}
#include "lifecycle.inc"

int main()
{
    stopSensorTask();
    for (int i = 0; i < 1000; ++i)
    {
        startSensorTask();
        startSensorTask();
        assert(taskSensorHandle == &worker && starts == i + 1);
        stopSensorTask();
        stopSensorTask();
        assert(!taskSensorHandle && stops == starts);
    }
    fail = true;
    startSensorTask();
    assert(!taskSensorHandle && errors == 1);
    stopSensorTask();
    fail = false;
    startSensorTask();
    assert(starts == 1001 && taskSensorHandle == &worker);
    stopSensorTask();
    printf("Sensor task lifecycle passed: stack=%d, 1000 cycles, failed create and retry\n",
           STACK_TASK_SENSOR);
}
