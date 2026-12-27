#ifndef _FACES_COMPAT_H_
#define _FACES_COMPAT_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include <esp_random.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

// Lean spline sampling for ESP32-C3 (single-core, no PSRAM)
#ifndef EYE_CORNER_SAMPLES
#define EYE_CORNER_SAMPLES 4
#endif

inline unsigned long millis() {
    return static_cast<unsigned long>(esp_timer_get_time() / 1000ULL);
}

inline long faces_random(long max_val) {
    if (max_val <= 0) return 0;
    return static_cast<long>(esp_random() % static_cast<uint32_t>(max_val));
}

inline long faces_random(long min_val, long max_val) {
    if (max_val <= min_val) return min_val;
    return min_val + faces_random(max_val - min_val);
}

inline void faces_yield() {
    vTaskDelay(1);
}

template <typename T>
inline T faces_constrain(T amt, T low, T high) {
    return (amt < low) ? low : ((amt > high) ? high : amt);
}

#endif // _FACES_COMPAT_H_
