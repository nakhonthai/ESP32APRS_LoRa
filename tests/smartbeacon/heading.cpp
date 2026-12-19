#include "smartbeacon.h"
#include <stdio.h>

int main()
{
    // Step through all possible bearings by rotating clockwise from each start.
    for (int start = 0; start < 360; ++start)
    {
        for (int rotation = 0; rotation < 360; ++rotation)
        {
            const int end = (start + rotation) % 360;
            const int expected = rotation <= 180 ? rotation : 360 - rotation;
            const int actual = headingChangeDegrees(start, end);
            if (actual != expected)
            {
                printf("FAIL: %d -> %d, expected %d degrees, got %d\n", start, end, expected, actual);
                return 1;
            }
        }
    }
    puts("SmartBeacon heading tests passed (129600 pairs)");
    return 0;
}
