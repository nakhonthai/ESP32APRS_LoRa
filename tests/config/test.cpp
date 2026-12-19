#include "config.h"
#include "LITTLEFS.h"
#include <ArduinoJson.h>
fs::LITTLEFSFS LITTLEFS;

int main()
{
    const char *primary = "/default.cfg", *backup = "/last.cfg";
    Configuration in{}, out{};
    in.igate_timestamp = in.uart2_enable = true;
    in.ppp_flow_ctrl = 2;
    auto &files = LITTLEFS.files;
    assert(saveConfiguration(primary, in));
    assert(loadConfiguration(primary, out));
    assert(out.igate_timestamp && out.ppp_flow_ctrl == 2);
    assert(out.uart2_enable == (SOC_UART_NUM > 2));
    const auto good = files.at(backup);
    assert(good == files.at(primary));
    JsonDocument doc;
    assert(!deserializeJson(doc, good));
    doc.remove("pppFlow");
    doc.remove("ntpHost");
    doc["pppFlowCtrl"] = 1;
    serializeJson(doc, files[primary]);
    assert(loadConfiguration(primary, out) && out.ppp_flow_ctrl == 1);
    doc["pppFlow"] = 0;
    serializeJson(doc, files[primary]);
    assert(loadConfiguration(primary, out) && out.ppp_flow_ctrl == 0);

    // Simulate a failed repair followed by another short write.
    files.erase(primary);
    LITTLEFS.limit = 32;
    assert(loadConfiguration(primary, out) && out.ppp_flow_ctrl == 2);
    assert(files.at(backup) == good);
    in.igate_timestamp = false;
    assert(!saveConfiguration(primary, in));
    assert(files.at(backup) == good);
    LITTLEFS.limit = std::string::npos;
    LITTLEFS.failRename = true;
    assert(!saveConfiguration(primary, in));
    assert(files.at(backup) == good);
    LITTLEFS.failRename = false;
    assert(loadConfiguration(primary, out) && out.igate_timestamp);
    assert(files.at(primary) == good);
    assert(saveConfiguration(primary, in));
    assert(loadConfiguration(primary, out) && !out.igate_timestamp);
    printf("Configuration recovery passed, SOC_UART_NUM=%d\n", SOC_UART_NUM);
}
