/*
 Name:		ESP32C3_LoRa
 Created:	13-10-2023 14:27:23
 Author:	HS5TQA/Atten
 Github:	https://github.com/nakhonthai
 Facebook:	https://www.facebook.com/atten
 Support IS: host:aprs.nakhonthai.net port:14580 or aprs.hs5tqa.ampr.org:14580
 Support IS monitor: http://aprs.nakhonthai.net:14501 or http://aprs.hs5tqa.ampr.org:14501
*/
#include <Arduino.h>
#include <esp_task_wdt.h>
#include <memory>
#include "webservice.h"
#include "base64.hpp"
#include "wireguard_vpn.h"
#include <LibAPRSesp.h>
#include <parse_aprs.h>
#include "jquery_min_js.h"
#include <ESPCPUTemp.h>
#include "esp_wifi.h"
#include "esp_heap_caps.h"
#include <ArduinoJson.h>

extern bool psramBusy;

// Helper function to allocate memory with PSRAM support
char *allocateStringMemory(size_t size)
{
	if (size == 0)
		return NULL;
	static int8_t psramState = -1;
	if (psramState < 0)
		psramState = psramFound() ? 1 : 0;
	if (psramState == 1)
	{
		// Overallocate a little in PSRAM to absorb HTML growth while building the
		// page. The internal-RAM fallback keeps the exact size because internal
		// heap is far more limited.
		size_t psramSize = size * 2;
		uint32_t waited = 0;
		while (psramBusy && waited < 1000) // never block a web handler forever
		{
			delay(1);
			waited++;
		}
		psramBusy = true;
		char *ptr = (char *)ps_malloc(psramSize);
		psramBusy = false;
		if (ptr != NULL)
		{
			memset(ptr, 0, psramSize); // Initialize memory to zero
			return ptr;
		}
	}
	// Regular heap allocation
	char *fallback = (char *)calloc(size, sizeof(char));
	if (fallback != NULL)
		memset(fallback, 0, size); // Initialize memory to zero
	return fallback;
}

// Send an HTML page that was built in a heap buffer without asking
// AsyncWebServer to make yet another copy of it. AsyncWebServerResponse keeps
// the page alive until the last byte is sent and then releases it, so peak heap
// usage for a page drops from (buffer + copy) to just the buffer.
AsyncWebServerResponse *beginHtmlResponse(AsyncWebServerRequest *request, char *html, size_t len)
{
	if (html == NULL)
		return NULL;
	std::shared_ptr<char> holder(html, [](char *p)
								 { free(p); });
	AsyncWebServerResponse *response = request->beginResponse(
		"text/html", len,
		[holder, len](uint8_t *buffer, size_t maxLen, size_t index) -> size_t
		{
			if (index >= len)
				return 0;
			size_t count = len - index;
			if (count > maxLen)
				count = maxLen;
			memcpy(buffer, holder.get() + index, count);
			return count;
		});
	return response;
}

// Helper function to format integers to string using allocateStringMemory
char *intToString(int value)
{
	char *str = allocateStringMemory(12); // Enough for a 32-bit integer + null terminator
	if (str != NULL)
	{
		sprintf(str, "%d", value);
	}
	return str;
}

// Helper function to format floats to string using allocateStringMemory
char *floatToString(float value, int decimals)
{
	char *str = allocateStringMemory(20); // Enough for most float values
	if (str != NULL)
	{
		switch (decimals)
		{
		case 0:
			sprintf(str, "%.0f", value);
			break;
		case 1:
			sprintf(str, "%.1f", value);
			break;
		case 2:
			sprintf(str, "%.2f", value);
			break;
		case 3:
			sprintf(str, "%.3f", value);
			break;
		default:
			sprintf(str, "%.2f", value);
			break;
		}
	}
	return str;
}

// Helper function to convert Arduino String to char* using allocateStringMemory
char *StringToCharPtr(const String &str)
{
	size_t len = str.length() + 1; // +1 for null terminator
	char *charPtr = allocateStringMemory(len);
	if (charPtr != NULL)
	{
		strcpy(charPtr, str.c_str());
	}
	return charPtr;
}

AsyncWebServer async_server(80);
AsyncWebServer async_websocket(81);
AsyncWebSocket ws("/ws");
AsyncWebSocket ws_gnss("/ws_gnss");

#ifdef MQTT
#include <PubSubClient.h>
extern PubSubClient clientMQTT;
#endif

extern unsigned long lastHeardTimeout;

#ifdef PPPOS
#include <PPP.h>
extern pppType pppStatus;
#endif

// Create an Event Source on /events
AsyncEventSource lastheard_events("/eventHeard");
AsyncEventSource message_events("/eventMsg");

char *webString;

extern unsigned long upTimeStamp;
bool defaultSetting = false;
extern float VBat;
extern bool VBat_Flag;
extern bool VbatRead;

#ifdef SDCARD
extern bool sdCardMounted;
#include <SD.h>
#endif

// เธเธฃเธฐเธเธฒเธจ global semaphore
static SemaphoreHandle_t cfg_mutex = NULL;

// #ifdef OLED
// #ifdef SH1106
// extern Adafruit_SH1106 display;
// #else
// extern Adafruit_SSD1306 display;
// #endif
// #endif // OLED

void saveConfig(AsyncWebServerRequest *request)
{
	String html;
	if (saveConfiguration("/default.cfg", config))
	{
		html = "Setup completed successfully";
		request->send(200, "text/html", html); // send to someones browser when asked
	}
	else
	{
		html = "Save config failed.";
		request->send(501, "text/html", html); // Not Implemented
	}
	html.clear();
}

void serviceHandle()
{
	// server.handleClient();
}

void notFound(AsyncWebServerRequest *request)
{
	request->send(404, "text/plain", "Not found");
}

void handle_logout(AsyncWebServerRequest *request)
{
	String webString = "Log out";
	request->send(200, "text/html",webString);
}

void setMainPage(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}

	// Using dynamic memory allocation instead of String
	char *webString = allocateStringMemory(14336); // Initial buffer size, adjust as needed
	if (!webString)
	{
		request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
		return; // Memory allocation failed
	}

	strcpy(webString,
		"<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n"
		"<meta name=\"robots\" content=\"index\" />\n"
		"<meta name=\"robots\" content=\"follow\" />\n"
		"<meta name=\"language\" content=\"English\" />\n"
		"<meta http-equiv=\"Content-Type\" content=\"text/html; charset=utf-8\" />\n"
		"<meta name=\"GENERATOR\" content=\"configure 20240418\" />\n"
		"<meta name=\"Author\" content=\"Mr.Somkiat Nakhonthai (HS5TQA)\" />\n"
		"<meta name=\"Description\" content=\"Web Embedded Configuration\" />\n"
		"<meta name=\"KeyWords\" content=\"ESP32,ESP32C3,AFSK,APRS\" />\n"
		"<meta http-equiv=\"Cache-Control\" content=\"no-cache, no-store, must-revalidate\" />\n"
		"<meta http-equiv=\"pragma\" content=\"no-cache\" />\n"
		"<link rel=\"shortcut icon\" href=\"http://aprs.nakhonthai.com/favicon.ico\" type=\"image/x-icon\" />\n"
		"<meta http-equiv=\"Expires\" content=\"0\" />\n");

	char temp_buffer[512];
	if (strlen(config.host_name) > 0)
	{
		snprintf(temp_buffer, sizeof(temp_buffer), "<title>%s</title>\n", config.host_name);
		strcat(webString, temp_buffer);
	}
	else
	{
		strcat(webString, "<title>ESP32APRS_LoRa</title>\n");
	}

	strcat(webString,
		"<link rel=\"stylesheet\" type=\"text/css\" href=\"style.css\" />\n"
		"<script src=\"/jquery-3.7.1.js\"></script>\n"
		"<script type=\"text/javascript\">\n"
		// Load a tab; the device can be momentarily out of memory while
		// streaming another page, so retry instead of leaving the tab blank.
		"function loadTab(url, tries) {\n"
		"tries = tries || 0;\n"
		"$('#contentmain').load(url, function (resp, status) {\n"
		"if (status === 'error' && tries < 3) {\n"
		"setTimeout(function () { loadTab(url, tries + 1); }, 400 + tries * 400);\n"
		"}\n"
		"});\n"
		"}\n"
		// Enable/disable every form control inside a group and dim it while off.
		"function setGrpDisabled(id, dis) {\n"
		"var g = document.getElementById(id);\n"
		"if (!g) return;\n"
		"var els = g.querySelectorAll('input,select,textarea');\n"
		"for (var i = 0; i < els.length; i++) { els[i].disabled = dis; }\n"
		"g.style.opacity = dis ? '0.65' : '1';\n"
		"}\n"
		"function selectTab(evt, tabName) {\n"
		"var i, tabcontent, tablinks;\n"
		"tablinks = document.getElementsByClassName(\"nav-tabs\");\n"
		"for (i = 0; i < tablinks.length; i++) {\n"
		"tablinks[i].className = tablinks[i].className.replace(\" active\", \"\");\n"
		"}\n"
		"\n"
		"//document.getElementById(tabName).style.display = \"block\";\n"
		"if (tabName == 'DashBoard') {\n"
		"loadTab(\"/dashboard\");\n"
		"} else if (tabName == 'Radio') {\n"
		"loadTab(\"/radio\");\n"
		"} else if (tabName == 'IGATE') {\n"
		"loadTab(\"/igate\");\n"
		"} else if (tabName == 'DIGI') {\n"
		"loadTab(\"/digi\");\n"
		"} else if (tabName == 'TRACKER') {\n"
		"loadTab(\"/tracker\");\n"
		"} else if (tabName == 'WX') {\n"
		"loadTab(\"/wx\");\n"
		"} else if (tabName == 'TLM') {\n"
		"loadTab(\"/tlm\");\n"
		"} else if (tabName == 'SENSOR') {\n"
		"loadTab(\"/sensor\");\n");
#ifndef NO_WIREGUARD
	strcat(webString,
		"} else if (tabName == 'VPN') {\n"
		"loadTab(\"/vpn\");\n");
#endif
#ifdef MQTT
	strcat(webString,
		"} else if (tabName == 'MQTT') {\n"
		"loadTab(\"/mqtt\");\n");
#endif
	strcat(webString,
		"} else if (tabName == 'MSG') {\n"
		"loadTab(\"/msg\");\n"
		"} else if (tabName == 'WiFi') {\n"
		"loadTab(\"/wireless\");\n"
		"} else if (tabName == 'MOD') {\n"
		"loadTab(\"/mod\");\n"
		"} else if (tabName == 'System') {\n"
		"loadTab(\"/system\");\n"
		"} else if (tabName == 'File') {\n"
		"loadTab(\"/storage\");\n"
		"} else if (tabName == 'About') {\n"
		"loadTab(\"/about\");\n"
		"}\n"
		"\n"
		"if (evt != null) evt.currentTarget.className += \" active\";\n"
		"}\n"
		"if (!!window.EventSource) {"
		"var source = new EventSource('/eventHeard');");

	strcat(webString,
		"source.addEventListener('open', function(e) {"
		"console.log(\"Events Connected\");"
		"}, false);"
		"source.addEventListener('error', function(e) {"
		"if (e.target.readyState != EventSource.OPEN) {"
		"console.log(\"Events Disconnected\");"
		"}\n}, false);"
		"source.addEventListener('lastHeard', function(e) {");
	// strcat(webString, "console.log(\"lastHeard\", e.data);");
	strcat(webString,
		"var lh=document.getElementById(\"aprsTable\");"
		"if(lh != null) {renderTable(e.data);}"
		"}, false);\n}"
		"if (!!window.EventSource) {"
		"var source = new EventSource('/eventMsg');");

	strcat(webString,
		"source.addEventListener('open', function(e) {"
		"console.log(\"Events MSG Connected\");"
		"}, false);"
		"source.addEventListener('error', function(e) {"
		"if (e.target.readyState != EventSource.OPEN) {"
		"console.log(\"Events MSG Disconnected\");"
		"}\n}, false);"
		"source.addEventListener('chatMsg', function(e) {");
	// strcat(webString, "console.log(\"lastHeard\", e.data);");
	strcat(webString,
		"var lh=document.getElementById(\"chatMsg\");"
		"if(lh != null) {lh.innerHTML = e.data;}"
		"}, false);\n}\n");
	// strcat(webString, "</script>\n");

	strcat(webString,
		"let sortDirection = {};\n"
		"let currentSortKey = \"time\";\n\n"
		"function renderTable(raw) {\n");
	// strcat(webString, "const tableBody = document.getElementById(\"aprsTableBody\");\n");
	// //strcat(webString, "const tableBody = document.querySelector(\"#aprsTable tbody\");\n");
	// strcat(webString, "if(tableBody == null) {return;}\n");
	strcat(webString,
		"var data=JSON.parse(raw);\n"
		"lastHeardSort(data);\n"
		"document.querySelectorAll(\"#aprsTable th[data-sort]\")\n"
		".forEach(header => {\n\n"
		"header.addEventListener(\"click\", () => {\n\n"
		"const key = header.dataset.sort;\n\n"
		"sortDirection[key] = !sortDirection[key];\n"
		"currentSortKey = key;\n\n"
		"clearArrows();\n\n"
		"const arrowSpan = header.querySelector(\".arrow\");\n"
		"arrowSpan.textContent = sortDirection[key] ? \"โ–ฒ\" : \"โ–ผ\";\n\n"
		"lastHeardSort(data);\n"
		"printLastHeard(data);\n"
		"});\n\n"
		"});\n\n"
		"printLastHeard(data);\n"
		"}\n\n");

	strcat(webString,
		"function printLastHeard(data) {\n"
		"const tableBody = document.getElementById(\"aprsTableBody\");\n");
	// strcat(webString, "const tableBody = document.querySelector(\"#aprsTable tbody\");\n");
	strcat(webString,
		"if(tableBody == null) {return;}\n"
		"tableBody.innerHTML = \"\";\n"
		"data.forEach(row => {\n"
		"const tr = document.createElement(\"tr\");\n"
		"tr.innerHTML = `\n"
		"<td>${row.time}</td>\n"
		"<td><img src=\"http://aprs.nakhonthai.net/symbols/icons/${row.icon}\"></td>\n"
		"<td style=\"cursor:pointer;color:#0b5ed7;text-decoration:underline dotted\" "
		"onclick=\"aprsInfo(${row.idx})\">${row.callsign}</td>\n"
		"<td align=\"left\">${row.path}</td>\n"
		"<td>${row.dx !== null ? row.dx : \"-\"}</td>\n"
		"<td>${row.packet}</td>\n"
		"<td style=\"color:green;\">${row.rssi !== '-' ? row.rssi + \"dBm\" : \"-\"}</td>\n"
		"<td style=\"color:green;\">${row.freqErr !== '-' ? row.freqErr : \"-\"}</td>\n"
		"`;\n"
		"tableBody.appendChild(tr);\n"
		"});\n"
		"}\n\n");

	strcat(webString,
		"function aprsInfo(i) {\n"
		"window.open(\"/aprsinfo?idx=\" + i, \"aprsinfo\" + i, "
		"\"width=540,height=720,scrollbars=yes,resizable=yes\");\n"
		"}\n\n");

	strcat(webString,
		"function clearArrows() {\n"
		"document.querySelectorAll(\".arrow\").forEach(a => a.textContent = \"\");\n"
		"}\n\n"
		"function lastHeardSort(data) {\nvar key=currentSortKey;\n"
		"data.sort((a, b) => {\n\n"
		"let valA = a[key];\n"
		"let valB = b[key];\n\n"
		"if (key === \"time\") {\n");
	// strcat(webString, "// Parse time in dd hh:mm:ss format\n");
	strcat(webString,
		"const [dayTime, timePart] = valA.split(' ');\n"
		"const [hours, minutes, seconds] = timePart.split(':');\n"
		"valA = parseInt(dayTime) * 86400 + parseInt(hours) * 3600 + parseInt(minutes) * 60 + parseInt(seconds);\n");
	// strcat(webString, "                \n");
	strcat(webString,
		"const [dayTimeB, timePartB] = valB.split(' ');\n"
		"const [hoursB, minutesB, secondsB] = timePartB.split(':');\n"
		"valB = parseInt(dayTimeB) * 86400 + parseInt(hoursB) * 3600 + parseInt(minutesB) * 60 + parseInt(secondsB);\n"
		"}\n\n"
		"if (valA === null) return 1;\n"
		"if (valB === null) return -1;\n\n"
		"if (valA < valB) return sortDirection[key] ? -1 : 1;\n"
		"if (valA > valB) return sortDirection[key] ? 1 : -1;\n"
		"return 0;\n"
		"});\n\n"
		"}\n\n"
		"</script>\n"
		"</head>\n");
	// strcat(webString, "\n");
	strcat(webString,
		"<body onload=\"selectTab(event, 'DashBoard')\">\n"
		"\n"
		"<div class=\"container\">\n"
		"<div class=\"header\">\n");
	// strcat(webString, "<div style=\"font-size: 8px; text-align: right; padding-right: 8px;\">ESP32IGate Firmware V" + String(VERSION) + "</div>\n");
	// strcat(webString, "<div style=\"font-size: 8px; text-align: right; padding-right: 8px;\"><a href=\"/logout\">[LOG OUT]</a></div>\n");
	if (strlen(config.host_name) > 0)
	{
		snprintf(temp_buffer, sizeof(temp_buffer), "<h1>%s</h1>\n", config.host_name);
		strcat(webString, temp_buffer);
	}
	else
	{
		strcat(webString, "<h1>ESP32APRS_LoRa</h1>\n");
	}
	strcat(webString,
		"<div style=\"font-size: 8px; text-align: right; padding-right: 8px;\"><a href=\"/logout\">[LOG OUT]</a></div>\n"
		"<div class=\"row\">\n"
		"<ul class=\"nav nav-tabs\" style=\"margin: 5px;\">\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'DashBoard')\">DashBoard</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'Radio')\" id=\"btnRadio\">Radio</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'IGATE')\">IGATE</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'DIGI')\">DIGI</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'TRACKER')\">TRACKER</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'WX')\">WX</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'TLM')\">TLM</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'SENSOR')\">SENSOR</button>\n");
#ifndef NO_WIREGUARD
	strcat(webString, "<button class=\"nav-tabs\" onclick=\"selectTab(event, 'VPN')\">VPN</button>\n");
#endif
#ifdef MQTT
	strcat(webString, "<button class=\"nav-tabs\" onclick=\"selectTab(event, 'MQTT')\">MQTT</button>\n");
#endif
	strcat(webString,
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'MSG')\">MSG</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'WiFi')\">WiFi</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'MOD')\">MOD</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'System')\">System</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'File')\">File</button>\n"
		"<button class=\"nav-tabs\" onclick=\"selectTab(event, 'About')\">About</button>\n"
		"</ul>\n"
		"</div>\n"
		"</div>\n"
		"\n");

	strcat(webString,
		"<div class=\"contentwide\" id=\"contentmain\"  style=\"font-size: 2pt;\">\n"
		"\n"
		"</div>\n"
		"<br />\n"
		"<div class=\"footer\">\n"
		"ESP32APRS_LoRa Web Configuration<br />Copy right ยฉ2024.\n"
		"<br />\n"
		"</div>\n"
		"</div>\n"
		"<!-- <script type=\"text/javascript\" src=\"/nice-select.min.js\"></script> -->\n"
		"<script type=\"text/javascript\">\n"
		"var selectize = document.querySelectorAll('select')\n"
		"var options = { searchable: true };\n"
		"selectize.forEach(function (select) {\n"
		"if (select.length > 30 && null === select.onchange && !select.name.includes(\"ExtendedId\")) {\n"
		"select.classList.add(\"small\", \"selectize\");\n"
		"tabletd = select.closest('td');\n"
		"tabletd.style.cssText = 'overflow-x:unset';\n"
		"NiceSelect.bind(select, options);\n"
		"}\n"
		"});\n"
		"</script>\n"
		"</body>\n"
		"</html>");

	AsyncWebServerResponse *response = beginHtmlResponse(request, webString, strlen(webString));
	response->addHeader("Sensor", "content");
	response->addHeader("Cache-Control", "no-cache");
	request->send(response);
	lastHeardTimeout = 0;
	lastHeard_Flag = true;
}
////////////////////////////////////////////////////////////
// handler for web server request: http://IpAddress/      //
////////////////////////////////////////////////////////////

void handle_css(AsyncWebServerRequest *request)
{
	const char *css = ".container{width:950px;text-align:left;margin:auto;border-radius:10px 10px 10px 10px;-moz-border-radius:10px 10px 10px 10px;-webkit-border-radius:10px 10px 10px 10px;-khtml-border-radius:10px 10px 10px 10px;-ms-border-radius:10px 10px 10px 10px;box-shadow:3px 3px 3px #707070;background:#fff;border-color: #2194ec;padding: 0px;border-width: 5px;border-style:solid;}body,font{font:12px verdana,arial,sans-serif;color:#fff}.header{background:#2194ec;text-decoration:none;color:#fff;font-family:verdana,arial,sans-serif;text-align:left;padding:5px 0;border-radius:10px 10px 0 0;-moz-border-radius:10px 10px 0 0;-webkit-border-radius:10px 10px 0 0;-khtml-border-radius:10px 10px 0 0;-ms-border-radius:10px 10px 0 0}.content{margin:0 0 0 166px;padding:1px 5px 5px;color:#000;background:#fff;text-align:center;font-size: 8pt;}.contentwide{padding:50px 5px 5px;color:#000;background:#fff;text-align:center}.contentwide h2{color:#000;font:1em verdana,arial,sans-serif;text-align:center;font-weight:700;padding:0;margin:0;font-size: 12pt;}.footer{background:#2194ec;text-decoration:none;color:#fff;font-family:verdana,arial,sans-serif;font-size:9px;text-align:center;padding:10px 0;border-radius:0 0 10px 10px;-moz-border-radius:0 0 10px 10px;-webkit-border-radius:0 0 10px 10px;-khtml-border-radius:0 0 10px 10px;-ms-border-radius:0 0 10px 10px;clear:both}#tail{height:450px;width:805px;overflow-y:scroll;overflow-x:scroll;color:#0f0;background:#000}table{vertical-align:middle;text-align:center;empty-cells:show;padding-left:3;padding-right:3;padding-top:3;padding-bottom:3;border-collapse:collapse;border-color:#0f07f2;border-style:solid;border-spacing:0px;border-width:3px;text-decoration:none;color:#fff;background:#000;font-family:verdana,arial,sans-serif;font-size : 12px;width:100%;white-space:nowrap}table th{font-size: 10pt;font-family:lucidia console,Monaco,monospace;text-shadow:1px 1px #0e038c;text-decoration:none;background:#0525f7;border:1px solid silver}table tr:nth-child(even){background:#f7f7f7}table tr:nth-child(odd){background:#eeeeee}table td{color:#000;font-family:lucidia console,Monaco,monospace;text-decoration:none;border:1px solid #010369}body{background:#edf0f5;color:#000}a{text-decoration:none}a:link,a:visited{text-decoration:none;color:#0000e0;font-weight:400}th:last-child a.tooltip:hover span{left:auto;right:0}ul{padding:5px;margin:10px 0;list-style:none;float:left}ul li{float:left;display:inline;margin:0 10px}ul li a{text-decoration:none;float:left;color:#999;cursor:pointer;font:900 14px/22px arial,Helvetica,sans-serif}ul li a span{margin:0 10px 0 -10px;padding:1px 8px 5px 18px;position:relative;float:left}h1{text-shadow:2px 2px #303030;text-align:center}.toggle{position:absolute;margin-left:-9999px;visibility:hidden}.toggle+label{display:block;position:relative;cursor:pointer;outline:none}input.toggle-round-flat+label{padding:1px;width:33px;height:18px;background-color:#ddd;border-radius:10px;transition:background .4s}input.toggle-round-flat+label:before,input.toggle-round-flat+label:after{display:block;position:absolute;}input.toggle-round-flat+label:before{top:1px;left:1px;bottom:1px;right:1px;background-color:#fff;border-radius:10px;transition:background .4s}input.toggle-round-flat+label:after{top:2px;left:2px;bottom:2px;width:16px;background-color:#ddd;border-radius:12px;transition:margin .4s,background .4s}input.toggle-round-flat:checked+label{background-color:#dd4b39}input.toggle-round-flat:checked+label:after{margin-left:14px;background-color:#dd4b39}@-moz-document url-prefix(){select,input{margin:0;padding:0;border-width:1px;font:12px verdana,arial,sans-serif}input[type=button],button,input[type=submit]{padding:0 3px;border-radius:3px 3px 3px 3px;-moz-border-radius:3px 3px 3px 3px}}.nice-select.small,.nice-select-dropdown li.option{height:24px!important;min-height:24px!important;line-height:24px!important}.nice-select.small ul li:nth-of-type(2){clear:both}.nav{margin-bottom:0;padding-left:10;list-style:none}.nav>li{position:relative;display:block}.nav>li>a{position:relative;display:block;padding:5px 10px}.nav>li>a:hover,.nav>li>a:focus{text-decoration:none;background-color:#eee}.nav>li.disabled>a{color:#999}.nav>li.disabled>a:hover,.nav>li.disabled>a:focus{color:#999;text-decoration:none;background-color:initial;cursor:not-allowed}.nav .open>a,.nav .open>a:hover,.nav .open>a:focus{background-color:#eee;border-color:#428bca}.nav .nav-divider{height:1px;margin:9px 0;overflow:hidden;background-color:#e5e5e5}.nav>li>a>img{max-width:none}.nav-tabs{border-bottom:1px solid #ddd}.nav-tabs>li{float:left;margin-bottom:-1px}.nav-tabs>li>a{margin-right:0;line-height:1.42857143;border:1px solid #ddd;border-radius:10px 10px 0 0}.nav-tabs>li>a:hover{border-color:#eee #eee #ddd}.nav-tabs>button{margin-right:0;line-height:1.42857143;border:2px solid #ddd;border-radius:10px 10px 0 0}.nav-tabs>button:hover{background-color:#25bbfc;border-color:#428bca;color:#eaf2f9;border-bottom-color:transparent;}.nav-tabs>button.active,.nav-tabs>button.active:hover,.nav-tabs>button.active:focus{color:#f7fdfd;background-color:#1aae0d;border:1px solid #ddd;border-bottom-color:transparent;cursor:default}.nav-tabs>li.active>a,.nav-tabs>li.active>a:hover,.nav-tabs>li.active>a:focus{color:#428bca;background-color:#e5e5e5;border:1px solid #ddd;border-bottom-color:transparent;cursor:default}.nav-tabs.nav-justified{width:100%;border-bottom:0}.nav-tabs.nav-justified>li{float:none}.nav-tabs.nav-justified>li>a{text-align:center;margin-bottom:5px}.nav-tabs.nav-justified>.dropdown .dropdown-menu{top:auto;left:auto}.nav-status{float:left;margin:0;padding:3px;width:160px;font-weight:400;min-height:600}#bar,#prgbar {background-color: #f1f1f1;border-radius: 14px}#bar {background-color: #3498db;width: 0%;height: 14px}.switch{position:relative;display:inline-block;width:34px;height:16px}.switch input{opacity:0;width:0;height:0}.slider{position:absolute;cursor:pointer;top:0;left:0;right:0;bottom:0;background-color:#f55959;-webkit-transition:.4s;transition:.4s}.slider:before{position:absolute;content:\"\";height:12px;width:12px;left:2px;bottom:2px;background-color:#fff;-webkit-transition:.4s;transition:.4s}input:checked+.slider{background-color:#5ca30a}input:focus+.slider{box-shadow:0 0 1px #5ca30a}input:checked+.slider:before{-webkit-transform:translateX(16px);-ms-transform:translateX(16px);transform:translateX(16px)}.slider.round{border-radius:34px}.slider.round:before{border-radius:50%}.button{border:1px solid #06c;background-color:#09c;color:#fff;padding:5px 10px;border-radius: 3px}.button:hover{border:1px solid #09c;background-color:#0ac;color:#fff}.button:disabled,button[disabled]{border:1px solid #999;background-color:#ccc;color:#666}.arrow {margin-left: 5px;font-size: 12px;\n";
	request->send_P(200, "text/css", css);
}

void handle_jquery(AsyncWebServerRequest *request)
{
	AsyncWebServerResponse *response = request->beginResponse_P(200, "application/javascript", (const uint8_t *)jquery_3_7_1_min_js_gz, jquery_3_7_1_min_js_gz_len);
	response->addHeader("Content-Encoding", "gzip");
	response->addHeader("Cache-Control", "no-cache");
	response->setContentLength(jquery_3_7_1_min_js_gz_len);
	request->send(response);
}

void handle_dashboard(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}

	char temp_buffer[200];
	// Using dynamic memory allocation instead of String
	char *webString = allocateStringMemory(8192); // Initial buffer size, adjust as needed
	if (!webString)
	{
		request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
		return; // Memory allocation failed
	}

	StandByTick = millis() + (config.pwr_stanby_delay * 1000);
	strcpy(webString,
		"<script type=\"text/javascript\">\n"
		"function reloadSysInfo() {\n"
		"$(\"#sysInfo\").load(\"/sysinfo\", function () { setTimeout(reloadSysInfo, 60000) });\n"
		"}\n"
		"setTimeout(reloadSysInfo(), 100);\n"
		"function reloadSidebarInfo() {\n"
		"$(\"#sidebarInfo\").load(\"/sidebarInfo\", function () { setTimeout(reloadSidebarInfo, 10000) });\n"
		"}\n"
		"setTimeout(reloadSidebarInfo, 1000);\n"
		"$(window).trigger('resize');\n");

	strcat(webString, "</script>\n");

	strcat(webString,
		"<div id=\"sysInfo\">\n"
		"</div>\n");

	strcat(webString,
		"<br />\n"
		"<div class=\"nav-status\">\n"
		"<div id=\"sidebarInfo\">\n"
		"</div>\n"
		"<br />\n");

	strcat(webString,
		"<table>\n"
		"<tr>\n"
		"<th colspan=\"2\">Radio Info</th>\n"
		"</tr>\n"
		"<tr>\n"
		"<td>Frequency</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%.3f MHz</td>\n", config.rf_freq);
	strcat(webString, temp_buffer);
	strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"<td>Modem</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%s</td>\n", RF_MODE[config.rf_mode]);
	strcat(webString, temp_buffer);
	strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"<td>BW</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%.1f Khz</td>\n", config.rf_bw);
	strcat(webString, temp_buffer);
	strcat(webString, "</tr>\n");
	if (config.rf_mode == RF_MODE_LoRa)
	{
		strcat(webString,
		"<tr>\n"
		"<td>SF/CR</td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%d/%d</td>\n", config.rf_sf, config.rf_cr);
		strcat(webString, temp_buffer);
		strcat(webString, "</tr>\n");
	}
	else
	{
		strcat(webString,
		"<tr>\n"
		"<td>Baud Rate</td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%.1f Kbps</td>\n", config.rf_br);
		strcat(webString, temp_buffer);
		strcat(webString, "</tr>\n");
	}

	strcat(webString,
		"<tr>\n"
		"<td>TX Power</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%s</td>\n", txPowerString(config.rf_power, config.rf_pa, config.rf_max_power).c_str());
	strcat(webString, temp_buffer);
	strcat(webString, "</tr>\n");

	float rxGain = (float)config.rf_lna_ext;
	if (config.rf_rx_boost &&
		((config.rf_type == RF_SX1261) || (config.rf_type == RF_SX1262) || (config.rf_type == RF_SX1268) || (config.rf_type == RF_SX126x)))
		rxGain += RF_RX_BOOST_GAIN_DB;
	strcat(webString,
		"<tr>\n"
		"<td>RX Gain</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%.1f dB</td>\n", rxGain);
	strcat(webString, temp_buffer);
	strcat(webString, "</tr>\n");
#if defined(T_BEAM_S3_1W)
	// Cooling fan: NTC temperature and the applied PWM duty.
	strcat(webString,
		"<tr>\n"
		"<td>Fan</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer),
			 "<td style=\"background: #ffffff;\">%.1f&deg;C/%u%%</td>\n",
			 getFanTemperature(), (unsigned)getFanDuty());
	strcat(webString, temp_buffer);
	strcat(webString, "</tr>\n");
#endif
	strcat(webString,
		"</table>\n"
		"\n");

#ifdef RF2
	strcat(webString,
		"<table>\n"
		"<tr>\n"
		"<th colspan=\"2\">Radio#2 Info</th>\n"
		"</tr>\n"
		"<tr>\n"
		"<td>Frequency</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%.3f MHz</td>\n", config.rf1_freq);
	strcat(webString, temp_buffer);
	strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"<td>Modem Mode</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%s</td>\n", RF_MODE[config.rf1_mode]);
	strcat(webString, temp_buffer);
	strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"<td>Band Width</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%.1f Khz</td>\n", config.rf1_bw);
	strcat(webString, temp_buffer);
	strcat(webString, "</tr>\n");
	if (config.rf_mode == RF_MODE_LoRa)
	{
		strcat(webString,
		"<tr>\n"
		"<td>SF/CR</td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%d/%d</td>\n", config.rf1_sf, config.rf1_cr);
		strcat(webString, temp_buffer);
		strcat(webString, "</tr>\n");
	}
	else
	{
		strcat(webString,
		"<tr>\n"
		"<td>Baud Rate</td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%.1f Kbps</td>\n", config.rf1_br);
		strcat(webString, temp_buffer);
		strcat(webString, "</tr>\n");
	}

	strcat(webString,
		"<tr>\n"
		"<td>TX Power</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%s</td>\n", txPowerString(config.rf1_power, config.rf1_pa, config.rf1_max_power).c_str());
	strcat(webString, temp_buffer);
	strcat(webString, "</tr>\n");

	float rxGain1 = (float)config.rf1_lna_ext;
	if (config.rf1_rx_boost &&
		((config.rf1_type == RF_SX1261) || (config.rf1_type == RF_SX1262) || (config.rf1_type == RF_SX1268) || (config.rf1_type == RF_SX126x)))
		rxGain1 += RF_RX_BOOST_GAIN_DB;
	strcat(webString,
		"<tr>\n"
		"<td>RX Gain</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%.1f dB</td>\n", rxGain1);
	strcat(webString, temp_buffer);
	strcat(webString, "</tr>\n");
	strcat(webString,
		"</table>\n"
		"\n");
#endif

	if (config.igate_en)
	{
		strcat(webString,
		"<br />\n"
		"<table>\n"
		"<tr>\n"
		"<th colspan=\"2\">APRS-IS SERVER</th>\n"
		"</tr>\n"
		"<tr>\n"
		"<td>HOST</td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%s</td>\n", config.igate_host);
		strcat(webString, temp_buffer);

		strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"<td>PORT</td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%d</td>\n", config.aprs_port);
		strcat(webString, temp_buffer);

		strcat(webString,
		"</tr>\n"
		"</table>\n");
	}
	strcat(webString,
		"<br />\n"
		"<table>\n"
		"<tr>\n"
		"<th colspan=\"2\">WiFi</th>\n"
		"</tr>\n"
		"<tr>\n"
		"<td>MODE</td>\n");
	const char *strWiFiMode = "OFF";
	uint8_t wifiMode = wifiModeEffective();
	if (wifiMode == WIFI_STA_FIX)
	{
		strWiFiMode = "STA";
	}
	else if (wifiMode == WIFI_AP_FIX)
	{
		strWiFiMode = "AP";
	}
	else if (wifiMode == WIFI_AP_STA_FIX)
	{
		strWiFiMode = "AP+STA";
	}

	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%s</td>\n", strWiFiMode);
	strcat(webString, temp_buffer);

	strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"<td>SSID</td>\n");

	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%s</td>\n", WiFi.SSID().c_str());
	strcat(webString, temp_buffer);

	strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"<td>RSSI</td>\n");
	if (WiFi.isConnected())
	{
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%d dBm</td>\n", WiFi.RSSI());
		strcat(webString, temp_buffer);
	}
	else
		strcat(webString, "<td style=\"background:#606060; color:#b0b0b0;\" aria-disabled=\"true\">Disconnect</td>\n");
	strcat(webString,
		"</tr>\n"
		"</table>\n"
		"<br />\n");
#ifdef BLUETOOTH
	strcat(webString,
		"<table>\n"
		"<tr>\n");

	strcat(webString,
		"<th colspan=\"2\">Bluetooth</th>\n"
		"</tr>\n"
		"<td>Master</td>\n");
	if (config.bt_master)
		strcat(webString, "<td style=\"background:#0b0; color:#030; width:50%;\">Enabled</td>\n");
	else
		strcat(webString, "<td style=\"background:#606060; color:#b0b0b0;\" aria-disabled=\"true\">Disabled</td>\n");
	strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"<tr>\n"
		"<td>NAME</td>\n");

	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%s</td>\n", config.bt_name);
	strcat(webString, temp_buffer);

	strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"<tr>\n"
		"<td>MODE</td>\n");
	const char *btMode = "";
	if (config.bt_mode == 1)
	{
		btMode = "TNC2";
	}
	else if (config.bt_mode == 2)
	{
		btMode = "KISS";
	}
	else
	{
		btMode = "NONE";
	}

	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%s</td>\n", btMode);
	strcat(webString, temp_buffer);

	strcat(webString,
		"</tr>\n"
		"<tr>\n"
		"</table>\n");
#endif
	strcat(webString, "</div>\n");

	strcat(webString,
		"</div>\n"
		"\n"
		"<div class=\"content\">\n"
		"<div id=\"lastHeard\">\n"
		"<table id=\"aprsTable\">\n<thread>\n"
		"<th colspan=\"8\" style=\"background-color: #070ac2;\">LAST HEARD <a href=\"/tnc2\" target=\"_tnc2\" style=\"color: yellow;font-size:8pt\">[RAW]</a></th>\n"
		"<tr>\n"
		"<th data-sort=\"time\" style=\"min-width:10ch\"><span><b>Time (");
	if (config.timeZone >= 0)
		strcat(webString, "+");
	// else
	//	strcat(webString, "-");

	if (config.timeZone == (int)config.timeZone)
	{
		sprintf(temp_buffer, "%d", (int)config.timeZone);
		strcat(webString, temp_buffer);
		strcat(webString, ")</b></span><span class=\"arrow\"></span></th>\n");
	}
	else
	{
		sprintf(temp_buffer, "%.1f", config.timeZone);
		strcat(webString, temp_buffer);
		strcat(webString, ")</b></span><span class=\"arrow\"></span></th>\n");
	}
	strcat(webString,
		"<th style=\"min-width:16px\">ICON</th>\n"
		"<th data-sort=\"callsign\" style=\"min-width:10ch\">Callsign<span class=\"arrow\"></span></th>\n"
		"<th>VIA LAST PATH</th>\n"
		"<th data-sort=\"dx\" style=\"min-width:5ch\">DX<span class=\"arrow\"></span></th>\n"
		"<th data-sort=\"packet\" style=\"min-width:5ch\">PACKET<span class=\"arrow\"></span></th>\n"
		"<th data-sort=\"rssi\" style=\"min-width:5ch\">RSSI<span class=\"arrow\"></span></th>\n"
		"<th data-sort=\"freq\" style=\"min-width:5ch\">FreqErr<span class=\"arrow\"></span></th>\n"
		"</tr></thread>\n<tbody id=\"aprsTableBody\"></tbody>\n"
		"</table>\n"
		"</div>\n");

	AsyncWebServerResponse *response = beginHtmlResponse(request, webString, strlen(webString));
	response->addHeader("dashboard", "content");
	response->addHeader("Cache-Control", "no-cache");
	request->send(response);
	lastHeardTimeout = millis() + 500;
	lastHeard_Flag = true;
}

void handle_sidebar(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}

	// Using dynamic memory allocation instead of String
	char *html = allocateStringMemory(6144); // Initial buffer size, adjust as needed
	if (!html)
	{
		request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
		return; // Memory allocation failed
	}

	strcpy(html,
		"<table style=\"background:white;border-collapse: unset;\">\n"
		"<tr>\n"
		"<th colspan=\"2\">Modes Enabled</th>\n"
		"</tr>\n"
		"<tr>\n");
	if (config.igate_en)
		strcat(html, "<th style=\"background:#0b0; color:#030; width:50%;border-radius: 10px;border: 2px solid white;\">IGATE</th>\n");
	else
		strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\">IGATE</th>\n");

	if (config.digi_en)
		strcat(html, "<th style=\"background:#0b0; color:#030; width:50%;border-radius: 10px;border: 2px solid white;\">DIGI</th>\n");
	else
		strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\">DIGI</th>\n");
	strcat(html,
		"</tr>\n"
		"<tr>\n");
	if (config.wx_en)
		strcat(html, "<th style=\"background:#0b0; color:#030; width:50%;border-radius: 10px;border: 2px solid white;\">WX</th>\n");
	else
		strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\">WX</th>\n");
	if (config.trk_en)
		strcat(html, "<th style=\"background:#0b0; color:#030; width:50%;border-radius: 10px;border: 2px solid white;\">TRACKER</th>\n");
	else
		strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\">TRACKER</th>\n");
	strcat(html,
		"</tr>\n"
		"</table>\n"
		"<br />\n"
		"<table style=\"background:white;border-collapse: unset;\">\n"
		"<tr>\n"
		"<th colspan=\"2\">Network Status</th>\n"
		"</tr>\n"
		"<tr>\n");
	if (aprsClient.connected() == true)
		strcat(html, "<th style=\"background:#0b0; color:#030; width:50%;border-radius: 10px;border: 2px solid white;\">APRS-IS</th>\n");
	else
		strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\" aria-disabled=\"true\">APRS-IS</th>\n");
	if (wireguard_active() == true)
		strcat(html, "<th style=\"background:#0b0; color:#030; width:50%;border-radius: 10px;border: 2px solid white;\">VPN</th>\n");
	else
		strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\" aria-disabled=\"true\">VPN</th>\n");
	strcat(html,
		"</tr>\n"
		"<tr>\n");
// strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\" aria-disabled=\"true\">4G LTE</th>\n");
#ifdef PPPOS
	if (PPP.connected())
		strcat(html, "<th style=\"background:#0b0; color:#030; width:50%;border-radius: 10px;border: 2px solid white;\">PPPoS</th>\n");
	else
#endif
		strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\" aria-disabled=\"true\">PPPoS</th>\n");
#ifdef MQTT
	if (clientMQTT.connected())
		strcat(html, "<th style=\"background:#0b0; color:#030; width:50%;border-radius: 10px;border: 2px solid white;\">MQTT</th>\n");
	else
		strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\" aria-disabled=\"true\">MQTT</th>\n");
#endif
	// if (config.fx25_mode > 0)
	// 	strcat(html, "<th style=\"background:#0b0; color:#030; width:50%;border-radius: 10px;border: 2px solid white;\">FX.25</th>\n");
	// else
	// 	strcat(html, "<th style=\"background:#606060; color:#b0b0b0;border-radius: 10px;border: 2px solid white;\" aria-disabled=\"true\">FX.25</th>\n");
	strcat(html,
		"</tr>\n"
		"</table>\n"
		"<br />\n"
		"<table>\n"
		"<tr>\n"
		"<th colspan=\"2\">STATISTICS</th>\n"
		"</tr>\n"
		"<tr>\n"
		"<td style=\"width: 60px;text-align: right;\">RADIO RX:</td>\n");

	// Convert numeric values to strings using temporary buffers
	char temp_buffer[64];
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%lu</td>\n", status.rxCount);
	strcat(html, temp_buffer);

	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td style=\"width: 60px;text-align: right;\">PACKET RX:</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%lu</td>\n", status.allCount);
	strcat(html, temp_buffer);

	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td style=\"width: 60px;text-align: right;\">PACKET TX:</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%lu</td>\n", status.txCount);
	strcat(html, temp_buffer);

	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td style=\"width: 60px;text-align: right;\">RF2INET:</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%lu</td>\n", status.rf2inet);
	strcat(html, temp_buffer);

	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td style=\"width: 60px;text-align: right;\">INET2RF:</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%lu</td>\n", status.inet2rf);
	strcat(html, temp_buffer);

	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td style=\"width: 60px;text-align: right;\">DIGI:</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%lu</td>\n", status.digiCount);
	strcat(html, temp_buffer);

	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td style=\"width: 60px;text-align: right;\">DROP/ERR:</td>\n");
	snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;\">%lu/", status.dropCount);
	strcat(html, temp_buffer);
	snprintf(temp_buffer, sizeof(temp_buffer), "%lu</td>\n", status.errorCount);
	strcat(html, temp_buffer);

	strcat(html,
		"</tr>\n"
		"</table>\n"
		"<br />\n");
	if (config.gnss_enable)
	{
		strcat(html,
		"<table>\n"
		"<tr>\n"
		"<th colspan=\"2\">GPS Info <a href=\"/gnss\" target=\"_gnss\" style=\"color: yellow;font-size:8pt\">[View]</a></th>\n"
		"</tr>\n"
		"<tr>\n"
		"<td>LAT:</td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;text-align: left;\">%f</td>\n", gps.location.lat());
		strcat(html, temp_buffer);

		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td>LON:</td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;text-align: left;\">%f</td>\n", gps.location.lng());
		strcat(html, temp_buffer);

		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td>ALT:</td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;text-align: left;\">%f</td>\n", gps.altitude.meters());
		strcat(html, temp_buffer);

		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td>SAT:</td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"background: #ffffff;text-align: left;\">%d</td>\n", gps.satellites.value());
		strcat(html, temp_buffer);

		strcat(html,
		"</tr>\n"
		"</table>\n");
	}
	strcat(html,
		"<script>\n"
		"$(window).trigger('resize');\n"
		"</script>\n");

	AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
	response->addHeader("Sidebar", "content");
	response->addHeader("Cache-Control", "no-cache");
	request->send(response);
}

void handle_symbol(AsyncWebServerRequest *request)
{
	int i;
	int sel = -1;
	for (i = 0; i < request->args(); i++)
	{
		if (request->argName(i) == "sel")
		{
			if (request->arg(i) != "")
			{
				if (isValidNumber(request->arg(i)))
				{
					sel = request->arg(i).toInt();
				}
			}
		}
	}

	char *web = allocateStringMemory(22000); // Initial buffer size, adjust as needed
	if (web)
	{
		strcat(web, "<table border=\"1\" align=\"center\">\n");
		strcat(web, "<tr><th colspan=\"16\">Table '/'</th></tr>\n");
		strcat(web, "<tr>\n");
		char lnk[200];
		for (i = 33; i < 129; i++)
		{
			memset(lnk, 0, sizeof(lnk));
			//<td><img onclick="window.opener.setValue(113,2);" src="http://aprs.nakhonthai.net/symbols/icons/113-2.png"></td>
			if (sel == -1)
				sprintf(lnk, "<td><img onclick=\"window.opener.setValue(%d,1);\" src=\"http://aprs.nakhonthai.net/symbols/icons/%d-1.png\"></td>", i, i);
			else
				sprintf(lnk, "<td><img onclick=\"window.opener.setValue(%d,%d,1);\" src=\"http://aprs.nakhonthai.net/symbols/icons/%d-1.png\"></td>", sel, i, i);
			strcat(web, lnk);

			if (((i % 16) == 0) && (i < 126))
				strcat(web, "</tr>\n<tr>\n");
		}
		strcat(web, "</tr>");
		strcat(web, "</table>\n<br />");
		strcat(web, "<table border=\"1\" align=\"center\">\n");
		strcat(web, "<tr><th colspan=\"16\">Table '\\'</th></tr>\n");
		strcat(web, "<tr>\n");
		for (i = 33; i < 129; i++)
		{
			memset(lnk, 0, sizeof(lnk));
			if (sel == -1)
				sprintf(lnk, "<td><img onclick=\"window.opener.setValue(%d,2);\" src=\"http://aprs.nakhonthai.net/symbols/icons/%d-2.png\"></td>", i, i);
			else
				sprintf(lnk, "<td><img onclick=\"window.opener.setValue(%d,%d,2);\" src=\"http://aprs.nakhonthai.net/symbols/icons/%d-2.png\"></td>", sel, i, i);
			strcat(web, lnk);
			if (((i % 16) == 0) && (i < 126))
				strcat(web, "</tr>\n<tr>\n");
		}
		strcat(web, "</tr>");
		strcat(web, "</table>\n");
		size_t len = strlen(web);
		AsyncWebServerResponse *response = request->beginResponse_P(200, String(F("text/html")), (const uint8_t *)web, len);
		response->addHeader("Symbol", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
		free(web);
	}
}

void handle_sysinfo(AsyncWebServerRequest *request)
{
	// Using dynamic memory allocation instead of String
	char *html = allocateStringMemory(4096); // Initial buffer size, adjust as needed
	if (!html)
	{
		request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
		return; // Memory allocation failed
	}

	strcpy(html,
		"<table style=\"table-layout: fixed;border-collapse: unset;border-radius: 10px;border-color: #ee800a;border-style: ridge;border-spacing: 1px;border-width: 4px;background: #ee800a;\">\n"
		"<tr>\n"
		"<th><span><b>Up Time</b></span></th>\n"
		"<th><span>RAM(KByte)</span></th>\n");
#ifdef BOARD_HAS_PSRAM
	strcat(html, "<th><span>PSRAM(KByte)</span></th>\n");
#endif
	strcat(html, "<th><span>SPIFFS(KByte)</span></th>\n");
	#ifdef SDCARD
	if (sdCardMounted && (SD.cardType() != CARD_NONE))
	{
		strcat(html, "<th><span>SD Card</span></th>\n");
	}
	#endif
	if (VBat_Flag){
		strcat(html, "<th><span>VBat(V)</span></th>\n");
	}
	strcat(html,
		"<th><span>CPU(Mhz)</span></th>\n"
		"<th><span>CPU.Temp(ยฐC)</span></th>\n");

	strcat(html,
		"</tr>\n"
		"<tr>\n");
	// time_t tn = time(NULL) - systemUptime;
	//  char* uptime = String(day(tn) - 1, DEC) + "D " + String(hour(tn), DEC) + ":" + String(minute(tn), DEC) + ":" + String(second(tn), DEC);
	// String uptime = String(day(tn) - 1, DEC) + "D " + String(hour(tn), DEC) + ":" + String(minute(tn), DEC);
	char strTime[20];
	convertSecondsToDHMS(strTime, (millis() / 1000) - upTimeStamp);

	char temp_buffer[512];
	snprintf(temp_buffer, sizeof(temp_buffer), "<td><b>%s</b></td>\n", strTime);
	strcat(html, temp_buffer);

	snprintf(temp_buffer, sizeof(temp_buffer), "<td><b>%.1f/%.1f</b></td>\n", (float)ESP.getFreeHeap() / 1000, (float)ESP.getHeapSize() / 1000);
	strcat(html, temp_buffer);

#ifdef BOARD_HAS_PSRAM
	snprintf(temp_buffer, sizeof(temp_buffer), "<td><b>%.1f/%.1f</b></td>\n", (float)ESP.getFreePsram() / 1000, (float)ESP.getPsramSize() / 1000);
	strcat(html, temp_buffer);
#endif

	unsigned long cardTotal = LITTLEFS.totalBytes();
	unsigned long cardUsed = LITTLEFS.usedBytes();
	snprintf(temp_buffer, sizeof(temp_buffer), "<td><b>%.1f/%.1f</b></td>\n", (double)cardUsed / 1024, (double)cardTotal / 1024);
	strcat(html, temp_buffer);

#ifdef SDCARD
	if (sdCardMounted && (SD.cardType() != CARD_NONE))
	{
		strcat(webString, "<b>SD Card: </b>");
		const char *sdTypeName = "UNKNOWN";
		uint8_t sdType = SD.cardType();
		if (sdType == CARD_MMC)
			sdTypeName = "MMC";
		else if (sdType == CARD_SD)
			sdTypeName = "SDSC";
		else if (sdType == CARD_SDHC)
			sdTypeName = "SDHC/SDXC";
		else if (sdType == CARD_NONE)
			sdTypeName = "NONE";
		snprintf(temp_buffer, sizeof(temp_buffer), "Type: %s,%.2f MByte</div>\n", sdTypeName, (double)SD.cardSize() / 1048576.0);
		strcat(html, temp_buffer);
	}
#endif

	if (VBat_Flag)
	{
		snprintf(temp_buffer, sizeof(temp_buffer), "<td><b>%.2f</b></td>\n", VBat);
		strcat(html, temp_buffer);
	}

	snprintf(temp_buffer, sizeof(temp_buffer), "<td><b>%d</b></td>\n", ESP.getCpuFreqMHz());
	strcat(html, temp_buffer);

	ESPCPUTemp tempSensor;
	if (tempSensor.begin())
	{
		snprintf(temp_buffer, sizeof(temp_buffer), "<td><b>%.1f</b></td>\n", tempSensor.getTemp());
		strcat(html, temp_buffer);
	}
	else
	{
		strcat(html, "<td><b>N/A</b></td>\n");
	}
	// html += "<td style=\"background: #f00\"><b>" + String(ESP.getCycleCount()) + "</b></td>\n";
	strcat(html,
		"</tr>\n"
		"</table>\n");

	// request->send(200, "text/html", html); // send to someones browser when asked
	AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
	response->addHeader("Sysinfo", "content");
	response->addHeader("Cache-Control", "no-cache");
	request->send(response);
}

void event_lastHeard(bool gethtml)
{
	// log_d("Event count: %d",lastheard_events.count());
	// if (lastheard_events.count() == 0)
	//	return;

	struct pbuf_t aprs;
	ParseAPRS aprsParse;
	struct tm tmstruct, tmNow;

	// Using dynamic memory allocation instead of String
	char temp_html[100];
	char *html = allocateStringMemory(16384); // Initial buffer size, adjust as needed
	if (html==nullptr)
	{
		return; // Memory allocation failed
	}
	time_t timeNow = time(NULL);

	// log_d("Create html last heard");
	localtime_r(&timeNow, &tmNow);
	// strcat(webString, "  { time: \"21:54:23\", icon: \"91-1.png\", callsign: \"HS5TQA-7\", path: \"RF: WIDE1-1\", dx: 0.0, packet: 2, audio: -19.6 },\n");
	strcpy(html, "[");
	for (int i = 0; i < PKGLISTSIZE; i++)
	{
		if (i >= PKGLISTSIZE)
			break;
		pkgListType pkg = getPkgList(i);
		if (pkg.time > 0)
		{
			// if (pkg.raw == nullptr || pkg.length == 0)
			// 	continue;
			// bool validText = true;
			// for (size_t ci = 0; ci < pkg.length; ci++)
			// {
			// 	if (!isprint((unsigned char)pkg.raw[ci]))
			// 	{
			// 		validText = false;
			// 		break;
			// 	}
			// }
			// if (!validText)
			// 	continue;

			int packet = pkg.pkg;
			if (pkg.raw == NULL || pkg.length == 0)
				continue;
			char *pos_gt = strchr(pkg.raw, '>'); // Find first position of '>'
			int start_val = pos_gt ? (pos_gt - pkg.raw) : -1;
			char src_call[11] = "";
			if (start_val > 3 && start_val < (int)sizeof(src_call) - 1)
			{
				// Extract src_call substring
				memcpy(src_call, pkg.raw, start_val);
				src_call[start_val] = '\0';

				memset(&aprs, 0, sizeof(pbuf_t));
				aprs.buf_len = sizeof(aprs.data);
				size_t copy_len = pkg.length;
				if (copy_len > sizeof(aprs.data) - 1)
					copy_len = sizeof(aprs.data) - 1;
				aprs.packet_len = (int)copy_len;
				memcpy(aprs.data, pkg.raw, copy_len);
				aprs.data[copy_len] = '\0';

				char *pos_colon = strchr(pkg.raw, ':');
				char *pos_comma = strchr(pkg.raw, ',');
				char *pos_gt2 = strstr(pkg.raw + 2, ">"); // Find '>' starting from position 2
				char *pos_dash = pos_gt2 ? strchr(pos_gt2, '-') : NULL;

				int start_info = pos_colon ? (pos_colon - pkg.raw) : -1;
				int end_ssid = pos_comma ? (pos_comma - pkg.raw) : -1;
				int start_dst = pos_gt2 ? (pos_gt2 - pkg.raw) : -1;
				int start_dstssid = pos_dash ? (pos_dash - pkg.raw) : -1;

				// Reject malformed packets instead of indexing outside aprs.data
				if (start_dst <= 0 || start_info <= start_dst || start_info >= (int)copy_len ||
					(end_ssid > 0 && end_ssid >= (int)copy_len) ||
					(start_dstssid >= (int)copy_len))
					continue;

				char path[256] = "";

				if ((end_ssid > start_dst) && (end_ssid < start_info))
				{
					int path_len = start_info - end_ssid - 1;
					if (path_len > (int)sizeof(path) - 1)
						path_len = (int)sizeof(path) - 1;
					memcpy(path, pkg.raw + end_ssid + 1, path_len);
					path[path_len] = '\0';
				}
				if (end_ssid < 5)
					end_ssid = start_info;
				if (end_ssid < start_dst)
					continue;
				if ((start_dstssid > start_dst) && (start_dstssid < start_dst + 10))
				{
					aprs.dstcall_end_or_ssid = &aprs.data[start_dstssid];
				}
				else
				{
					aprs.dstcall_end_or_ssid = &aprs.data[end_ssid];
				}
				aprs.info_start = &aprs.data[start_info + 1];
				aprs.dstname = &aprs.data[start_dst + 1];
				aprs.dstname_len = end_ssid - start_dst;
				aprs.dstcall_end = &aprs.data[end_ssid];
				aprs.srccall_end = &aprs.data[start_dst];

				// Serial.println(aprs.info_start);
				if (aprsParse.parse_aprs(&aprs))
				{
					pkg.calsign[10] = 0;
					// time_t tm = pkg.time;
					localtime_r(&pkg.time, &tmstruct);
					char strTime[20];
					// if (tmNow.tm_mday == tmstruct.tm_mday)
					//	sprintf(strTime, "%02d:%02d:%02d", tmstruct.tm_hour, tmstruct.tm_min, tmstruct.tm_sec);
					// else
					sprintf(strTime, "%02d %02d:%02d:%02d", tmstruct.tm_mday, tmstruct.tm_hour, tmstruct.tm_min, tmstruct.tm_sec);
					// String str = String(tmstruct.tm_hour, DEC) + ":" + String(tmstruct.tm_min, DEC) + ":" + String(tmstruct.tm_sec, DEC);

					// Append to html
					// strcat(html, "  { time: \"21:54:23\", icon: \"91-1.png\", callsign: \"HS5TQA-7\", path: \"RF: WIDE1-1\", dx: 0.0, packet: 2, rssi: -19.6 },\n");
					
					// "idx" lets the browser open /aprsinfo?idx=N for that row
					snprintf(temp_html, sizeof(temp_html), "{\"time\":\"%s\",\"idx\":%d,", strTime, i);
					strcat(html, temp_html);
					char fileImg[64] = "";
					bool pkgINET = false;
					uint8_t sym = (uint8_t)aprs.symbol[1];
					if (sym > 31 && sym < 127)
					{
						if (aprs.symbol[0] > 64 && aprs.symbol[0] < 91) // table A-Z
						{
							snprintf(fileImg, sizeof(fileImg), "%d", sym);
							// if (aprs.symbol[0] == 92)
							// {
							// 	strcat(fileImg, "-2.png");
							// }
							// else if (aprs.symbol[0] == 47)
							// {
							strcat(fileImg, "-1.png");
							//}

							// snprintf(temp_html, sizeof(temp_html), "<td><b>%c</b></td>", aprs.symbol[0]);
							snprintf(temp_html, sizeof(temp_html), "\"icon\":\"%s\",", fileImg);
							strcat(html, temp_html);
						}
						else
						{
							snprintf(fileImg, sizeof(fileImg), "%d", sym);
							if (aprs.symbol[0] == 92)
							{
								strcat(fileImg, "-2.png");
							}
							else if (aprs.symbol[0] == 47)
							{
								strcat(fileImg, "-1.png");
							}
							else
							{
								strcpy(fileImg, "dot.png");
							}
							// snprintf(temp_html, sizeof(temp_html), "<td><img src=\"http://aprs.nakhonthai.net/symbols/icons/%s\"></td>", fileImg);
							snprintf(temp_html, sizeof(temp_html), "\"icon\":\"%s\",", fileImg);
							strcat(html, temp_html);
						}
					}
					else
					{
						// strcat(html, "<td><img src=\"http://aprs.nakhonthai.net/symbols/icons/dot.png\"></td>");
						strcat(html, "\"icon\":\"dot.png\",");
					}

					if (aprs.srcname_len > 0 && aprs.srcname_len < 10) // Get Item/Object
					{
						char itemname[10];
						memset(&itemname, 0, 10);
						memcpy(&itemname, aprs.srcname, aprs.srcname_len);
						snprintf(temp_html, sizeof(temp_html), "\"callsign\":\"%s(%s)\",", itemname, src_call);
						strcat(html, temp_html);
					}
					else
					{
						snprintf(temp_html, sizeof(temp_html), "\"callsign\":\"%s\",", src_call);
						strcat(html, temp_html);
					}
					// strcat(html, "</td>");
					// rfch: 1 = received on RF1, 2 = received on RF2, 0 = INET/TNC
					const char *rfSrc = (pkg.rfch == 2) ? "RF2" : ((pkg.rfch == 0) ? "INET" : "RF1");
					if (strlen(path) == 0)
					{
						snprintf(temp_html, sizeof(temp_html), "\"path\":\"%s: DIRECT\",", rfSrc);
						strcat(html, temp_html);
					}
					else
					{
						// Find last occurrence of ','
						char *last_comma = strrchr(path, ',');
						char LPath[256] = "";
						if (last_comma != NULL)
						{
							strncpy(LPath, last_comma + 1, sizeof(LPath) - 1);
							LPath[sizeof(LPath) - 1] = '\0';
						}
						else
						{
							strncpy(LPath, path, sizeof(LPath) - 1);
							LPath[sizeof(LPath) - 1] = '\0';
						}
						// if(path.indexOf("qAR")>=0 || path.indexOf("qAS")>=0 || path.indexOf("qAC")>=0){ //Via from Internet Server
						pkgINET = false;
						if (strstr(path, "qA") != NULL || strstr(path, "TCPIP") != NULL)
						{
							snprintf(temp_html, sizeof(temp_html), "\"path\":\"INET:%s\",", LPath);
							strcat(html, temp_html);
							pkgINET = true;
						}
						else
						{
							if (strchr(path, '*') != NULL)
							{
								snprintf(temp_html, sizeof(temp_html), "\"path\":\"DIGI(%s): %s\",", rfSrc, path);
								strcat(html, temp_html);
							}
							else
							{
								snprintf(temp_html, sizeof(temp_html), "\"path\":\"%s: %s\",", rfSrc, path);
								strcat(html, temp_html);
							}
						}
					}
					// html += "<td>" + path + "</td>";
					if (aprs.flags & F_HASPOS)
					{
						double lat, lon;
						if (gps.location.isValid())
						{
							lat = gps.location.lat();
							lon = gps.location.lng();
						}
						else
						{
							lat = config.igate_lat;
							lon = config.igate_lon;
						}
						double dtmp = aprsParse.direction(lon, lat, aprs.lng, aprs.lat);
						double dist = aprsParse.distance(lon, lat, aprs.lng, aprs.lat);
						snprintf(temp_html, sizeof(temp_html), "\"dx\":\"%.1fkm/%.0fยฐ\",", dist, dtmp);
						strcat(html, temp_html);
					}
					else
					{
						strcat(html, "\"dx\":\"-\",");
					}
					snprintf(temp_html, sizeof(temp_html), "\"packet\":\"%d\",", packet);
					strcat(html, temp_html);
					if (pkgINET)
					{
						strcat(html, "\"rssi\":\"-\",");
					}
					else
					{
						float rssi = pkg.rssi;
						// if (audBV < -20.0F)
						// {
						// 	strcat(html, " audio:\"");
						// }
						// else if (audBV > -5.0F)
						// {
						// 	strcat(html, "<td style=\"color: #f00000;\">");
						// }
						// else
						// {
						// 	strcat(html, "<td style=\"color: #008000;\">");
						// }
						snprintf(temp_html, sizeof(temp_html), "\"rssi\":\"%.1f\",", rssi);
						strcat(html, temp_html);
						// strcat(html, "dBV</td></tr>\n");
					}

					if (config.rf_mode != RF_MODE_AIS)
					{
						if (pkg.freqErr == 0)
						{
							strcat(html, "\"freqErr\":\"-\"},");
						}
						else
						{
							snprintf(temp_html, sizeof(temp_html), "\"freqErr\":\"%dHz\"},", (int)pkg.freqErr);
							strcat(html, temp_html);
						}
					}
					// log_d("%s",html_ptr);
				}
			}
		}
	}
	html[strlen(html) - 1] = '\0'; // Remove the last comma
	if (html[0] == '[')
		strcat(html, "]");

	size_t len = strlen(html);
	// char *info = (char *)calloc(len + 1, sizeof(char));
	// if (info)
	// {
	// 	strcpy(info, html);
	if (len > 10)
		lastheard_events.send(html, "lastHeard", millis() / 1000, 1000);
	// 	free(info);
	// }

	free(html);
}

String event_chatMessage(bool gethtml)
{
	// log_d("Event count: %d",lastheard_events.count());
	// if (message_events.count() == 0)
	//	return "NO";

	struct tm tmstruct, tmNow;

	// Using dynamic memory allocation instead of String
	char *html = allocateStringMemory(8192); // Initial buffer size, adjust as needed
	if (!html)
	{
		return String(""); // Memory allocation failed
	}

	time_t timen = time(NULL);
	localtime_r(&timen, &tmNow);

	strcpy(html,
		"<tr>\n"
		"<th style=\"width:60pt\"><span><b>Time (");
	if (config.timeZone >= 0)
		strcat(html, "+");

	// Convert timezone to string
	char temp_buffer[64];
	if (config.timeZone == (int)config.timeZone)
	{
		snprintf(temp_buffer, sizeof(temp_buffer), "%d", (int)config.timeZone);
		strcat(html, temp_buffer);
		strcat(html, ")</b></span></th>\n");
	}
	else
	{
		snprintf(temp_buffer, sizeof(temp_buffer), "%.1f", config.timeZone);
		strcat(html, temp_buffer);
		strcat(html, ")</b></span></th>\n");
	}
	// strcat(html, "<th style=\"min-width:16px\">ICON</th>\n");

	strcat(html,
		"<th style=\"width:70pt\">Callsign</th>\n"
		"<th>Message</th>\n"
		"<th style=\"width:10pt\">ACK</th>\n"
		"<th style=\"width:20pt\">msgID</th>\n"
		"</tr>\n");

	pkgMsgSort(msgQueue);
	for (int i = 0; i < PKGLISTSIZE; i++)
	{
		if (i >= PKGLISTSIZE)
			break;
		msgType pkg = getMsgList(i);
		if (pkg.time > 0)
		{
			// String line = String(pkg.text); // Not needed anymore

			pkg.callsign[sizeof(pkg.callsign) - 1] = 0;
			// time_t tm = pkg.time;
			localtime_r(&pkg.time, &tmstruct);
			char strTime[10];
			// sprintf(strTime, "%02d:%02d:%02d", tmstruct.tm_hour, tmstruct.tm_min, tmstruct.tm_sec);
			if (tmNow.tm_mday == tmstruct.tm_mday)
				sprintf(strTime, "%02d:%02d:%02d", tmstruct.tm_hour, tmstruct.tm_min, tmstruct.tm_sec);
			else
				sprintf(strTime, "%dd %02d:%02d", tmstruct.tm_mday, tmstruct.tm_hour, tmstruct.tm_min);
			// String str = String(tmstruct.tm_hour, DEC) + ":" + String(tmstruct.tm_min, DEC) + ":" + String(tmstruct.tm_sec, DEC);

			if (pkg.ack > 0)
			{
				strcat(html, "<tr style=\"background-color: #f1697dff;\">\n");
			}
			else if (pkg.ack == -1)
			{
				strcat(html, "<tr style=\"background-color: #7ff1c5ff;\">\n");
			}
			else if (pkg.ack == -2)
			{
				strcat(html, "<tr style=\"background-color: #73caf0ff;\">\n");
			}
			else
			{
				strcat(html, "<tr style=\"background-color: #f55353ff;\">\n");
			}

			strcat(html, "<td>");
			strcat(html, strTime);
			strcat(html, "</td>");

			strcat(html, "<td>");
			strcat(html, pkg.callsign);
			strcat(html, "</td>");

			strcat(html, "<td style=\"text-align: left;\">");
			strcat(html, pkg.text);
			strcat(html, "</td>");

			if (pkg.ack > 0)
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<td>%d/%d</td>", pkg.ack, config.msg_retry);
				strcat(html, temp_buffer);
			}
			else if (pkg.ack == -1)
			{
				strcat(html, "<td>RX</td>");
			}
			else if (pkg.ack == -2)
			{
				strcat(html, "<td>TX</td>");
			}
			else
			{
				strcat(html, "<td>TF</td>");
			}

			snprintf(temp_buffer, sizeof(temp_buffer), "<td>%d</td></tr>\n", pkg.msgID);
			strcat(html, temp_buffer);
		}
	}

	size_t html_len = strlen(html);
	log_d("HTML Length=%d Byte gethtml:%d event_cnt:%d", html_len, gethtml, message_events.count());

	if (gethtml)
	{
		String result = String(html); // Convert back to String for return
		free(html);					  // Free the allocated memory
		return result;
	}

	if (message_events.count() > 0)
	{
		char *info = (char *)calloc(html_len + 1, sizeof(char)); // +1 for null terminator
		if (info)
		{
			strcpy(info, html);
			message_events.send(info, "chatMsg", time(NULL), 5000);
			free(info);
		}
	}

	free(html); // Free the allocated memory
	return String("");
}

void handle_storage(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}

	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	const char *dirname = "/";
	char strTime[100];

	unsigned long cardTotal = LITTLEFS.totalBytes();
	unsigned long cardUsed = LITTLEFS.usedBytes();

// #ifdef NAWS4
// render:
// #endif
	if (request->hasArg("delete"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "FILE")
			{
				String path = request->arg(i);
#ifdef SDCARD
				if (request->hasArg("sddelete"))
				{
					if (SD.remove("/" + path))
					{
#ifdef DEBUG
						Serial.println("SD File deleted: " + path);
#endif
					}
#ifdef DEBUG
					else
					{
						Serial.println("SD Delete failed: " + path);
					}
#endif
					//goto render;
				}
#endif

#ifdef DEBUG
				Serial.println("Deleting file: " + path);
#endif
				if (LITTLEFS.remove("/" + path))
				{
					// html = "File deleted";
#ifdef DEBUG
					Serial.println("File deleted");
#endif
				}
				else
				{
					// html = "Delete failed";
#ifdef DEBUG
					Serial.println("Delete failed");
#endif
				}
				break;
			}
		}
	}
	else if (request->hasArg("download"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "FILE")
			{
				String path = request->arg(i);
				String dataType = "";
				if (path.endsWith(".src"))
					path = path.substring(0, path.lastIndexOf("."));
				else if (path.endsWith(".htm"))
					dataType = "text/html";
				else if (path.endsWith(".csv"))
					dataType = "text/csv";
				else if (path.endsWith(".css"))
					dataType = "text/css";
				else if (path.endsWith(".xml"))
					dataType = "text/xml";
				else if (path.endsWith(".png"))
					dataType = "image/png";
				else if (path.endsWith(".gif"))
					dataType = "image/gif";
				else if (path.endsWith(".jpg"))
					dataType = "image/jpeg";
				else if (path.endsWith(".ico"))
					dataType = "image/x-icon";
				else if (path.endsWith(".svg"))
					dataType = "image/svg+xml";
				else if (path.endsWith(".ico"))
					dataType = "image/x-icon";
				else if (path.endsWith(".js"))
					dataType = "application/javascript";
				else if (path.endsWith(".pdf"))
					dataType = "application/pdf";
				else if (path.endsWith(".zip"))
					dataType = "application/zip";
				else if (path.endsWith(".cfg"))
					dataType = "plain/text";
				else if (path.endsWith(".json"))
					dataType = "application/json";
				else if (path.endsWith(".gz"))
				{
					if (path.startsWith("/gz/htm"))
						dataType = "text/html";
					else if (path.startsWith("/gz/css"))
						dataType = "text/css";
					else if (path.startsWith("/gz/csv"))
						dataType = "text/csv";
					else if (path.startsWith("/gz/xml"))
						dataType = "text/xml";
					else if (path.startsWith("/gz/js"))
						dataType = "application/javascript";
					else if (path.startsWith("/gz/svg"))
						dataType = "image/svg+xml";
					else
						dataType = "application/x-gzip";
				}
				else
				{
					dataType = "application/octet-stream";
					path = path.substring(0, path.lastIndexOf("."));
					// html = "File type not support";
					// request->send_P(404, PSTR("text/plain"), PSTR("File type not support"));
					// break;
				}

				if (path != "" && dataType != "")
				{
					String file = "/" + path;
					// request->send(LITTLEFS, file, dataType, true);
					AsyncWebServerResponse *response = request->beginResponse(LITTLEFS, file, dataType, true);
					// response->addHeader("Content-Disposition","attachment");
					request->send(response);
				}
				else
				{
					if (dataType != "")
						request->send_P(404, PSTR("text/plain"), PSTR("ContentType Not Support"));
					else
						request->send_P(404, PSTR("text/plain"), PSTR("File Not found"));
				}
				return;
			}
		}
	}

	// Using dynamic memory allocation instead of String
	char *webString = allocateStringMemory(16384); // Initial buffer size, adjust as needed
	if (!webString)
	{
		request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
		return; // Memory allocation failed
	}

	strcat(webString, "<script type=\"text/javascript\">\n"
					  "function sub(obj){"
					  "var fileName = obj.value.split('\\\\');"
					  "document.getElementById('file-input').innerHTML = '   '+ fileName[fileName.length-1];"
					  "}\n"
					  //"var form = document.getElementById('upload_form');"
					  "$('form').submit(function(e){"
					  "e.preventDefault();"
					  "var data = new FormData(e.currentTarget);\n"

					  "if(e.currentTarget.id === 'upload_form'){ document.getElementById('upload_sumbit').disabled = true;"
					  "var formUp = $('#upload_form')[0];"
					  "var dataUp = new FormData(formUp);"
					  //"document.getElementById('upload_sumbit').disabled = true;"
					  "$.ajax({"
					  "url: '/upload',"
					  "type: 'POST',"
					  "data: dataUp,"
					  "contentType: false,"
					  "processData:false,"
					  "xhr: function() {"
					  "var xhr = new window.XMLHttpRequest();"
					  "xhr.upload.addEventListener('progress', function(evt) {"
					  "if (evt.lengthComputable) {"
					  "var per = evt.loaded / evt.total;"
					  "$('#prg').html(Math.round(per*100) + '%');"
					  "$('#bar').css('width',Math.round(per*100) + '%');"
					  "}"
					  "}, false);"
					  "return xhr;"
					  "},"
					  "success:function(d, s) {"
					  "alert('Upload Success');"
					  "loadTab(\"/storage\");\n"
					  "},"
					  "error: function (a, b, c) {"
					  "}"
					  "});"
					  //"});"
					  "}else{"
					  "$.ajax({"
					  "url: '/storage',"
					  "type: 'POST',"
					  "data: data,"
					  "contentType: false,"
					  "processData:false,"
					  "success:function(d, s) {"
					  //"alert('Upload Success');"
					  "if(e.currentTarget.id===\"formDelete\") loadTab(\"/storage\");\n"
					  "},"
					  "error: function (a, b, c) {"
					  "}"
					  "});"
					  //"});"
					  "}"
					  "});"
					  "</script>");

	strcat(webString,
		"<div style=\"font-size: 8pt;text-align:left;\">"
		"<b>Total space: </b>");

	char temp_buffer[512];
	if (cardTotal > 1000000)
	{
		snprintf(temp_buffer, sizeof(temp_buffer), "%.2f MByte ,", (double)cardTotal / 1048576);
		strcat(webString, temp_buffer);
	}
	else
	{
		snprintf(temp_buffer, sizeof(temp_buffer), "%.2f KByte ,", (double)cardTotal / 1024);
		strcat(webString, temp_buffer);
	}

	strcat(webString, "<b>Used space: </b>");
	snprintf(temp_buffer, sizeof(temp_buffer), "%.2f KByte", (double)cardUsed / 1024);
	strcat(webString, temp_buffer);

	

	snprintf(temp_buffer, sizeof(temp_buffer), "</br>Listing directory: </b>%s</div>\n", dirname);
	strcat(webString, temp_buffer);

	File root = LITTLEFS.open(dirname);
	if (!root)
	{
		strcat(webString, "Failed to open directory\n");
		// return;
	}
	if (!root.isDirectory())
	{
		strcat(webString, "Not a directory");
		// return;
	}

	#ifdef SDCARD
	// ===== SD Card Section (NAWS4) =====
	strcat(webString,"<br><div style=\"font-size:8pt;text-align:left;\">");
	if (sdCardMounted && (SD.cardType() != CARD_NONE))
	{
		strcat(webString, "<b>SD Card: </b>");
		const char *sdTypeName = "UNKNOWN";
		uint8_t sdType = SD.cardType();
		if (sdType == CARD_MMC)
			sdTypeName = "MMC";
		else if (sdType == CARD_SD)
			sdTypeName = "SDSC";
		else if (sdType == CARD_SDHC)
			sdTypeName = "SDHC/SDXC";
		else if (sdType == CARD_NONE)
			sdTypeName = "NONE";
		snprintf(temp_buffer, sizeof(temp_buffer), "Type: %s, Size: %.2f MByte</div>\n", sdTypeName, (double)SD.cardSize() / 1048576.0);
		strcat(webString, temp_buffer);

		fs::File sdRoot = SD.open("/");
		if (sdRoot)
		{
			fs::File sdFile = sdRoot.openNextFile();
			strcat(webString, "<table border=\"1\"><tr align=\"center\" bgcolor=\"#0ADD9C\"><th width=\"100\"><b>SD DIRECTORY</b></th><th><b>SD FILE NAME</b></th><th width=\"100\"><b>SIZE(Byte)</b></th><th width=\"170\"><b>DATE TIME</b></th><th width=\"50\"><b>DELETE</b></th><th width=\"100\"><b>DOWNLOAD</b></th></tr>");
			while (sdFile)
			{
				if (strlen(webString) > 15000)
					break;
				const char *fName = sdFile.name();
				if (sdFile.isDirectory())
				{
					snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td>%s</td><td></td><td></td><td></td><td></td><td></td></tr>\n", fName);
					strcat(webString, temp_buffer);
				}
				else
				{
					snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td>/sd</td><td align=\"left\"><a href=\"/sddownload?FILE=%s\" target=\"_blank\">%s</a></td><td align=\"right\">%d</td>", fName, fName, (int)sdFile.size());
					strcat(webString, temp_buffer);
					time_t t = sdFile.getLastWrite();
					struct tm *tmstruct = localtime(&t);
					sprintf(strTime, "<td align=\"center\">%d-%02d-%02d %02d:%02d:%02d</td>", (tmstruct->tm_year) + 1900, (tmstruct->tm_mon) + 1, tmstruct->tm_mday, tmstruct->tm_hour, tmstruct->tm_min, tmstruct->tm_sec);
					strcat(webString, strTime);
					snprintf(temp_buffer, sizeof(temp_buffer), "<td align=\"center\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formSDDelete\" method=\"post\"><input name=\"sddelete\" type=\"hidden\" /><input name=\"FILE\" type=\"hidden\" value=\"%s\" /><button name=\"commit\" type=\"submit\" style=\"background-color:red;color:white\">X</button></form></td>\n", fName);
					strcat(webString, temp_buffer);
					snprintf(temp_buffer, sizeof(temp_buffer), "<td align=\"center\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formSDDownload\" method=\"post\"><input name=\"sddownload\" type=\"hidden\" /><input name=\"FILE\" type=\"hidden\" value=\"%s\" /><button name=\"commit\" type=\"submit\" style=\"background-color:green;color:white\">DOWNLOAD</button></form></td></tr>\n", fName);
					strcat(webString, temp_buffer);
				}
				sdFile = sdRoot.openNextFile();
			}
			strcat(webString, "</table>\n");
			sdRoot.close();
		}
		else
		{
			strcat(webString, "Failed to open SD directory</div>\n");
		}
	}
	else
	{
		strcat(webString, "<b>SD Card: </b>Not detected / Not mounted</div>\n");
	}
#endif

	File file = root.openNextFile();
	strcat(webString, "<table border=\"1\"><tr align=\"center\" bgcolor=\"#03DDFC\"><th width=\"100\"><b>DIRECTORY</b></th><th><b>FILE NAME</b></th><th width=\"100\"><b>SIZE(Byte)</b></th><th width=\"170\"><b>DATE TIME</b></th><th width=\"50\"><b>DELETE</b></th><th width=\"100\"><b>DOWNLOAD</b></th></tr>");
	while (file)
	{
		if (strlen(webString) > 15000)
			break;
		if (file.isDirectory())
		{
			// webString += "<tr><td>DIR : ");
			snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td>%s</td>", file.name());
			strcat(webString, temp_buffer);
			time_t t = file.getLastWrite();
			struct tm *tmstruct = localtime(&t);
			sprintf(strTime, "<td></td><td></td><td align=\"right\">%d-%02d-%02d %02d:%02d:%02d</td>", (tmstruct->tm_year) + 1900, (tmstruct->tm_mon) + 1, tmstruct->tm_mday, tmstruct->tm_hour, tmstruct->tm_min, tmstruct->tm_sec);
			strcat(webString, strTime);
			// if (levels) {
			//	listDir(fs, file.name(), levels - 1);
			// }
			strcat(webString, "<td></td></tr>\n");
		}
		else
		{
			/*Serial.print("  FILE: ");
			Serial.print(file.name());*/
			// char *fName = String(file.name()).substring(1).c_str(); // Not needed for full path
			const char *fName = file.name();
			snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td>/</td><td align=\"left\"><a href=\"/download?FILE=%s\" target=\"_blank\">%s</a></td>", fName, fName);
			strcat(webString, temp_buffer);
			// Serial.print("  SIZE: ");
			snprintf(temp_buffer, sizeof(temp_buffer), "<td align=\"right\">%d</td>", file.size());
			strcat(webString, temp_buffer);
			time_t t = file.getLastWrite();
			struct tm *tmstruct = localtime(&t);
			sprintf(strTime, "<td align=\"center\">%d-%02d-%02d %02d:%02d:%02d</td>", (tmstruct->tm_year) + 1900, (tmstruct->tm_mon) + 1, tmstruct->tm_mday, tmstruct->tm_hour, tmstruct->tm_min, tmstruct->tm_sec);
			strcat(webString, strTime);
			snprintf(temp_buffer, sizeof(temp_buffer), "<td align=\"center\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formDelete\" method=\"post\"><input name=\"delete\" type=\"hidden\" /><input name=\"FILE\" type=\"hidden\" value=\"%s\" /><button name=\"commit\" id=\"btnDelete\" type=\"submit\" style=\"background-color:red;color:white\">X</button></form></td>\n", fName);
			strcat(webString, temp_buffer);
			snprintf(temp_buffer, sizeof(temp_buffer), "<td align=\"center\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formDownload\" method=\"post\"><input name=\"download\" type=\"hidden\" /><input name=\"FILE\" type=\"hidden\" value=\"%s\" /><button name=\"commit\" id=\"btnDownload\" type=\"submit\" style=\"background-color:green;color:white\">DOWNLOAD</button></form></td></tr>\n", fName);
			strcat(webString, temp_buffer);
		}
		file = root.openNextFile();
	}
	strcat(webString, "</table>\n");

	// UPLOAD CONFIGURATION FILE
	strcat(webString, "<br><form accept-charset=\"UTF-8\" action=\"#\" "
					  "class=\"form-horizontal\" id=\"upload_form\" method=\"post\" "
					  "enctype=\"multipart/form-data\">\n");

	strcat(webString, "<table border=\"1\" style=\"margin-top:10px;width:100%;\">\n");
	strcat(webString, "<tr align=\"center\" bgcolor=\"#03DDFC\">"
					  "<th colspan=\"3\"><b>UPLOAD FILE</b></th>"
					  "</tr>\n");

	strcat(webString, "<tr align=\"center\">"
					  "<td width=\"60\" align=\"right\"><b>File:</b></td>"
					  "<td align=\"left\"><input type=\"file\" name=\"data\" required></td>"
					  "<td width=\"120\"><button class=\"button\" type='submit' id='upload_sumbit'>UPLOAD</button></td>"
					  "</tr>\n");

	strcat(webString,
		"</table>\n"
		"</form><br/>\n");

	strcat(webString, "</body>\n</html>\n");

	AsyncWebServerResponse *response = beginHtmlResponse(request, webString, strlen(webString));
	response->addHeader("Sensor", "content");
	response->addHeader("Cache-Control", "no-cache");
	request->send(response);
}

void handle_download(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
#ifdef SDCARD
	// Download file from SD Card: /sddownload?FILE=name
	if (request->hasArg("sddownload"))
	{
		if (sdCardMounted)
		{
			String sdPath = "/" + request->arg("FILE");
			if (SD.exists(sdPath))
			{
				request->send(SD, sdPath, String(), true);
				return;
			}
		}
		request->send_P(404, PSTR("text/plain"), PSTR("SD File Not found"));
		return;
	}
#endif
	String dataType = "";
	String path = "";

	if (request->args() > 0)
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "FILE")
			{
				path = request->arg(i);
				break;
			}
		}
	}

	if (path.endsWith(".src"))
		path = path.substring(0, path.lastIndexOf("."));
	else if (path.endsWith(".htm"))
		dataType = "text/html";
	else if (path.endsWith(".csv"))
		dataType = "text/csv";
	else if (path.endsWith(".css"))
		dataType = "text/css";
	else if (path.endsWith(".xml"))
		dataType = "text/xml";
	else if (path.endsWith(".png"))
		dataType = "image/png";
	else if (path.endsWith(".gif"))
		dataType = "image/gif";
	else if (path.endsWith(".jpg"))
		dataType = "image/jpeg";
	else if (path.endsWith(".ico"))
		dataType = "image/x-icon";
	else if (path.endsWith(".svg"))
		dataType = "image/svg+xml";
	else if (path.endsWith(".ico"))
		dataType = "image/x-icon";
	else if (path.endsWith(".js"))
		dataType = "application/javascript";
	else if (path.endsWith(".pdf"))
		dataType = "application/pdf";
	else if (path.endsWith(".zip"))
		dataType = "application/zip";
	else if (path.endsWith(".cfg"))
		dataType = "text/html";
	else if (path.endsWith(".json"))
		dataType = "application/json";
	else if (path.endsWith(".gz"))
	{
		if (path.startsWith("/gz/htm"))
			dataType = "text/html";
		else if (path.startsWith("/gz/css"))
			dataType = "text/css";
		else if (path.startsWith("/gz/csv"))
			dataType = "text/csv";
		else if (path.startsWith("/gz/xml"))
			dataType = "text/xml";
		else if (path.startsWith("/gz/js"))
			dataType = "application/javascript";
		else if (path.startsWith("/gz/svg"))
			dataType = "image/svg+xml";
		else
			dataType = "application/x-gzip";
	}

	if (path != "" && dataType != "")
	{
		String file = "/" + path;
		request->send(LITTLEFS, file, dataType, true);
		// AsyncWebServerResponse *response = request->beginResponse(LITTLEFS, file, dataType, true);
		// response->addHeader("Content-Disposition","attachment");
		// request->send(response);
	}
	else
	{
		if (dataType != "")
			request->send_P(404, PSTR("text/plain"), PSTR("ContentType Not Support"));
		else
			request->send_P(404, PSTR("text/plain"), PSTR("File Not found"));
	}
}

void handle_delete(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	String html = "FAIL";
	String dataType = "text/plain";
	String path;
	if (request->args() > 0)
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "FILE")
			{
				path = request->arg(i);
#ifdef DEBUG
				Serial.println("Deleting file: " + path);
#endif
				if (LITTLEFS.remove("/" + path))
				{
					html = "File deleted";
#ifdef DEBUG
					Serial.println("File deleted");
#endif
				}
				else
				{
					html = "Delete failed";
#ifdef DEBUG
					Serial.println("Delete failed");
#endif
				}
				break;
			}
		}
	}
	request->send(200, "text/html", html); // send to someones browser when asked
}

void handle_format(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	String html = "FAIL";
	if (request->args() > 0)
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "commit")
			{
				if (request->arg(i) == "FORMAT")
				{
					LITTLEFS.format();
					html = "OK";
					break;
				}
			}
		}
	}

	request->send(200, "text/html", html); // send to someones browser when asked
}

void handle_radio(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	// bool noiseEn=false;
	bool radioEnable = false;
	bool ax25Enable = false;
	bool rxBoost = false;
	bool cadEnable = false;

#ifdef RF2
	bool radioEnable1 = false;
	bool ax25Enable1 = false;
	bool rxBoost1 = false;
	bool cadEnable1 = false;
#endif
	if (request->hasArg("commitRadio"))
	{
		auto radioLock = APRS_tryRadioConfig();
		if (!radioLock || ax25_stateTx)
		{
			request->send(200, "text/html", "FAIL_RF1");
			return;
		}
		for (uint8_t i = 0; i < request->args(); i++)
		{
			// Serial.print("SERVER ARGS ");
			// Serial.print(request->argName(i));
			// Serial.print("=");
			// Serial.println(request->arg(i));
			if (request->argName(i) == "radioEnable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						radioEnable = true;
					}
				}
			}

			if (request->argName(i) == "rxBoost")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						rxBoost = true;
					}
				}
			}

			if (request->argName(i) == "cad")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						cadEnable = true;
					}
				}
			}

			if (request->argName(i) == "ax25En")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						ax25Enable = true;
					}
				}
			}

			if (request->argName(i) == "rf_type")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf_type = request->arg(i).toInt();
					}
				}
			}

			if (request->argName(i) == "rf_mode")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf_mode = request->arg(i).toInt();
						if (config.rf_mode == RF_MODE_AIS)
						{
							sprintf(config.igate_host, "aprs.nakhonthai.net");
							config.aprs_port = 24580;
						}
					}
				}
			}

			if (request->argName(i) == "freq_offset")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_freq_offset = constrain(request->arg(i).toInt(), -RF_FREQ_OFFSET_MAX, RF_FREQ_OFFSET_MAX);
				}
			}

			if (request->argName(i) == "rf_pa")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_pa = constrain(request->arg(i).toInt(), 0, 30);
				}
			}

			if (request->argName(i) == "rf_max_power")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_max_power = constrain(request->arg(i).toInt(), 1, 60);
				}
			}

			if (request->argName(i) == "rf_lna_ext")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_lna_ext = constrain(request->arg(i).toInt(), 0, 30);
				}
			}

			if (request->argName(i) == "rf_power")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf_power = request->arg(i).toInt();
					}
				}
			}

			if (request->argName(i) == "rf_bw")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_bw = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "rf_br")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_br = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "freq")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_freq = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "rf_sync")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_sync = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_sf")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_sf = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rf_cr")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_cr = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_pream")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf_preamable = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rf_shaping")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf_shaping = request->arg(i).toInt();
					}
				}
			}

			if (request->argName(i) == "rf_encoding")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf_encoding = request->arg(i).toInt();
					}
				}
			}

			if (request->argName(i) == "tx_timeslot")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.tx_timeslot = request->arg(i).toInt();
					}
				}
			}
		}
		// config.noise=noiseEn;
		// config.agc=agcEn;
		// The PA output limit must always stay above the PA gain.
		if (config.rf_max_power <= config.rf_pa)
			config.rf_max_power = config.rf_pa + 1;
		config.rf_en = radioEnable;
		config.rf_ax25 = ax25Enable;
		config.rf_rx_boost = rxBoost;
		config.rf_cad = cadEnable;

		String html = "OK";
		const bool initialized = APRS_init(&config);
		radioLock.unlock();
		if (initialized)
		{
			html = "OK_RF1";
			saveConfiguration("/default.cfg", config);
		}
		else
		{
			html = "FAIL_RF1";
		}
		request->send(200, "text/html", html); // send to someones browser when asked
	}
#ifdef RF2
	else if (request->hasArg("commitRadio1"))
	{
		auto radioLock = APRS_tryRadioConfig();
		if (!radioLock || APRS_rf2TxBusy())
		{
			request->send(200, "text/html", "FAIL_RF2");
			return;
		}
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "radioEnable1")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						radioEnable1 = true;
					}
				}
			}

			if (request->argName(i) == "rxBoost1")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						rxBoost1 = true;
					}
				}
			}

			if (request->argName(i) == "rf1_lna_ext")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_lna_ext = constrain(request->arg(i).toInt(), 0, 30);
				}
			}

			if (request->argName(i) == "cad1")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						cadEnable1 = true;
					}
				}
			}

			if (request->argName(i) == "ax25En1")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						ax25Enable1 = true;
					}
				}
			}

			if (request->argName(i) == "rf1_type")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf1_type = request->arg(i).toInt();
					}
				}
			}

			if (request->argName(i) == "rf1_mode")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf1_mode = request->arg(i).toInt();
						if (config.rf1_mode == RF_MODE_AIS)
						{
							sprintf(config.igate_host, "aprs.nakhonthai.net");
							config.aprs_port = 24580;
						}
					}
				}
			}

			if (request->argName(i) == "freq1_offset")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_freq_offset = constrain(request->arg(i).toInt(), -RF_FREQ_OFFSET_MAX, RF_FREQ_OFFSET_MAX);
				}
			}

			if (request->argName(i) == "rf1_power")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf1_power = request->arg(i).toInt();
					}
				}
			}

			if (request->argName(i) == "rf1_pa")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_pa = constrain(request->arg(i).toInt(), 0, 30);
				}
			}

			if (request->argName(i) == "rf1_max_power")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_max_power = constrain(request->arg(i).toInt(), 1, 60);
				}
			}

			if (request->argName(i) == "rf1_bw")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_bw = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "rf1_br")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_br = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "freq1")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_freq = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "rf1_sync")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_sync = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_sf")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_sf = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rf1_cr")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_cr = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_pream")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.rf1_preamable = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rf1_shaping")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf1_shaping = request->arg(i).toInt();
					}
				}
			}

			if (request->argName(i) == "rf1_encoding")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.rf1_encoding = request->arg(i).toInt();
					}
				}
			}
		}
		// The PA output limit must always stay above the PA gain.
		if (config.rf1_max_power <= config.rf1_pa)
			config.rf1_max_power = config.rf1_pa + 1;
		config.rf1_en = radioEnable1;
		config.rf1_ax25 = ax25Enable1;
		config.rf1_rx_boost = rxBoost1;
		config.rf1_cad = cadEnable1;
		String html = "";
		const bool initialized = APRS_init2(&config);
		radioLock.unlock();
		if (initialized)
		{
			html = "OK_RF2";
			saveConfiguration("/default.cfg", config);
		}
		else
		{
			html = "FAIL_RF2";
		}
		request->send(200, "text/html", html); // send to someones browser when asked
	}
#endif
	else
	{
		String html = "<script type=\"text/javascript\">\n";
		html +=
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"if(e.currentTarget.id===\"formRadio\") document.getElementById(\"submitRadio\").disabled=true;\n";
#ifdef RF2
		html += "if(e.currentTarget.id===\"formRadio1\") document.getElementById(\"submitRadio1\").disabled=true;\n";
// html += "if(e.currentTarget.id===\"formTNC\") document.getElementById(\"submitTNC\").disabled=true;\n";
#endif
		html +=
		"$.ajax({\n"
		"url: '/radio',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"console.log(data);"
		"if(data === \"OK_RF1\") {alert(\"RF1 Initialized Successfully\");}else if(data === \"FAIL_RF1\"){alert(\"RF1 Initialized Failed\");}"
		"else if(data === \"OK_RF2\") {alert(\"RF2 Initialized Successfully\");}else if(data === \"FAIL_RF2\"){alert(\"RF2 Initialized Failed\");}else{alert(\"RF Initialized not response.\");}\n"
		"},\n"
		"error: function (data) {\n"
		"console.log(data);"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n";

		html +=
		"function loraVHF(){\n"
		"const rftype=Number(document.querySelector('#rf_type').value);"
		"if (rftype>5 && rftype<11) {\n"
		"document.getElementById(\"rf_bw\").value='10.40';\n"
		"document.getElementById(\"rf_sync\").value=18;\n"
		"document.getElementById(\"rf_sf\").value=8;\n"
		"document.getElementById(\"rf_cr\").value=5;\n"
		"document.getElementById(\"freq\").value=144.410;\n"
		"var x = document.getElementById(\"ax25En\");\n"
		"x.checked = true;\n"
		"} else {\n"
		"alert(\"For chip type SX127x model.\");\n"
		"}\n"
		"}\n";

		html +=
		"function loraUHF(){\n"
		"document.getElementById(\"rf_bw\").value='125.00';\n"
		"document.getElementById(\"rf_sync\").value=18;\n"
		"document.getElementById(\"rf_sf\").value=12;\n"
		"document.getElementById(\"rf_cr\").value=5;\n"
		"document.getElementById(\"freq\").value=433.775;\n"
		"var x = document.getElementById(\"ax25En\");\n"
		"x.checked = false;\n"
		"}\n";

		html +=
		"function loraUHFCB(){\n"
		"document.getElementById(\"rf_bw\").value='125.00';\n"
		"document.getElementById(\"rf_sync\").value=18;\n"
		"document.getElementById(\"rf_sf\").value=12;\n"
		"document.getElementById(\"rf_cr\").value=5;\n"
		"document.getElementById(\"freq\").value=923.000;\n"
		"var x = document.getElementById(\"ax25En\");\n"
		"x.checked = true;\n"
		"}\n";

		html +=
		"function rfMode(){\n"
		"const rfmode=Number(document.querySelector('#rf_mode').value);"
		"const rftype=Number(document.querySelector('#rf_type').value);";
		// html += "console.log(rftype);";
		html +=
		"if (rfmode===1) {\n"
		"document.getElementById(\"loraGrp\").disabled=false;\n"
		"document.getElementById(\"gfskGrp\").disabled=true;\n"
		"document.getElementById(\"rf_bw\").value='125.00';\n"
		"document.getElementById(\"rf_sync\").value=18;\n"
		"document.getElementById(\"rf_sf\").value=12;\n"
		"document.getElementById(\"rf_cr\").value=5;\n"
		"document.getElementById(\"freq\").value=433.775;\n"
		"document.getElementById(\"mode_desc\").innerHTML=\"Default frequency [VHF:144.410Mhz,UHF:433.775MHz]\";\n"
		"}else{"
		"document.getElementById(\"loraGrp\").disabled=true;\n"
		"document.getElementById(\"gfskGrp\").disabled=false;\n"
		"if (rftype>5 && rftype<11) {\n"
		"document.getElementById(\"rf_bw\").value=15.60;\n"
		"document.getElementById(\"rf_br\").value=9.6;\n"
		"document.getElementById(\"rf_shaping\").value=2;\n"
		"document.getElementById(\"rf_encoding\").value=0;\n"
		"} else {\n"
		"document.getElementById(\"rf_bw\").value=14.60;\n"
		"document.getElementById(\"rf_br\").value=9.7;\n"
		"document.getElementById(\"rf_shaping\").value=2;\n"
		"document.getElementById(\"rf_encoding\").value=0;\n"
		"}\n"
		"if (rfmode===3) {\n"
		"document.getElementById(\"freq\").value=161.975;\n"
		"document.getElementById(\"mode_desc\").innerHTML=\"Use frequency [87B]161.975Mhz,[88B]162.025MHz RX Only.\";\n"
		"}else{\n"
		"document.getElementById(\"freq\").value=433.275;\n"
		"if(rfmode===2) {document.getElementById(\"mode_desc\").innerHTML=\"Works with Yaesu radio VX8-DR/FTM350/FTM400 TX Delay 100mS.\";}\n"
		"if(rfmode===4) {document.getElementById(\"mode_desc\").innerHTML=\"D.I.Y (G)FSK\";}\n"
		"}\n}\n"
		"}\n";

#ifdef RF2

		html +=
		"function loraVHF1(){\n"
		"const rf1type=Number(document.querySelector('#rf1_type').value);"
		"if (rf1type>5 && rf1type<11) {\n"
		"document.getElementById(\"rf1_bw\").value='10.40';\n"
		"document.getElementById(\"rf1_sync\").value=18;\n"
		"document.getElementById(\"rf1_sf\").value=8;\n"
		"document.getElementById(\"rf1_cr\").value=5;\n"
		"document.getElementById(\"freq1\").value=144.410;\n"
		"var x = document.getElementById(\"ax25En1\");\n"
		"x.checked = true;\n"
		"} else {\n"
		"alert(\"For chip type SX127x model.\");\n"
		"}\n"
		"}\n";

		html +=
		"function loraUHF1(){\n"
		"document.getElementById(\"rf1_bw\").value='125.00';\n"
		"document.getElementById(\"rf1_sync\").value=18;\n"
		"document.getElementById(\"rf1_sf\").value=12;\n"
		"document.getElementById(\"rf1_cr\").value=5;\n"
		"document.getElementById(\"freq1\").value=433.775;\n"
		"var x = document.getElementById(\"ax25En1\");\n"
		"x.checked = false;\n"
		"}\n";

		html +=
		"function loraUHFCB1(){\n"
		"document.getElementById(\"rf1_bw\").value='125.00';\n"
		"document.getElementById(\"rf1_sync\").value=18;\n"
		"document.getElementById(\"rf1_sf\").value=12;\n"
		"document.getElementById(\"rf1_cr\").value=5;\n"
		"document.getElementById(\"freq1\").value=923.000;\n"
		"var x = document.getElementById(\"ax25En1\");\n"
		"x.checked = true;\n"
		"}\n";

		html +=
		"function rf1Mode(){\n"
		"const rf1mode=Number(document.querySelector('#rf1_mode').value);"
		"const rf1type=Number(document.querySelector('#rf1_type').value);";
		// html += "console.log(rftype);";
		html +=
		"if (rf1mode===1) {\n"
		"document.getElementById(\"loraGrp1\").disabled=false;\n"
		"document.getElementById(\"gfskGrp1\").disabled=true;\n"
		"document.getElementById(\"rf1_bw\").value='125.00';\n"
		"document.getElementById(\"rf1_sync\").value=18;\n"
		"document.getElementById(\"rf1_sf\").value=12;\n"
		"document.getElementById(\"rf1_cr\").value=5;\n"
		"document.getElementById(\"freq1\").value=433.775;\n"
		"document.getElementById(\"mode_desc1\").innerHTML=\"Default frequency [VHF:144.410Mhz,UHF:433.775MHz]\";\n"
		"}else{"
		"document.getElementById(\"loraGrp1\").disabled=true;\n"
		"document.getElementById(\"gfskGrp1\").disabled=false;\n"
		"if (rf1type>5 && rf1type<11) {\n"
		"document.getElementById(\"rf1_bw\").value=15.60;\n"
		"document.getElementById(\"rf1_br\").value=9.6;\n"
		"document.getElementById(\"rf1_shaping\").value=2;\n"
		"document.getElementById(\"rf1_encoding\").value=0;\n"
		"} else {\n"
		"document.getElementById(\"rf1_bw\").value=14.60;\n"
		"document.getElementById(\"rf1_br\").value=9.7;\n"
		"document.getElementById(\"rf1_shaping\").value=2;\n"
		"document.getElementById(\"rf1_encoding\").value=0;\n"
		"}\n"
		"if (rf1mode===3) {\n"
		"document.getElementById(\"freq1\").value=161.975;\n"
		"document.getElementById(\"mode_desc1\").innerHTML=\"Use frequency [87B]161.975Mhz,[88B]162.025MHz RX Only.\";\n"
		"}else{\n"
		"document.getElementById(\"freq1\").value=433.275;\n"
		"if(rf1mode===2) {document.getElementById(\"mode_desc1\").innerHTML=\"Works with Yaesu radio VX8-DR/FTM350/FTM400 TX Delay 100mS.\";}\n"
		"if(rf1mode===4) {document.getElementById(\"mode_desc1\").innerHTML=\"D.I.Y (G)FSK\";}\n"
		"}\n}\n"
		"}\n";
#endif

		html +=
		"</script>\n"
		"<form id='formRadio' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Radio Module</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Enable:</b></td>\n";
		String radioEnFlag = "";
		if (config.rf_en)
			radioEnFlag = "checked";
		html += "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"radioEnable\" value=\"OK\" " + radioEnFlag + "><span class=\"slider round\"></span></label></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Chip Type:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf_type\" id=\"rf_type\">\n";
		for (int i = 0; i < 14; i++)
		{
			if (config.rf_type == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(RF_TYPE[i]) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(RF_TYPE[i]) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Modem:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf_mode\" id=\"rf_mode\" onchange=\"rfMode()\">\n";
		for (int i = 0; i < 5; i++)
		{
			if (config.rf_mode == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(RF_MODE[i]) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(RF_MODE[i]) + "</option>\n";
		}
		html += "</select> ";
		if (config.rf_mode == RF_MODE_LoRa)
		{
			html += "<label id=\"mode_desc\"><i>Default frequency [VHF:144.410Mhz,UHF:433.775MHz]</i></label>\n";
		}
		else if (config.rf_mode == RF_MODE_G3RUH)
		{
			html += "<label id=\"mode_desc\"><i>Works with Yaesu radio VX8-DR/FTM350/FTM400 TX Delay 100mS.</i></label>\n";
		}
		else if (config.rf_mode == RF_MODE_GFSK)
		{
			html += "<label id=\"mode_desc\"><i>D.I.Y (G)FSK</i></label>\n";
		}
		else if (config.rf_mode == RF_MODE_AIS)
		{
			html += "<label id=\"mode_desc\"><i>Use frequency [87B]161.975Mhz,[88B]162.025MHz RX Only.</i></label>\n";
		}
		html += "</td>\n";
		float freqMin = 137;
		float freqMax = 1020;
		html +=
		"<tr>\n"
		"<td align=\"right\"><b>Frequency:</b></td>\n";
		html += "<td style=\"text-align: left;\"><input type=\"number\" id=\"freq\" name=\"freq\" min=\"" + String(freqMin, 3) + "\" max=\"" + String(freqMax, 3) + "\"\n";
		html += "step=\"0.001\" value=\"" + String(config.rf_freq, 3) + "\" /> MHz <i>[SX126x:150-960MHz],[SX1278:137-175Mhz,410-525Mhz]</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Offset Freq:</b></td>\n"
		"<td style=\"text-align: left;\"><input type=\"number\" id=\"freq_offset\" name=\"freq_offset\" min=\"-" + String(RF_FREQ_OFFSET_MAX) + "\" max=\"" + String(RF_FREQ_OFFSET_MAX) + "\"\n";
		html += "step=\"1\" value=\"" + String(config.rf_freq_offset) + "\" /> Hz   <i>[SX1276:137-175Mhz,410-525Mhz,862-1020Mhz]</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>PA:</b></td>\n";
		html += "<td style=\"text-align: left;\"><input type=\"number\" id=\"rf_pa\" name=\"rf_pa\" min=\"0\" max=\"" + String(config.rf_max_power - 1) + "\" step=\"1\" value=\"" + String(config.rf_pa) + "\" /> dBm <i>(RF power amplifier gain, must be below Max Power)</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Max Power:</b></td>\n";
		html += "<td style=\"text-align: left;\"><input type=\"number\" id=\"rf_max_power\" name=\"rf_max_power\" min=\"" + String(config.rf_pa + 1) + "\" max=\"60\" step=\"1\" value=\"" + String(config.rf_max_power) + "\" /> dBm <i>(maximum PA output, must be greater than PA)</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>TX Power:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf_power\" id=\"rf_power\">\n";
		int pwrMax = 23;
		if (config.rf_type == RF_SX1272 || config.rf_type == RF_SX1273 || config.rf_type == RF_SX1276 || config.rf_type == RF_SX1278 || config.rf_type == RF_SX1279)
			pwrMax = 21;

		for (int i = -9; i < pwrMax; i++)
		{
			if (config.rf_power == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(i) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(i) + "</option>\n";
		}
		html +=
		"</select>\n"
		" dBm";
		if (config.rf_pa != 0)
			html += " <i>*PA +" + String(config.rf_pa) + " dBm => " + txPowerString(config.rf_power, config.rf_pa, config.rf_max_power) + "</i>";
		else
			html += " <i>(" + txPowerText(config.rf_power, config.rf_pa, config.rf_max_power) + ")</i>";
		html += "</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>LNA:</b></td>\n";
		html += "<td style=\"text-align: left;\"><input type=\"number\" id=\"rf_lna_ext\" name=\"rf_lna_ext\" min=\"0\" max=\"30\" step=\"1\" value=\"" + String(config.rf_lna_ext) + "\" /> dBm <i>(external RX amplifier gain, removed from the reported RSSI)</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>RX Boost:</b></td>\n";
		String boostEnFlag = "";
		if (config.rf_rx_boost)
			boostEnFlag = "checked";
		html += "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"rxBoost\" value=\"OK\" " + boostEnFlag + "><span class=\"slider round\"></span></label> [Internal LNA 2dB] *<i>Support for SX126x only.</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>CAD:</b></td>\n";
		String cadEnFlag = "";
		if (config.rf_cad)
			cadEnFlag = "checked";
		html += "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"cad\" value=\"OK\" " + cadEnFlag + "><span class=\"slider round\"></span></label> *<i>Channel activity detection before TX (LoRa mode only).</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Preamble Length:</b></td>\n"
		"<td style=\"text-align: left;\"><input type=\"number\" id=\"rf_pream\" name=\"rf_pream\" min=\"0\" max=\"255\"\n";
		html += "step=\"1\" value=\"" + String(config.rf_preamable) + "\" /></td>\n";
		html += "</tr>\n";

		html +=
		"<tr>\n"
		"<td align=\"right\"><b>BW:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf_bw\" id=\"rf_bw\">\n";
		if (config.rf_mode == RF_MODE_LoRa)
		{
			for (int i = 0; i < sizeof(LORA_BW) / sizeof(float); i++)
			{
				if ((config.rf_bw > (LORA_BW[i] - 0.5)) && (config.rf_bw < (LORA_BW[i] + 0.5)))
					html += "<option value=\"" + String(LORA_BW[i], 2) + "\" selected>" + String(LORA_BW[i], 1) + "</option>\n";
				else
					html += "<option value=\"" + String(LORA_BW[i], 2) + "\" >" + String(LORA_BW[i], 1) + "</option>\n";
			}
		}
		else
		{
			if (config.rf_type == RF_SX1272 || config.rf_type == RF_SX1273 || config.rf_type == RF_SX1276 || config.rf_type == RF_SX1278 || config.rf_type == RF_SX1279)
			{
				for (int i = 0; i < sizeof(BW1) / sizeof(float); i++)
				{
					if ((config.rf_bw > (BW1[i] - 0.5)) && (config.rf_bw < (BW1[i] + 0.5)))
						html += "<option value=\"" + String(BW1[i], 1) + "\" selected>" + String(BW1[i], 1) + "</option>\n";
					else
						html += "<option value=\"" + String(BW1[i], 1) + "\" >" + String(BW1[i], 1) + "</option>\n";
				}
			}
			else
			{
				for (int i = 0; i < sizeof(BW2) / sizeof(float); i++)
				{
					if ((config.rf_bw > (BW2[i] - 0.5)) && (config.rf_bw < (BW2[i] + 0.5)))
						html += "<option value=\"" + String(BW2[i], 1) + "\" selected>" + String(BW2[i], 1) + "</option>\n";
					else
						html += "<option value=\"" + String(BW2[i], 1) + "\" >" + String(BW2[i], 1) + "</option>\n";
				}
			}
		}
		html +=
		"</select> KHz. <i>(GFSK: RX Band width)</i>\n"
		"</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>AX.25 Protocol:</b></td>\n";
		radioEnFlag = "";
		if (config.rf_ax25)
			radioEnFlag = "checked";
		html += "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"ax25En\" id=\"ax25En\" value=\"OK\" " + radioEnFlag + "><span class=\"slider round\"></span></label>  <i>*Not applicable to LoRa_APRS projects by richonguzman/CA2RXU. </i></td>\n";
		html += "</tr>\n";
		html +=
		"<tr>\n"
		"<td align=\"right\"><b>TX Time Slot:</b></td>\n"
		"<td style=\"text-align: left;\"><input type=\"number\" id=\"tx_timeslot\" name=\"tx_timeslot\" min=\"0\" max=\"60000\"\n";
		html += "step=\"100\" value=\"" + String(config.tx_timeslot) + "\" /> mS <i>*Delay between consecutive RF transmissions.</i></td>\n";
		html += "</tr>\n";

		// LoRa Group
		html +=
		"<tr>\n"
		"<td align=\"right\"><b>LoRa Modem:</b></td>\n"
		"<td style=\"text-align: left;\">\n";
		if (config.rf_mode == RF_MODE_LoRa)
			html += "<fieldset id=\"loraGrp\">\n";
		else
			html += "<fieldset id=\"loraGrp\" disabled>\n";
		html +=
		"<legend>LoRa Modem Configuration</legend>\n"
		"<table style=\"text-align: left;\">\n";

		html +=
		"<tr>\n"
		"<td align=\"right\"><b>Spread Factor:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf_sf\" id=\"rf_sf\">\n";
		for (int i = 5; i < 13; i++)
		{
			if (config.rf_sf == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(i) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(i) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"<tr>\n"
		"<td align=\"right\" width=\"20%\"><b>Sync Word:</b></td>\n"
		"<td style=\"text-align: left;\"><input type=\"number\" id=\"rf_sync\" name=\"rf_sync\" min=\"1\" max=\"255\"\n";
		html += "step=\"1\" value=\"" + String(config.rf_sync) + "\" /></td>\n";
		html +=
		"</tr>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Coding Rate:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf_cr\" id=\"rf_cr\">\n";
		for (int i = 5; i < 9; i++)
		{
			if (config.rf_cr == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(i) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(i) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"</tr>\n";

		html += "</table>*QuickCFG <button type=\"button\" onClick=\"loraVHF()\" style=\"background-color:green;color:white\">VHF</button>[<i>144.410Mhz,SF=8,BW=10.4Khz</i>] <button type=\"button\" onClick=\"loraUHF()\" style=\"background-color:gray;color:white\">UHF</button>[<i>433.775Mhz,SF=12,BW=125Khz</i>] <button type=\"button\" onClick=\"loraUHFCB()\" style=\"background-color:red;color:white\">AS923</button>[<i>923.0Mhz,SF=12,BW=125Khz</i>]<br /></fieldset></tr>";

		// GFSK Group
		html +=
		"<tr>\n"
		"<td align=\"right\"><b>GFSK Modem:</b></td>\n"
		"<td style=\"text-align: left;\">\n";
		if (config.rf_mode != RF_MODE_LoRa)
			html += "<fieldset id=\"gfskGrp\">\n";
		else
			html += "<fieldset id=\"gfskGrp\" disabled>\n";
		html +=
		"<legend>GFSK Modem Configuration</legend>\n"
		"<table style=\"text-align: left;\">\n";

		html +=
		"<tr>\n"
		"<td align=\"right\" width=\"20%\"><b>Baud Rate:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf_br\" id=\"rf_br\">\n";

		if (config.rf_type == RF_SX1272 || config.rf_type == RF_SX1273 || config.rf_type == RF_SX1276 || config.rf_type == RF_SX1278 || config.rf_type == RF_SX1279)
		{
			for (int i = 0; i < sizeof(BR1) / sizeof(float); i++)
			{
				if ((config.rf_br > (BR1[i] - 0.5)) && (config.rf_br < (BR1[i] + 0.5)))
					html += "<option value=\"" + String(BR1[i], 1) + "\" selected>" + String(BR1[i], 1) + "</option>\n";
				else
					html += "<option value=\"" + String(BR1[i], 1) + "\" >" + String(BR1[i], 1) + "</option>\n";
			}
		}
		else
		{
			for (int i = 0; i < sizeof(BR2) / sizeof(float); i++)
			{
				if ((config.rf_br > (BR2[i] - 0.5)) && (config.rf_br < (BR2[i] + 0.5)))
					html += "<option value=\"" + String(BR2[i], 1) + "\" selected>" + String(BR2[i], 1) + "</option>\n";
				else
					html += "<option value=\"" + String(BR2[i], 1) + "\" >" + String(BR2[i], 1) + "</option>\n";
			}
		}
		html +=
		"</select> Kbps.\n"
		"</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Shaping:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf_shaping\" id=\"rf_shaping\">\n";
		for (int i = 0; i < 5; i++)
		{
			if (config.rf_shaping == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(SHAPING[i]) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(SHAPING[i]) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Encoding:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf_encoding\" id=\"rf_encoding\">\n";
		for (int i = 0; i < 3; i++)
		{
			if (config.rf_encoding == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(ENCODING[i]) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(ENCODING[i]) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"</tr>\n";

		html += "</table></fieldset></tr>";

		// html += "</table>\n<br />\n";
		html +=
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitRadio'  name=\"commitRadio\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitRadio\"/>\n"
		"</td></tr></table><br />\n"
		"</form></br />";

// Radio Module Configuration 2
#ifdef RF2
		html +=
		"<form id='formRadio1' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Radio Module 2</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Enable:</b></td>\n";
		String radio1EnFlag = "";
		if (config.rf1_en)
			radio1EnFlag = "checked";
		html += "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"radioEnable1\" value=\"OK\" " + radio1EnFlag + "><span class=\"slider round\"></span></label></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Chip Type:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf1_type\" id=\"rf1_type\">\n";
		for (int i = 0; i < 14; i++)
		{
			if (config.rf1_type == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(RF_TYPE[i]) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(RF_TYPE[i]) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Modem Mode:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf1_mode\" id=\"rf1_mode\" onchange=\"rf1Mode()\">\n";
		for (int i = 0; i < 5; i++)
		{
			if (config.rf1_mode == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(RF_MODE[i]) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(RF_MODE[i]) + "</option>\n";
		}
		html += "</select> ";
		if (config.rf1_mode == RF_MODE_LoRa)
		{
			html += "<label id=\"mode_desc1\"><i>Default frequency [VHF:144.410Mhz,UHF:433.775MHz]</i></label>\n";
		}
		else if (config.rf1_mode == RF_MODE_G3RUH)
		{
			html += "<label id=\"mode_desc1\"><i>Works with Yaesu radio VX8-DR/FTM350/FTM400 TX Delay 100mS.</i></label>\n";
		}
		else if (config.rf1_mode == RF_MODE_GFSK)
		{
			html += "<label id=\"mode_desc1\"><i>D.I.Y (G)FSK</i></label>\n";
		}
		else if (config.rf1_mode == RF_MODE_AIS)
		{
			html += "<label id=\"mode_desc1\"><i>Use frequency [87B]161.975Mhz,[88B]162.025MHz RX Only.</i></label>\n";
		}
		html += "</td>\n";
		float freq1Min = 137;
		float freq1Max = 1020;
		html +=
		"<tr>\n"
		"<td align=\"right\"><b>Frequency:</b></td>\n";
		html += "<td style=\"text-align: left;\"><input type=\"number\" id=\"freq1\" name=\"freq1\" min=\"" + String(freq1Min, 3) + "\" max=\"" + String(freq1Max, 3) + "\"\n";
		html += "step=\"0.001\" value=\"" + String(config.rf1_freq, 3) + "\" /> MHz <i>[SX126x:150-960MHz],[SX1278:137-175Mhz,410-525Mhz]</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Offset Freq:</b></td>\n"
		"<td style=\"text-align: left;\"><input type=\"number\" id=\"freq1_offset\" name=\"freq1_offset\" min=\"-" + String(RF_FREQ_OFFSET_MAX) + "\" max=\"" + String(RF_FREQ_OFFSET_MAX) + "\"\n";
		html += "step=\"1\" value=\"" + String(config.rf1_freq_offset) + "\" /> Hz   <i>[SX1276:137-175Mhz,410-525Mhz,862-1020Mhz]</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>PA:</b></td>\n";
		html += "<td style=\"text-align: left;\"><input type=\"number\" id=\"rf1_pa\" name=\"rf1_pa\" min=\"0\" max=\"" + String(config.rf1_max_power - 1) + "\" step=\"1\" value=\"" + String(config.rf1_pa) + "\" /> dBm <i>(RF power amplifier gain, must be below Max Power)</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Max Power:</b></td>\n";
		html += "<td style=\"text-align: left;\"><input type=\"number\" id=\"rf1_max_power\" name=\"rf1_max_power\" min=\"" + String(config.rf1_pa + 1) + "\" max=\"60\" step=\"1\" value=\"" + String(config.rf1_max_power) + "\" /> dBm <i>(maximum PA output, must be greater than PA)</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>TX Power:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf1_power\" id=\"rf1_power\">\n";
		int pwr1Max = 23;
		if (config.rf1_type == RF_SX1272 || config.rf1_type == RF_SX1273 || config.rf1_type == RF_SX1276 || config.rf1_type == RF_SX1278 || config.rf1_type == RF_SX1279)
			pwrMax = 21;

		for (int i = -9; i < pwr1Max; i++)
		{
			if (config.rf1_power == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(i) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(i) + "</option>\n";
		}
		html +=
		"</select>\n"
		" dBm";
		if (config.rf1_pa != 0)
			html += " <i>*PA +" + String(config.rf1_pa) + " dBm => " + txPowerString(config.rf1_power, config.rf1_pa, config.rf1_max_power) + "</i>";
		else
			html += " <i>(" + txPowerText(config.rf1_power, config.rf1_pa, config.rf1_max_power) + ")</i>";
		html += "</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>LNA:</b></td>\n";
		html += "<td style=\"text-align: left;\"><input type=\"number\" id=\"rf1_lna_ext\" name=\"rf1_lna_ext\" min=\"0\" max=\"30\" step=\"1\" value=\"" + String(config.rf1_lna_ext) + "\" /> dBm <i>(external RX amplifier gain, removed from the reported RSSI)</i></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>RX Boost:</b></td>\n";
		String boostEnFlag1 = "";
		if (config.rf1_rx_boost)
			boostEnFlag1 = "checked";
		html += "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"rxBoost1\" value=\"OK\" " + boostEnFlag1 + "><span class=\"slider round\"></span></label></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>CAD:</b></td>\n";
		String cadEnFlag1 = "";
		if (config.rf1_cad)
			cadEnFlag1 = "checked";
		html += "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"cad1\" value=\"OK\" " + cadEnFlag1 + "><span class=\"slider round\"></span></label></td>\n";
		html +=
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Preamble Length:</b></td>\n"
		"<td style=\"text-align: left;\"><input type=\"number\" id=\"rf1_pream\" name=\"rf1_pream\" min=\"0\" max=\"255\"\n";
		html += "step=\"1\" value=\"" + String(config.rf1_preamable) + "\" /></td>\n";
		html += "</tr>\n";

		html +=
		"<tr>\n"
		"<td align=\"right\"><b>Band Width:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf1_bw\" id=\"rf1_bw\">\n";
		if (config.rf1_mode == RF_MODE_LoRa)
		{
			for (int i = 0; i < sizeof(LORA_BW) / sizeof(float); i++)
			{
				if ((config.rf1_bw > (LORA_BW[i] - 0.5)) && (config.rf1_bw < (LORA_BW[i] + 0.5)))
					html += "<option value=\"" + String(LORA_BW[i], 2) + "\" selected>" + String(LORA_BW[i], 1) + "</option>\n";
				else
					html += "<option value=\"" + String(LORA_BW[i], 2) + "\" >" + String(LORA_BW[i], 1) + "</option>\n";
			}
		}
		else
		{
			if (config.rf1_type == RF_SX1272 || config.rf1_type == RF_SX1273 || config.rf1_type == RF_SX1276 || config.rf1_type == RF_SX1278 || config.rf1_type == RF_SX1279)
			{
				for (int i = 0; i < sizeof(BW1) / sizeof(float); i++)
				{
					if ((config.rf1_bw > (BW1[i] - 0.5)) && (config.rf1_bw < (BW1[i] + 0.5)))
						html += "<option value=\"" + String(BW1[i], 1) + "\" selected>" + String(BW1[i], 1) + "</option>\n";
					else
						html += "<option value=\"" + String(BW1[i], 1) + "\" >" + String(BW1[i], 1) + "</option>\n";
				}
			}
			else
			{
				for (int i = 0; i < sizeof(BW2) / sizeof(float); i++)
				{
					if ((config.rf1_bw > (BW2[i] - 0.5)) && (config.rf1_bw < (BW2[i] + 0.5)))
						html += "<option value=\"" + String(BW2[i], 1) + "\" selected>" + String(BW2[i], 1) + "</option>\n";
					else
						html += "<option value=\"" + String(BW2[i], 1) + "\" >" + String(BW2[i], 1) + "</option>\n";
				}
			}
		}
		html +=
		"</select> KHz. <i>(GFSK: RX Band width)</i>\n"
		"</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>AX.25 Protocol:</b></td>\n";
		radioEnFlag = "";
		if (config.rf1_ax25)
			radioEnFlag = "checked";
		html += "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"ax25En1\" id=\"ax25En1\" value=\"OK\" " + radioEnFlag + "><span class=\"slider round\"></span></label></td>\n";
		html += "</tr>\n";

		// LoRa Group
		html +=
		"<tr>\n"
		"<td align=\"right\"><b>LoRa Modem:</b></td>\n"
		"<td style=\"text-align: left;\">\n";
		if (config.rf1_mode == RF_MODE_LoRa)
			html += "<fieldset id=\"loraGrp1\">\n";
		else
			html += "<fieldset id=\"loraGrp1\" disabled>\n";
		html +=
		"<legend>LoRa Modem Configuration</legend>\n"
		"<table style=\"text-align: left;\">\n";

		html +=
		"<tr>\n"
		"<td align=\"right\"><b>Spread Factor:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf1_sf\" id=\"rf1_sf\">\n";
		for (int i = 5; i < 13; i++)
		{
			if (config.rf1_sf == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(i) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(i) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"<tr>\n"
		"<td align=\"right\" width=\"20%\"><b>Sync Word:</b></td>\n"
		"<td style=\"text-align: left;\"><input type=\"number\" id=\"rf1_sync\" name=\"rf1_sync\" min=\"1\" max=\"255\"\n";
		html += "step=\"1\" value=\"" + String(config.rf1_sync) + "\" /></td>\n";
		html +=
		"</tr>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Coding Rate:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf1_cr\" id=\"rf1_cr\">\n";
		for (int i = 5; i < 9; i++)
		{
			if (config.rf1_cr == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(i) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(i) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"</tr>\n";
		
		html += "</table>*QuickCFG <button type=\"button\" onClick=\"loraVHF1()\" style=\"background-color:green;color:white\">VHF</button>[<i>144.410Mhz,SF=8,BW=10.4Khz</i>] <button type=\"button\" onClick=\"loraUHF1()\" style=\"background-color:gray;color:white\">UHF</button>[<i>433.775Mhz,SF=12,BW=125Khz</i>] <button type=\"button\" onClick=\"loraUHFCB1()\" style=\"background-color:red;color:white\">AS923</button>[<i>923.0Mhz,SF=12,BW=125Khz</i>]<br /></fieldset></tr>";

		// GFSK Group
		html +=
		"<tr>\n"
		"<td align=\"right\"><b>GFSK Modem:</b></td>\n"
		"<td style=\"text-align: left;\">\n";
		if (config.rf1_mode != RF_MODE_LoRa)
			html += "<fieldset id=\"gfskGrp1\">\n";
		else
			html += "<fieldset id=\"gfskGrp1\" disabled>\n";
		html +=
		"<legend>GFSK Modem Configuration</legend>\n"
		"<table style=\"text-align: left;\">\n";

		html +=
		"<tr>\n"
		"<td align=\"right\" width=\"20%\"><b>Baud Rate:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf1_br\" id=\"rf1_br\">\n";

		if (config.rf1_type == RF_SX1272 || config.rf1_type == RF_SX1273 || config.rf1_type == RF_SX1276 || config.rf1_type == RF_SX1278 || config.rf1_type == RF_SX1279)
		{
			for (int i = 0; i < sizeof(BR1) / sizeof(float); i++)
			{
				if ((config.rf1_br > (BR1[i] - 0.5)) && (config.rf1_br < (BR1[i] + 0.5)))
					html += "<option value=\"" + String(BR1[i], 1) + "\" selected>" + String(BR1[i], 1) + "</option>\n";
				else
					html += "<option value=\"" + String(BR1[i], 1) + "\" >" + String(BR1[i], 1) + "</option>\n";
			}
		}
		else
		{
			for (int i = 0; i < sizeof(BR2) / sizeof(float); i++)
			{
				if ((config.rf1_br > (BR2[i] - 0.5)) && (config.rf1_br < (BR2[i] + 0.5)))
					html += "<option value=\"" + String(BR2[i], 1) + "\" selected>" + String(BR2[i], 1) + "</option>\n";
				else
					html += "<option value=\"" + String(BR2[i], 1) + "\" >" + String(BR2[i], 1) + "</option>\n";
			}
		}
		html +=
		"</select> Kbps.\n"
		"</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Shaping:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf1_shaping\" id=\"rf1_shaping\">\n";
		for (int i = 0; i < 5; i++)
		{
			if (config.rf1_shaping == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(SHAPING[i]) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(SHAPING[i]) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Encoding:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"rf1_encoding\" id=\"rf1_encoding\">\n";
		for (int i = 0; i < 3; i++)
		{
			if (config.rf1_encoding == i)
				html += "<option value=\"" + String(i) + "\" selected>" + String(ENCODING[i]) + "</option>\n";
			else
				html += "<option value=\"" + String(i) + "\" >" + String(ENCODING[i]) + "</option>\n";
		}
		html +=
		"</select>\n"
		"</td>\n"
		"</tr>\n";

		html += "</table></fieldset></tr>";

		// html += "</table>\n";
		html +=
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitRadio1'  name=\"commitRadio1\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitRadio1\"/>\n"
		"</td></tr></table><br />\n"
		"</form>";
#endif

		// html += "<div class=\"form-group\">\n";
		// html += "<label class=\"col-sm-4 col-xs-12 control-label\"></label>\n";
		// html += "<div class=\"col-sm-2 col-xs-4\"><button type='submit' id='submitRadio' name=\"commitRadio\"> Apply Change </button></div>\n";
		// html += "</div><br />\n";
		// html += "<input type=\"hidden\" name=\"commitRadio\"/>\n";
		// html += "</form>";
		request->send(200, "text/html", html); // send to someones browser when asked
	}
}

#ifndef NO_WIREGUARD
void handle_vpn(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	if (request->hasArg("commitVPN"))
	{
		bool vpnEn = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			// Serial.print("SERVER ARGS ");
			// Serial.print(request->argName(i));
			// Serial.print("=");
			// Serial.println(request->arg(i));

			if (request->argName(i) == "vpnEnable")
			{
				if (request->arg(i) != "")
				{
					// if (isValidNumber(request->arg(i)))
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						vpnEn = true;
				}
			}

			// if (request->argName(i) == "taretime") {
			//	if (request->arg(i) != "")
			//	{
			//		//if (isValidNumber(request->arg(i)))
			//		if (strcmp(request->arg(i).c_str(), "OK") == 0)
			//			taretime = true;
			//	}
			// }
			if (request->argName(i) == "wg_port")
			{
				if (request->arg(i) != "")
				{
					config.wg_port = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "wg_public_key")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.wg_public_key, request->arg(i).c_str(), sizeof(config.wg_public_key));
					config.wg_public_key[44] = 0;
				}
			}

			if (request->argName(i) == "wg_private_key")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.wg_private_key, request->arg(i).c_str(), sizeof(config.wg_private_key));
					config.wg_private_key[44] = 0;
				}
			}

			if (request->argName(i) == "wg_peer_address")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.wg_peer_address, request->arg(i).c_str(), sizeof(config.wg_peer_address));
				}
			}

			if (request->argName(i) == "wg_local_address")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.wg_local_address, request->arg(i).c_str(), sizeof(config.wg_local_address));
				}
			}

			if (request->argName(i) == "wg_netmask_address")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.wg_netmask_address, request->arg(i).c_str(), sizeof(config.wg_netmask_address));
				}
			}

			if (request->argName(i) == "wg_gw_address")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.wg_gw_address, request->arg(i).c_str(), sizeof(config.wg_gw_address));
				}
			}
		}

		config.vpn = vpnEn;
		saveConfig(request);
	}
	else
	{
		// Using dynamic memory allocation instead of String
		char *html = allocateStringMemory(8192); // Initial buffer size, adjust as needed
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return; // Memory allocation failed
		}

		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"if(e.currentTarget.id===\"formVPN\") document.getElementById(\"submitVPN\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/vpn',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n");

		// Get MAC address and remove colons
		String ESP32_ID = WiFi.macAddress();
		ESP32_ID.replace(":", "");
		char temp_buffer[512];
		snprintf(temp_buffer, sizeof(temp_buffer), "function loadVPNConfig() {\nconst url = \"http://hs1.hs5tqa.ampr.org:81/wg/create\";\nconst espID = {'name': '%s'};\n", ESP32_ID.c_str());
		strcat(html, temp_buffer);
		strcat(html,
		"fetch(url,{\n"
		"method: 'POST',\n"
		"body: JSON.stringify(espID),\n"
		"headers: { 'Content-Type': 'application/json', 'Access-Control-Allow-Headers': 'Content-Type', 'Access-Control-Allow-Origin': '*','Access-Control-Allow-Methods': 'POST,GET,OPTIONS'}\n"
		"})\n"
		".then(response => response.json())\n"
		".then(data => {\n"
		"console.log(\"VPN Data:\", data);\n"
		"document.getElementById(\"wg_enable\").checked = true;\n"
		"document.getElementById(\"wg_peer_address\").value = data.Enpoint.split(\":\")[0];\n"
		"document.getElementById(\"wg_port\").value = data.Enpoint.split(\":\")[1];\n"
		"document.getElementById(\"wg_local_address\").value = data.Address;\n"
		"document.getElementById(\"wg_netmask_address\").value = \"255.255.255.0\";\n"
		"document.getElementById(\"wg_gw_address\").value = data.Gateway;\n"
		"document.getElementById(\"wg_public_key\").value = data.PublicKey;\n"
		"document.getElementById(\"wg_private_key\").value = data.PrivateKey;\n"
		"})\n"
		".catch(err => console.error(\"VPN API Error:\", err));\n}\n"
		"</script>\n");
		// ===== JavaScript AJAX =====
		// strcat(html, "<script>\n");
		// strcat(html, "function loadVPNConfig() {\n");
		// strcat(html, "  $.ajax({\n");
		// strcat(html, "    url: '/api/vpnreq',\n");
		// strcat(html, "    method: 'GET',\n");
		// strcat(html, "    dataType: 'json',\n");
		// strcat(html, "    success: function(data) {\n");
		// strcat(html, "       console.log(data);\n");
		// strcat(html, "       let ep = data.Enpoint.split(':');\n");
		// strcat(html, "       $('#wg_peer_address').val(ep[0]);\n");
		// strcat(html, "       $('#wg_port').val(ep[1]);\n");
		// strcat(html, "       $('#wg_local_address').val(data.Address);\n");
		// strcat(html, "       $('#wg_public_key').val(data.PublicKey);\n");
		// strcat(html, "       $('#wg_private_key').val(data.PrivateKey);\n");
		// strcat(html, "    },\n");
		// strcat(html, "    error: function(e) {\n");
		// strcat(html, "       alert('เนเธซเธฅเธ”เธเนเธญเธกเธนเธฅ VPN เนเธกเนเธชเธณเน€เธฃเนเธ');\n");
		// strcat(html, "       console.log(e);\n");
		// strcat(html, "    }\n");
		// strcat(html, "  });\n");
		// strcat(html, "}\n");
		// strcat(html, "</script>");

		// strcat(html, "<h2>System Setting</h2>\n");
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromVPN\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Wireguard Configuration</b></span></th>\n"
		"<tr>");

		// Handle sync flag
		if (config.vpn)
		{
			strcat(html,
		"<td align=\"right\"><b>Enable</b></td>\n"
		"<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" id=\"wg_enable\" name=\"vpnEnable\" value=\"OK\" checked><span class=\"slider round\"></span></label></td>\n");
		}
		else
		{
			strcat(html,
		"<td align=\"right\"><b>Enable</b></td>\n"
		"<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" id=\"wg_enable\" name=\"vpnEnable\" value=\"OK\" ><span class=\"slider round\"></span></label></td>\n");
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Server Address</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input  size=\"20\" maxlength=\"32\" id=\"wg_peer_address\" name=\"wg_peer_address\" type=\"text\" value=\"%s\" /></td>\n", config.wg_peer_address);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Server Port</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input id=\"wg_port\" size=\"5\" name=\"wg_port\" type=\"number\" value=\"%d\" /></td>\n", config.wg_port);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Local Address</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input id=\"wg_local_address\" name=\"wg_local_address\" type=\"text\" value=\"%s\" /></td>\n", config.wg_local_address);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Netmask</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input id=\"wg_netmask_address\" name=\"wg_netmask_address\" type=\"text\" value=\"%s\" /></td>\n", config.wg_netmask_address);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Gateway</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input id=\"wg_gw_address\" name=\"wg_gw_address\" type=\"text\" value=\"%s\" /></td>\n", config.wg_gw_address);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Public Server Key</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input size=\"50\" maxlength=\"44\" id=\"wg_public_key\" name=\"wg_public_key\" type=\"text\" value=\"%s\" /></td>\n", config.wg_public_key);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Private Client Key</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input size=\"50\" maxlength=\"44\" id=\"wg_private_key\" name=\"wg_private_key\" type=\"text\" value=\"%s\" /></td>\n", config.wg_private_key);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitVPN'  name=\"commitVPN\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitVPN\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br /><br />");

		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromGetVPN\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Helper: Free VPN Wireguard for Web Service</b></span></th>\n"
		"<tr><td align=\"left\">1. Click New Register button to get VPN config from web service.</td></tr>\n"
		"<tr><td align=\"left\">2. The VPN config will fill in the form automatically.</td></tr>\n"
		"<tr><td align=\"left\">3. Click Apply Change and reboot again.</td></tr>\n"
		"<tr><td align=\"left\">4. Enjoy your free VPN service!</td></tr>\n");

		// Check if local address starts with "10.44."
		String wg_local_addr = String(config.wg_local_address);
		if (wg_local_addr.startsWith("10.44."))
		{
			int lastoct = wg_local_addr.substring(wg_local_addr.lastIndexOf('.') + 1).toInt();
			// String url="http://"+String(config.wg_peer_address)+":"+String(8000+lastoct);
			// strcat(html, "<tr><td>Your External Host IP: <a href=\"");
			// snprintf(temp_buffer, sizeof(temp_buffer), "%s\">%s</a></td></tr>\n", url.c_str(), url.c_str());
			// strcat(html, temp_buffer);
			int thirdoct = wg_local_addr.substring(wg_local_addr.indexOf('.', wg_local_addr.indexOf('.') + 1) + 1, wg_local_addr.lastIndexOf('.')).toInt();
			String url_base = "http://hs" + String(thirdoct) + ".hs5tqa.ampr.org:" + String((thirdoct * 10000) + 8000 + lastoct);
			snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td>Your External by AMPR URL: <a href=\"%s\" target=\"_blank\">%s</a></td></tr>\n", url_base.c_str(), url_base.c_str());
			strcat(html, temp_buffer);
			url_base = "http://vpn.nakhonthai.net:" + String((thirdoct * 10000) + 8000 + lastoct);
			snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td>Fast Direct URL: <a href=\"%s\" target=\"_blank\">%s</a></td></tr>\n", url_base.c_str(), url_base.c_str());
			strcat(html, temp_buffer);
		}
		strcat(html,
		"<tr><td><button type=\"button\" onclick=\"loadVPNConfig()\">New Register</button></td></tr>\n"
		"</table><br />\n"
		"</form>");

		// request->send(200, "text/html", html); // send to someones browser when asked
		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("VPN", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}
#endif // !NO_WIREGUARD

#ifdef MQTT
void handle_mqtt(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	if (request->hasArg("commitMQTT"))
	{
		bool mqttEn = false;
		config.mqtt_topic_flag = 0;
		config.mqtt_subscribe_flag = 0;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "enable")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						mqttEn = true;
				}
			}

			if (request->argName(i) == "host")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.mqtt_host, request->arg(i).c_str(), sizeof(config.mqtt_host));
				}
			}
			if (request->argName(i) == "port")
			{
				if (request->arg(i) != "")
				{
					config.mqtt_port = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "user")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.mqtt_user, request->arg(i).c_str(), sizeof(config.mqtt_user));
				}
			}
			if (request->argName(i) == "pass")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.mqtt_pass, request->arg(i).c_str(), sizeof(config.mqtt_pass));
				}
			}
			if (request->argName(i) == "topic")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.mqtt_topic, request->arg(i).c_str(), sizeof(config.mqtt_topic));
				}
			}
			if (request->argName(i) == "subscribe")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.mqtt_subscribe, request->arg(i).c_str(), sizeof(config.mqtt_subscribe));
				}
			}

			if (request->argName(i) == "TopicTNC")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.mqtt_topic_flag |= MQTT_TOPIC_TNC;
				}
			}
			if (request->argName(i) == "TopicSts")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.mqtt_topic_flag |= MQTT_TOPIC_STATUS;
				}
			}
			if (request->argName(i) == "TopicTlm")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.mqtt_topic_flag |= MQTT_TOPIC_TELEMETRY;
				}
			}
			if (request->argName(i) == "TopicWX")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.mqtt_topic_flag |= MQTT_TOPIC_WX;
				}
			}
			if (request->argName(i) == "TopicSensor")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.mqtt_topic_flag |= MQTT_TOPIC_SENSOR;
				}
			}

			if (request->argName(i) == "subCMD")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.mqtt_topic_flag |= MQTT_SUBSCRIBE_CMD;
				}
			}
			if (request->argName(i) == "subTNC")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.mqtt_topic_flag |= MQTT_SUBSCRIBE_TNC;
				}
			}
			if (request->argName(i) == "subMsg")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.mqtt_topic_flag |= MQTT_SUBSCRIBE_MESSAGE;
				}
			}
		}

		config.en_mqtt = mqttEn;
		clientMQTT.disconnect();
		// Using dynamic memory allocation instead of String
		char *html = allocateStringMemory(256); // Buffer for response message
		if (html)
		{
			if (saveConfiguration("/default.cfg", config))
			{
				strcpy(html, "Setup completed successfully");
				request->send(200, "text/html", html); // send to someones browser when asked
			}
			else
			{
				strcpy(html, "Save config failed.");
				request->send(501, "text/html", html); // Not Implemented
			}
			free(html); // Free the allocated memory
		}
	}
	else
	{
		// Using dynamic memory allocation instead of String
		char *html = allocateStringMemory(8192); // Initial buffer size, adjust as needed
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return; // Memory allocation failed
		}

		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"if(e.currentTarget.id===\"formVPN\") document.getElementById(\"submitMQTT\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/mqtt',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"</script>\n");

		// strcat(html, "<h2>System Setting</h2>\n");
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromMQTT\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>MQTT Configuration</b></span></th>\n"
		"<tr>");

		// Handle sync flag
		if (config.en_mqtt)
		{
			strcat(html,
		"<td align=\"right\"><b>Enable</b></td>\n"
		"<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"enable\" value=\"OK\" checked><span class=\"slider round\"></span></label></td>\n");
		}
		else
		{
			strcat(html,
		"<td align=\"right\"><b>Enable</b></td>\n"
		"<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"enable\" value=\"OK\" ><span class=\"slider round\"></span></label></td>\n");
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Server Address:</b></td>\n");
		char temp_buffer[512];
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input  size=\"30\" maxlength=\"32\" name=\"host\" type=\"text\" value=\"%s\" /></td>\n", config.mqtt_host);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Server Port:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input size=\"5\"  maxlength=\"5\"  name=\"port\" type=\"number\" value=\"%d\" /></td>\n", config.mqtt_port);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>User:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input maxlength=\"32\" name=\"user\" type=\"text\" value=\"%s\" /></td>\n", config.mqtt_user);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Password:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input size=\"40\" maxlength=\"63\" name=\"pass\" type=\"password\" value=\"%s\" /></td>\n", config.mqtt_pass);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Topic:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input size=\"50\" maxlength=\"32\" id=\"topic\" name=\"topic\" type=\"text\" value=\"%s\" /></td>\n", config.mqtt_topic);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Topic Flag:</b></td>\n");

		strcat(html,
		"<td align=\"center\">\n"
		"<fieldset id=\"TopicGrp\">\n"
		"<legend>Topic Flags Send out MQTT</legend>\n<table style=\"text-align:unset;border-width:0px;background:unset\">"
		"<tr style=\"background:unset;\">");

		// Handle topic flags
		if (config.mqtt_topic_flag & MQTT_TOPIC_TNC)
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicTNC\" type=\"checkbox\" value=\"OK\" checked/>TNC</td>\n");
		}
		else
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicTNC\" type=\"checkbox\" value=\"OK\" />TNC</td>\n");
		}

		if (config.mqtt_topic_flag & MQTT_TOPIC_STATUS)
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicSts\" type=\"checkbox\" value=\"OK\" checked/>Status</td>\n");
		}
		else
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicSts\" type=\"checkbox\" value=\"OK\" />Status</td>\n");
		}

		if (config.mqtt_topic_flag & MQTT_TOPIC_TELEMETRY)
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicTlm\" type=\"checkbox\" value=\"OK\" checked/>Telemetry</td>\n");
		}
		else
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicTlm\" type=\"checkbox\" value=\"OK\" />Telemetry</td>\n");
		}

		if (config.mqtt_topic_flag & MQTT_TOPIC_WX)
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicWX\" type=\"checkbox\" value=\"OK\" checked/>Weather</td>\n");
		}
		else
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicWX\" type=\"checkbox\" value=\"OK\" />Weather</td>\n");
		}

		if (config.mqtt_topic_flag & MQTT_TOPIC_SENSOR)
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicSensor\" type=\"checkbox\" value=\"OK\" checked/>Sensor</td>\n");
		}
		else
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"TopicSensor\" type=\"checkbox\" value=\"OK\" />Sensor</td>\n");
		}

		strcat(html,
		"<td style=\"border:unset;\"></td>"
		"</tr></table></fieldset>\n"
		"</td></tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Subscription:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input size=\"50\" maxlength=\"32\" name=\"subscribe\" type=\"text\" value=\"%s\" /></td>\n", config.mqtt_subscribe);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Subscription Flag:</b></td>\n");

		strcat(html,
		"<td align=\"center\">\n"
		"<fieldset id=\"SubGrp\">\n"
		"<legend>Subscription Flags Receive</legend>\n<table style=\"text-align:unset;border-width:0px;background:unset\">"
		"<tr style=\"background:unset;\">");

		// Handle subscription flags
		if (config.mqtt_subscribe_flag & MQTT_SUBSCRIBE_CMD)
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"subCMD\" type=\"checkbox\" value=\"OK\" checked/>AT-Command</td>\n");
		}
		else
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"subCMD\" type=\"checkbox\" value=\"OK\" />AT-Command</td>\n");
		}

		if (config.mqtt_subscribe_flag & MQTT_SUBSCRIBE_TNC)
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"subTNC\" type=\"checkbox\" value=\"OK\" checked/>TNC</td>\n");
		}
		else
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"subTNC\" type=\"checkbox\" value=\"OK\" />TNC</td>\n");
		}

		if (config.mqtt_subscribe_flag & MQTT_SUBSCRIBE_MESSAGE)
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"subMsg\" type=\"checkbox\" value=\"OK\" checked/>Message</td>\n");
		}
		else
		{
			strcat(html, "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"subMsg\" type=\"checkbox\" value=\"OK\" />Message</td>\n");
		}

		strcat(html,
		"<td style=\"border:unset;\"></td>"
		"</tr></table></fieldset>\n"
		"</td></tr>\n");

		strcat(html,
		"</table><br />\n"
		"<td><input class=\"button\" id=\"submitMQTT\" name=\"commitMQTT\" type=\"submit\" value=\"Save Config\" maxlength=\"80\"/></td>\n"
		"<input type=\"hidden\" name=\"commitMQTT\"/>\n"
		"</form>\n");

		// request->send(200, "text/html", html); // send to someones browser when asked
		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("MQTT", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}
#endif

void handle_msg(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	if (request->hasArg("commitChat"))
	{
		// Using char arrays instead of String
		char toCall[10];
		char msg[256];
		memset(toCall, 0, sizeof(toCall));
		memset(msg, 0, sizeof(msg));

		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "toCall")
			{
				if (request->arg(i) != "")
				{
					strncpy(toCall, request->arg(i).c_str(), sizeof(toCall) - 1);
				}
			}
			if (request->argName(i) == "msg")
			{
				if (request->arg(i) != "")
				{
					strncpy(msg, request->arg(i).c_str(), sizeof(msg) - 1);
				}
			}
		}
		log_d("Chat to %s | msg %s", toCall, msg);
		sendAPRSMessage(String(toCall), String(msg), config.msg_encrypt);
		// Using dynamic memory allocation instead of String
		char *html = allocateStringMemory(64); // Small buffer for "Send completed"
		if (html)
		{
			strcpy(html, "Send completed");
			request->send(200, "text/html", html); // send to someones browser when asked
			free(html);							   // Free the allocated memory
		}
	}
	else if (request->hasArg("commitMSG"))
	{
		bool msgEn = false;
		bool msgRf = false;
		bool msgInet = false;
#ifdef RF2
		bool msgRf2 = false;
#endif
		bool msgEncrypt = false;

		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "enable")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						msgEn = true;
				}
			}
			if (request->argName(i) == "msgRf")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						msgRf = true;
				}
			}
			if (request->argName(i) == "msgInet")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						msgInet = true;
				}
			}
#ifdef RF2
			if (request->argName(i) == "msgRf2")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						msgRf2 = true;
				}
			}
#endif
			if (request->argName(i) == "encrypt")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						msgEncrypt = true;
				}
			}

			if (request->argName(i) == "mycall")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.msg_mycall, request->arg(i).c_str(), sizeof(config.msg_mycall));
					config.msg_mycall[9] = 0;
				}
			}

			if (request->argName(i) == "key")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.msg_key, request->arg(i).c_str(), sizeof(config.msg_key));
					config.msg_key[32] = 0;
				}
			}

			if (request->argName(i) == "retry")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.msg_retry = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "path")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.msg_path = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "timeout")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.msg_interval = request->arg(i).toInt();
				}
			}
		}

		config.msg_enable = msgEn;
		config.msg_rf = msgRf;
		config.msg_inet = msgInet;
#ifdef RF2
		config.msg_rf2 = msgRf2;
#endif
		config.msg_encrypt = msgEncrypt;

		// Using dynamic memory allocation instead of String
		char *html = allocateStringMemory(256); // Buffer for response message
		if (html)
		{
			if (saveConfiguration("/default.cfg", config))
			{
				strcpy(html, "Setup completed successfully");
				request->send(200, "text/html", html); // send to someones browser when asked
			}
			else
			{
				strcpy(html, "Save config failed.");
				request->send(501, "text/html", html); // Not Implemented
			}
			free(html); // Free the allocated memory
		}
	}
	else
	{
		// Using dynamic memory allocation instead of String
		char *html = allocateStringMemory(8192); // Initial buffer size, adjust as needed
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return; // Memory allocation failed
		}

		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"if(e.currentTarget.id===\"formMSG\") document.getElementById(\"submitMSG\").disabled=true;\n");
		// strcat(html, "if(e.currentTarget.id===\"formChat\") document.getElementById(\"submitI2C0\").disabled=true;\n");
		strcat(html,
		"$.ajax({\n"
		"url: '/msg',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"if(e.currentTarget.id===\"formMSG\") alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"if(e.currentTarget.id===\"formMSG\") alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n");

		// strcat(html, "if (!!window.EventSource) {";
		// strcat(html, "var source = new EventSource('/eventMsg');");

		// strcat(html, "source.addEventListener('open', function(e) {";
		// strcat(html, "console.log(\"Events MSG Connected\");";
		// strcat(html, "}, false);";
		// strcat(html, "source.addEventListener('error', function(e) {";
		// strcat(html, "if (e.target.readyState != EventSource.OPEN) {";
		// strcat(html, "console.log(\"Events MSG Disconnected\");";
		// strcat(html, "}\n}, false);";
		// strcat(html, "source.addEventListener('chatMsg', function(e) {";
		// // strcat(html, "console.log(\"lastHeard\", e.data);";
		// strcat(html, "var lh=document.getElementById(\"chatMsg\");";
		// strcat(html, "if(lh != null) {lh.innerHTML = e.data;}";
		// strcat(html, "}, false);\n}";
		strcat(html, "</script>\n");

		// strcat(html, "<h2>System Setting</h2>\n");
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"formMSG\" method=\"post\">\n"
		"<table width=\"90%\">\n"
		"<th colspan=\"2\"><span><b>Message Configuration</b></span></th>\n"
		"<tr>");

		// Handle sync flag
		if (config.msg_enable)
		{
			strcat(html,
		"<td align=\"right\"><b>Enable</b></td>\n"
		"<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"enable\" value=\"OK\" checked><span class=\"slider round\"></span></label></td>\n");
		}
		else
		{
			strcat(html,
		"<td align=\"right\"><b>Enable</b></td>\n"
		"<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"enable\" value=\"OK\" ><span class=\"slider round\"></span></label></td>\n");
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>My Callsign:</b></td>\n");
		char temp_buffer[512];
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input  size=\"20\" maxlength=\"9\" name=\"mycall\" type=\"text\" value=\"%s\" /> *<i>Callsign with SSID (Ex. HS5TQA-12)</i></td>\n", config.msg_mycall);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		// Handle RF, RF2 and Internet flags
		{
			const char *msgRfFlag = config.msg_rf ? "checked" : "";
			const char *msgInetFlag = config.msg_inet ? "checked" : "";
		#ifdef RF2
			const char *msgRf2Flag = config.msg_rf2 ? "checked" : "";
			snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td style=\"text-align: right;\"><b>TX Channel:</b></td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"msgRf\" value=\"OK\" %s/>RF1 <input type=\"checkbox\" name=\"msgRf2\" value=\"OK\" %s/>RF2 <input type=\"checkbox\" name=\"msgInet\" value=\"OK\" %s/>Internet </td></tr>\n", msgRfFlag, msgRf2Flag, msgInetFlag);
		#else
			snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td style=\"text-align: right;\"><b>TX Channel:</b></td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"msgRf\" value=\"OK\" %s/>RF <input type=\"checkbox\" name=\"msgInet\" value=\"OK\" %s/>Internet </td></tr>\n", msgRfFlag, msgInetFlag);
		#endif
			strcat(html, temp_buffer);
		}

		strcat(html, "<tr>");
		if (config.msg_encrypt)
		{
			strcat(html,
		"<td align=\"right\"><b>Encryption</b></td>\n"
		"<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"encrypt\" value=\"OK\" checked><span class=\"slider round\"></span></label></td>\n");
		}
		else
		{
			strcat(html,
		"<td align=\"right\"><b>Encryption</b></td>\n"
		"<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"encrypt\" value=\"OK\" ><span class=\"slider round\"></span></label></td>\n");
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>AES Key:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input  size=\"40\" maxlength=\"33\" name=\"key\" type=\"text\" value=\"%s\" /> *<i>ASCII HEX 16Byte</i></td>\n", config.msg_key);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Send Retry:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input  min=\"0\" max=\"99\"   name=\"retry\" type=\"number\" value=\"%d\" /></td>\n", config.msg_retry);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Send Timeout:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input  min=\"1\" max=\"9999\"   name=\"timeout\" type=\"number\" value=\"%d\" /> Sec.</td>\n", config.msg_interval);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>PATH:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"path\" id=\"path\">\n");
		for (uint8_t pthIdx = 0; pthIdx < PATH_LEN; pthIdx++)
		{
			snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" ", pthIdx);
			strcat(html, temp_buffer);
			if (config.msg_path == pthIdx)
			{
				strcat(html, "selected>");
			}
			else
			{
				strcat(html, ">");
			}
			snprintf(temp_buffer, sizeof(temp_buffer), "%s</option>\n", PATH_NAME[pthIdx]);
			strcat(html, temp_buffer);
		}
		strcat(html, "</select></td>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitMSG'  name=\"commitMSG\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitMSG\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br /><br />");

		strcat(html,
		"<table width=\"90%\">\n"
		"<th style=\"background-color: #070ac2;\">CHAT MESSAGE</th>\n");

		strcat(html,
		"<tr><td>\n"
		"<table id=\"chatMsg\">\n");
		strcat(html, event_chatMessage(true).c_str());
		strcat(html, "</table>\n");

		strcat(html, "</td></tr><tr><td colspan=\"5\">");

		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"formChat\" method=\"post\">\n"
		"<table>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"left\"><b>TO:</b><input size=\"10\" name=\"toCall\" id=\"toCall\" type=\"text\" value=\"\" oninput=\"this.value=this.value.toUpperCase();\" /> <b>MSG:</b><input size=\"80\" name=\"msg\" id=\"msg\" type=\"text\" value=\"\" /></td>\n"
		"<td align=\"right\">\n"
		"<input class=\"button\" id=\"submitChat\" name=\"commitChat\" type=\"submit\" value=\"Send\"/>\n"
		"<input type=\"hidden\" name=\"commitChat\"/>\n"
		"</td></tr></table>\n"
		"</form><br />\n");

		strcat(html, "</td></tr></table>");

		// request->send(200, "text/html", html); // send to someones browser when asked
		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("MSG", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}

void handle_mod(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	if (request->hasArg("commitGNSS"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			// Serial.print("SERVER ARGS ");
			// Serial.print(request->argName(i));
			// Serial.print("=");
			// Serial.println(request->arg(i));

			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					// if (isValidNumber(request->arg(i)))
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "atc")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.gnss_at_command, request->arg(i).c_str(), sizeof(config.gnss_at_command));
				}
				else
				{
					memset(config.gnss_at_command, 0, sizeof(config.gnss_at_command));
				}
			}

			if (request->argName(i) == "Host")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.gnss_tcp_host, request->arg(i).c_str(), sizeof(config.gnss_tcp_host));
				}
			}

			if (request->argName(i) == "Port")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.gnss_tcp_port = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "channel")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.gnss_channel = request->arg(i).toInt();
				}
			}
		}

		config.gnss_enable = En;
		if (En)
			gnssStartTask(); // works without a reboot when the task is not running yet
		saveConfig(request);
	}
	else if (request->hasArg("commitUART0"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "baudrate")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.uart0_baudrate = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rx")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.uart0_rx_gpio = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "tx")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.uart0_tx_gpio = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rts")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.uart0_rts_gpio = request->arg(i).toInt();
				}
			}
		}

		config.uart0_enable = En;
		String html;
		if (saveConfiguration("/default.cfg", config))
		{
			html = "Setup completed successfully";
			request->send(200, "text/html", html); // send to someones browser when asked
		}
		else
		{
			html = "Save config failed.";
			request->send(501, "text/html", html); // Not Implemented
		}
	}
	else if (request->hasArg("commitUART1"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{

			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "baudrate")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.uart1_baudrate = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rx")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.uart1_rx_gpio = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "tx")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.uart1_tx_gpio = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rts")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.uart1_rts_gpio = request->arg(i).toInt();
				}
			}
		}

		config.uart1_enable = En;
		String html;
		if (saveConfiguration("/default.cfg", config))
		{
			html = "Setup completed successfully";
			request->send(200, "text/html", html); // send to someones browser when asked
		}
		else
		{
			html = "Save config failed.";
			request->send(501, "text/html", html); // Not Implemented
		}
	}
	else if (request->hasArg("commitMODBUS"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{

			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					// if (isValidNumber(request->arg(i)))
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "channel")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.modbus_channel = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "address")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.modbus_address = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "de")
			{
				if (request->arg(i) != "")
				{
					config.modbus_de_gpio = request->arg(i).toInt();
				}
			}
		}

		config.modbus_enable = En;
		String html;
		if (saveConfiguration("/default.cfg", config))
		{
			html = "Setup completed successfully";
			request->send(200, "text/html", html); // send to someones browser when asked
		}
		else
		{
			html = "Save config failed.";
			request->send(501, "text/html", html); // Not Implemented
		}
	}
	else if (request->hasArg("commitTNC"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{

			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					// if (isValidNumber(request->arg(i)))
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "channel")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.ext_tnc_channel = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "mode")
			{
				if (isValidNumber(request->arg(i)))
				{
					config.ext_tnc_mode = request->arg(i).toInt();
				}
			}
		}

		config.ext_tnc_enable = En;
		String html;
		if (saveConfiguration("/default.cfg", config))
		{
			html = "Setup completed successfully";
			request->send(200, "text/html", html); // send to someones browser when asked
		}
		else
		{
			html = "Save config failed.";
			request->send(501, "text/html", html); // Not Implemented
		}
	}
	else if (request->hasArg("commitONEWIRE"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{

			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					// if (isValidNumber(request->arg(i)))
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "data")
			{
				if (request->arg(i) != "")
				{
					config.onewire_gpio = request->arg(i).toInt();
				}
			}
		}

		config.onewire_enable = En;
		String html;
		if (saveConfiguration("/default.cfg", config))
		{
			html = "Setup completed successfully";
			request->send(200, "text/html", html); // send to someones browser when asked
		}
		else
		{
			html = "Save config failed.";
			request->send(501, "text/html", html); // Not Implemented
		}
	}
	else if (request->hasArg("commitRF"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{

			if (request->argName(i) == "rx_active")
			{
				if (request->arg(i) != "")
				{
					config.rf_rx_active = (bool)request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "tx_active")
			{
				if (request->arg(i) != "")
				{
					config.rf_tx_active = (bool)request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rst_active")
			{
				if (request->arg(i) != "")
				{
					config.rf_reset_active = (bool)request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "nss_active")
			{
				if (request->arg(i) != "")
				{
					config.rf_nss_active = (bool)request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rf_rx_gpio")
			{
				if (request->arg(i) != "")
				{
					config.rf_rx_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_tx_gpio")
			{
				if (request->arg(i) != "")
				{
					config.rf_tx_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_dio1")
			{
				if (request->arg(i) != "")
				{
					config.rf_dio1_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_reset")
			{
				if (request->arg(i) != "")
				{
					config.rf_reset_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_dio0")
			{
				if (request->arg(i) != "")
				{
					config.rf_dio0_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_nss")
			{
				if (request->arg(i) != "")
				{
					config.rf_nss_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_sclk")
			{
				if (request->arg(i) != "")
				{
					config.rf_sclk_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_miso")
			{
				if (request->arg(i) != "")
				{
					config.rf_miso_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf_mosi")
			{
				if (request->arg(i) != "")
				{
					config.rf_mosi_gpio = request->arg(i).toInt();
				}
			}
		}
		String html;
		if (saveConfiguration("/default.cfg", config))
		{
			html = "Setup completed successfully";
			request->send(200, "text/html", html); // send to someones browser when asked
		}
		else
		{
			html = "Save config failed.";
			request->send(501, "text/html", html); // Not Implemented
		}
	}
#ifdef RF2
	else if (request->hasArg("commitRF2"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "rx1_active")
			{
				if (request->arg(i) != "")
				{
					config.rf1_rx_active = (bool)request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "tx1_active")
			{
				if (request->arg(i) != "")
				{
					config.rf1_tx_active = (bool)request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rst1_active")
			{
				if (request->arg(i) != "")
				{
					config.rf1_reset_active = (bool)request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "nss1_active")
			{
				if (request->arg(i) != "")
				{
					config.rf1_nss_active = (bool)request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rf1_rx_gpio")
			{
				if (request->arg(i) != "")
				{
					config.rf1_rx_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_tx_gpio")
			{
				if (request->arg(i) != "")
				{
					config.rf1_tx_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_dio1")
			{
				if (request->arg(i) != "")
				{
					config.rf1_dio1_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_reset")
			{
				if (request->arg(i) != "")
				{
					config.rf1_reset_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_dio0")
			{
				if (request->arg(i) != "")
				{
					config.rf1_dio0_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_nss")
			{
				if (request->arg(i) != "")
				{
					config.rf1_nss_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_sclk")
			{
				if (request->arg(i) != "")
				{
					config.rf1_sclk_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_miso")
			{
				if (request->arg(i) != "")
				{
					config.rf1_miso_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rf1_mosi")
			{
				if (request->arg(i) != "")
				{
					config.rf1_mosi_gpio = request->arg(i).toInt();
				}
			}
		}
		String html;
		if (saveConfiguration("/default.cfg", config))
		{
			html = "Setup completed successfully";
			request->send(200, "text/html", html); // send to someones browser when asked
		}
		else
		{
			html = "Save config failed.";
			request->send(501, "text/html", html); // Not Implemented
		}
	}
#endif
	else if (request->hasArg("commitI2C0"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			// Serial.print("SERVER ARGS ");
			// Serial.print(request->argName(i));
			// Serial.print("=");
			// Serial.println(request->arg(i));

			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "sda")
			{
				if (request->arg(i) != "")
				{
					config.i2c_sda_pin = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "sck")
			{
				if (request->arg(i) != "")
				{
					config.i2c_sck_pin = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "freq")
			{
				if (request->arg(i) != "")
				{
					config.i2c_freq = request->arg(i).toInt();
				}
			}
		}

		config.i2c_enable = En;
		saveConfig(request);
	}
#if SOC_I2C_NUM > 1
	else if (request->hasArg("commitI2C1"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{

			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "sda")
			{
				if (request->arg(i) != "")
				{
					config.i2c1_sda_pin = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "sck")
			{
				if (request->arg(i) != "")
				{
					config.i2c1_sck_pin = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "freq")
			{
				if (request->arg(i) != "")
				{
					config.i2c1_freq = request->arg(i).toInt();
				}
			}
		}

		config.i2c1_enable = En;
		saveConfig(request);
	}
#endif
	else if (request->hasArg("commitCOUNTER0"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{

			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "gpio")
			{
				if (request->arg(i) != "")
				{
					config.counter0_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "active")
			{
				if (request->arg(i) != "")
				{
					config.counter0_active = (bool)request->arg(i).toInt();
				}
			}
		}

		config.counter0_enable = En;
		saveConfig(request);
	}
	else if (request->hasArg("commitCOUNTER1"))
	{
		bool En = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{

			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}

			if (request->argName(i) == "gpio")
			{
				if (request->arg(i) != "")
				{
					config.counter1_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "active")
			{
				if (request->arg(i) != "")
				{
					config.counter1_active = (bool)request->arg(i).toInt();
				}
			}
		}

		config.counter0_enable = En;
		saveConfig(request);
	}
	else if (request->hasArg("commitCMD"))
	{
		bool mqtt = false;
		bool msg = false;
		bool bluetooth = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "mqtt")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						mqtt = true;
					}
				}
			}

			if (request->argName(i) == "msg")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						msg = true;
					}
				}
			}

			if (request->argName(i) == "bluetooth")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						bluetooth = true;
					}
				}
			}

			if (request->argName(i) == "uart")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.at_cmd_uart = request->arg(i).toInt();
				}
			}
		}
		config.at_cmd_mqtt = mqtt;
		config.at_cmd_msg = msg;
		config.at_cmd_bluetooth = bluetooth;
		saveConfig(request);
	}
#ifdef PPPOS
	else if (request->hasArg("commitPPPoS"))
	{
		bool pppEn = false;
		bool pppGnss = false;
		bool pppNapt = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "pppEn")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						pppEn = true;
					}
				}
			}

			if (request->argName(i) == "pppGnss")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						pppGnss = true;
					}
				}
			}

			if (request->argName(i) == "pppNapt")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						pppNapt = true;
					}
				}
			}

			if (request->argName(i) == "pppAPN")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.ppp_apn, request->arg(i).c_str(), sizeof(config.ppp_apn));
				}
			}

			if (request->argName(i) == "pppPin")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.ppp_pin, request->arg(i).c_str(), sizeof(config.ppp_pin));
				}
			}

			if (request->argName(i) == "rstDly")
			{
				if (request->arg(i) != "")
				{
					config.ppp_rst_delay = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "baudrate")
			{
				if (request->arg(i) != "")
				{
					config.ppp_serial_baudrate = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "port")
			{
				if (request->arg(i) != "")
				{
					config.ppp_serial = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "rx")
			{
				if (request->arg(i) != "")
				{
					config.ppp_rx_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "tx")
			{
				if (request->arg(i) != "")
				{
					config.ppp_tx_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rst")
			{
				if (request->arg(i) != "")
				{
					config.ppp_rst_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "rst_active")
			{
				if (request->arg(i) != "")
				{
					config.ppp_rst_active = (bool)request->arg(i).toInt();
				}
			}

			// if (request->argName(i) == "pppSerial")
			// {
			// 	if (request->arg(i) != "")
			// 	{
			// 		if (isValidNumber(request->arg(i)))
			// 			config.ppp_serial = request->arg(i).toInt();
			// 	}
			// }
		}
		config.ppp_enable = pppEn;
		config.ppp_gnss = pppGnss;
		config.ppp_napt = pppNapt;
		if (config.ppp_enable)
		{
			if (config.ppp_serial == 0)
			{
				config.uart0_enable = false;
			}
			else if (config.ppp_serial == 1)
			{
				config.uart1_enable = false;
			}
			else if (config.ppp_serial == 2)
			{
				config.uart2_enable = false;
			}
		}
		saveConfig(request);
	}
#endif
	else
	{
		// Allocate memory for the HTML string
		char temp_buffer[300];
		char *html = allocateStringMemory(40960); // Start with 8KB, adjust as needed
		if (html == NULL)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return;
		}

		// Initialize the HTML string with the JavaScript code
		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"if(e.currentTarget.id===\"formUART0\") document.getElementById(\"submitURAT0\").disabled=true;\n"
		"if(e.currentTarget.id===\"formUART1\") document.getElementById(\"submitURAT1\").disabled=true;\n"
		"if(e.currentTarget.id===\"formUART1\") document.getElementById(\"submitURAT1\").disabled=true;\n"
		"if(e.currentTarget.id===\"formGNSS\") document.getElementById(\"submitGNSS\").disabled=true;\n"
		"if(e.currentTarget.id===\"formMODBUS\") document.getElementById(\"submitMODBUS\").disabled=true;\n"
		"if(e.currentTarget.id===\"formTNC\") document.getElementById(\"submitTNC\").disabled=true;\n");
		// strcat(html, "if(e.currentTarget.id===\"formONEWIRE\") document.getElementById(\"submitONEWIRE\").disabled=true;\n");
		strcat(html,
		"if(e.currentTarget.id===\"formRF\") document.getElementById(\"submitRF\").disabled=true;\n"
		"if(e.currentTarget.id===\"formRF2\") document.getElementById(\"submitRF2\").disabled=true;\n"
		"if(e.currentTarget.id===\"formI2C0\") document.getElementById(\"submitI2C0\").disabled=true;\n"
		"if(e.currentTarget.id===\"formI2C1\") document.getElementById(\"submitI2C1\").disabled=true;\n"
		"if(e.currentTarget.id===\"formCOUNT0\") document.getElementById(\"submitCOUNT0\").disabled=true;\n"
		"if(e.currentTarget.id===\"formCOUNT1\") document.getElementById(\"submitCOUNT1\").disabled=true;\n");
#ifdef PPPOS
		strcat(html, "if(e.currentTarget.id===\"formPPPoS\") document.getElementById(\"submitPPPoS\").disabled=true;\n");
#endif
		strcat(html,
		"$.ajax({\n"
		"url: '/mod',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\\nRequire hardware RESET!\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"</script>\n");

		strcat(html, "<table style=\"text-align:unset;border-width:0px;background:unset\"><tr style=\"background:unset;vertical-align:top\"><td width=\"32%\" style=\"border:unset;\">\n");
		// strcat(html, "<h2>System Setting</h2>\n");
		/**************UART0(USB) Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromUART0\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>UART0 Modify</b></span></th>\n"
		"<tr>\n");

		char enFlage[20] = "";
		if (config.uart0_enable)
			strcpy(enFlage, "checked");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		{
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" ") + strlen(enFlage) + strlen("\"><span class=\"slider round\"></span></label></td>\n") + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", enFlage);
			strcat(html, temp_html);
			free(temp_html);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RX GPIO:</b></td>\n");
		{
			char *gpio_max_str = StringToCharPtr(String(GPIO_NUM_MAX));
			char *rx_gpio_str = StringToCharPtr(String(config.uart0_rx_gpio));
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><input min=\"-1\" max=\"\" name=\"rx\" type=\"number\" value=\"\" /></td>\n") + strlen(gpio_max_str) + strlen(rx_gpio_str) + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><input min=\"-1\" max=\"%s\" name=\"rx\" type=\"number\" value=\"%s\" /></td>\n", gpio_max_str, rx_gpio_str);
			strcat(html, temp_html);
			free(temp_html);
			free(gpio_max_str);
			free(rx_gpio_str);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>TX GPIO:</b></td>\n");
		{
			char *gpio_max_str = StringToCharPtr(String(GPIO_NUM_MAX));
			char *tx_gpio_str = StringToCharPtr(String(config.uart0_tx_gpio));
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><input min=\"-1\" max=\"\" name=\"tx\" type=\"number\" value=\"\" /></td>\n") + strlen(gpio_max_str) + strlen(tx_gpio_str) + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><input min=\"-1\" max=\"%s\" name=\"tx\" type=\"number\" value=\"%s\" /></td>\n", gpio_max_str, tx_gpio_str);
			strcat(html, temp_html);
			free(temp_html);
			free(gpio_max_str);
			free(tx_gpio_str);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RTS/DE GPIO:</b></td>\n");
		{
			char *gpio_max_str = StringToCharPtr(String(GPIO_NUM_MAX));
			char *rts_gpio_str = StringToCharPtr(String(config.uart0_rts_gpio));
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><input min=\"-1\" max=\"\"  name=\"rts\" type=\"number\" value=\"\" /></td>\n") + strlen(gpio_max_str) + strlen(rts_gpio_str) + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><input min=\"-1\" max=\"%s\"  name=\"rts\" type=\"number\" value=\"%s\" /></td>\n", gpio_max_str, rts_gpio_str);
			strcat(html, temp_html);
			free(temp_html);
			free(gpio_max_str);
			free(rts_gpio_str);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Baudrate:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"baudrate\" id=\"baudrate\">\n");
		for (int i = 0; i < 13; i++)
		{
			char *baudrate_str = StringToCharPtr(String(baudrate[i]));
			if (config.uart0_baudrate == baudrate[i])
			{
				char *temp_html = allocateStringMemory(strlen("<option value=\"\" selected>  </option>\n") + 2 * strlen(baudrate_str) + 1);
				sprintf(temp_html, "<option value=\"%s\" selected>%s </option>\n", baudrate_str, baudrate_str);
				strcat(html, temp_html);
				free(temp_html);
			}
			else
			{
				char *temp_html = allocateStringMemory(strlen("<option value=\"\" >  </option>\n") + 2 * strlen(baudrate_str) + 1);
				sprintf(temp_html, "<option value=\"%s\" >%s </option>\n", baudrate_str, baudrate_str);
				strcat(html, temp_html);
				free(temp_html);
			}
			free(baudrate_str);
		}
		strcat(html,
		"</select> bps\n"
		"</td>\n"
		"</tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitUART0\" name=\"commitUART0\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitUART0\"/>\n"
		"</td></tr></table>\n");

		strcat(html,
		"</form><br />\n"
		"</td><td width=\"32%\" style=\"border:unset;\">");

		/**************UART1 Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromUART1\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>UART1 Modify</b></span></th>\n"
		"<tr>");

		if (config.uart1_enable)
			strcpy(enFlage, "checked");
		else
			strcpy(enFlage, "");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		{
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" ") + strlen(enFlage) + strlen("\"><span class=\"slider round\"></span></label></td>\n") + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", enFlage);
			strcat(html, temp_html);
			free(temp_html);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RX GPIO:</b></td>\n");
		{
			char *gpio_max_str = StringToCharPtr(String(GPIO_NUM_MAX));
			char *rx_gpio_str = StringToCharPtr(String(config.uart1_rx_gpio));
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><input min=\"-1\" max=\"\" name=\"rx\" type=\"number\" value=\"\" /></td>\n") + strlen(gpio_max_str) + strlen(rx_gpio_str) + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><input min=\"-1\" max=\"%s\" name=\"rx\" type=\"number\" value=\"%s\" /></td>\n", gpio_max_str, rx_gpio_str);
			strcat(html, temp_html);
			free(temp_html);
			free(gpio_max_str);
			free(rx_gpio_str);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>TX GPIO:</b></td>\n");
		{
			char *gpio_max_str = StringToCharPtr(String(GPIO_NUM_MAX));
			char *tx_gpio_str = StringToCharPtr(String(config.uart1_tx_gpio));
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><input min=\"-1\" max=\"\" name=\"tx\" type=\"number\" value=\"\" /></td>\n") + strlen(gpio_max_str) + strlen(tx_gpio_str) + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><input min=\"-1\" max=\"%s\" name=\"tx\" type=\"number\" value=\"%s\" /></td>\n", gpio_max_str, tx_gpio_str);
			strcat(html, temp_html);
			free(temp_html);
			free(gpio_max_str);
			free(tx_gpio_str);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RTS/DE GPIO:</b></td>\n");
		{
			char *gpio_max_str = StringToCharPtr(String(GPIO_NUM_MAX));
			char *rts_gpio_str = StringToCharPtr(String(config.uart1_rts_gpio));
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><input min=\"-1\" max=\"\"  name=\"rts\" type=\"number\" value=\"\" /></td>\n") + strlen(gpio_max_str) + strlen(rts_gpio_str) + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><input min=\"-1\" max=\"%s\"  name=\"rts\" type=\"number\" value=\"%s\" /></td>\n", gpio_max_str, rts_gpio_str);
			strcat(html, temp_html);
			free(temp_html);
			free(gpio_max_str);
			free(rts_gpio_str);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Baudrate:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"baudrate\" id=\"baudrate\">\n");
		for (int i = 0; i < 13; i++)
		{
			char *baudrate_str = StringToCharPtr(String(baudrate[i]));
			if (config.uart1_baudrate == baudrate[i])
			{
				char *temp_html = allocateStringMemory(strlen("<option value=\"\" selected>  </option>\n") + 2 * strlen(baudrate_str) + 1);
				sprintf(temp_html, "<option value=\"%s\" selected>%s </option>\n", baudrate_str, baudrate_str);
				strcat(html, temp_html);
				free(temp_html);
			}
			else
			{
				char *temp_html = allocateStringMemory(strlen("<option value=\"\" >  </option>\n") + 2 * strlen(baudrate_str) + 1);
				sprintf(temp_html, "<option value=\"%s\" >%s </option>\n", baudrate_str, baudrate_str);
				strcat(html, temp_html);
				free(temp_html);
			}
			free(baudrate_str);
		}
		strcat(html,
		"</select> bps\n"
		"</td>\n"
		"</tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitUART1\" name=\"commitUART1\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitUART1\"/>\n"
		"</td></tr></table>\n");

		strcat(html, "</form><br />\n");
		// html += "</td><td width=\"32%\" style=\"border:unset;\">";

		/**************UART2 Modify******************/
		// html += "<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromUART2\" method=\"post\">\n";
		// html += "<table>\n";
		// html += "<th colspan=\"2\"><span><b>UART2 Modify</b></span></th>\n";
		// html += "<tr>";

		// enFlage = "";
		// if (config.uart2_enable)
		// 	enFlage = "checked";
		// html += "<td align=\"right\"><b>Enable</b></td>\n";
		// html += "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" " + enFlage + "><span class=\"slider round\"></span></label></td>\n";
		// html += "</tr>\n";

		// html += "<tr>\n";
		// html += "<td align=\"right\"><b>RX GPIO:</b></td>\n";
		// html += "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"rx\" type=\"number\" value=\"" + String(config.uart2_rx_gpio) + "\" /></td>\n";
		// html += "</tr>\n";

		// html += "<tr>\n";
		// html += "<td align=\"right\"><b>TX GPIO:</b></td>\n";
		// html += "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"tx\" type=\"number\" value=\"" + String(config.uart2_tx_gpio) + "\" /></td>\n";
		// html += "</tr>\n";

		// html += "<tr>\n";
		// html += "<td align=\"right\"><b>RTS/DE GPIO:</b></td>\n";
		// html += "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rts\" type=\"number\" value=\"" + String(config.uart2_rts_gpio) + "\" /></td>\n";
		// html += "</tr>\n";

		// html += "<tr>\n";
		// html += "<td align=\"right\"><b>Baudrate:</b></td>\n";
		// html += "<td style=\"text-align: left;\">\n";
		// html += "<select name=\"baudrate\" id=\"baudrate\">\n";
		// for (int i = 0; i < 13; i++)
		// {
		// 	if (config.uart2_baudrate == baudrate[i])
		// 		html += "<option value=\"" + String(baudrate[i]) + "\" selected>" + String(baudrate[i]) + " </option>\n";
		// 	else
		// 		html += "<option value=\"" + String(baudrate[i]) + "\" >" + String(baudrate[i]) + " </option>\n";
		// }
		// html += "</select> bps\n";
		// html += "</td>\n";
		// html += "</tr>\n";
		// html += "<tr><td colspan=\"2\" align=\"right\">\n";
		// html += "<input class=\"button\" id=\"submitUART2\" name=\"commitUART2\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n";
		// html += "<input type=\"hidden\" name=\"commitUART2\"/>\n";
		// html += "</td></tr></table>\n";

		// html += "</form><br />\n";
		// html += "</td></tr></table>\n";

		strcat(html, "</td><td width=\"32%\" style=\"border:unset;\">");

		/**************1-Wire Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromONEWIRE\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>1-Wire Bus Modify</b></span></th>\n"
		"<tr>");

		String syncFlage = "";
		if (config.onewire_enable)
			syncFlage = "checked";
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		{
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" ") + strlen(syncFlage.c_str()) + strlen("\"><span class=\"slider round\"></span></label></td>\n") + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", syncFlage.c_str());
			strcat(html, temp_html);
			free(temp_html);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>GPIO:</b></td>\n");
		{
			char *gpio_max_str = StringToCharPtr(String(GPIO_NUM_MAX));
			char *onewire_gpio_str = StringToCharPtr(String(config.onewire_gpio));
			char *temp_html = allocateStringMemory(strlen("<td style=\"text-align: left;\"><input min=\"-1\" max=\"\" name=\"data\" type=\"number\" value=\"\" /></td>\n") + strlen(gpio_max_str) + strlen(onewire_gpio_str) + 1);
			sprintf(temp_html, "<td style=\"text-align: left;\"><input min=\"-1\" max=\"%s\" name=\"data\" type=\"number\" value=\"%s\" /></td>\n", gpio_max_str, onewire_gpio_str);
			strcat(html, temp_html);
			free(temp_html);
			free(gpio_max_str);
			free(onewire_gpio_str);
		}
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitONEWIRE\" name=\"commitONEWIRE\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitONEWIRE\"/>\n"
		"</td></tr></table>\n"
		"</form><br />\n");

		strcat(html, "</td></tr></table>\n");

		strcat(html, "<table style=\"text-align:unset;border-width:0px;background:unset\"><tr style=\"background:unset;vertical-align:top\"><td width=\"50%\" style=\"border:unset;vertical-align:top\">");
		/**************RF GPIO******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromRF\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>RF GPIO Modify</b></span></th>\n"
		"<tr>");

		char *LowFlag = allocateStringMemory(20);
		char *HighFlag = allocateStringMemory(20);
		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.rf_rx_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RX ANTENNA:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf_rx_gpio\" type=\"number\" value=\"%d\" /> Active:<input type=\"radio\" name=\"rx_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"rx_active\" value=\"1\" %s/>HIGH </td>\n", config.rf_rx_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.rf_tx_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>TX ANTENNA:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf_tx_gpio\" type=\"number\" value=\"%d\" /> Active:<input type=\"radio\" name=\"tx_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"tx_active\" value=\"1\" %s/>HIGH </td>\n", config.rf_tx_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.rf_reset_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RESET GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf_reset\" type=\"number\" value=\"%d\" /> Active:<input type=\"radio\" name=\"rst_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"rst_active\" value=\"1\" %s/>HIGH </td>\n", config.rf_reset_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.rf_nss_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>NSS/CS GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf_nss\" type=\"number\" value=\"%d\" /> Active:<input type=\"radio\" name=\"nss_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"nss_active\" value=\"1\" %s/>HIGH </td>\n", config.rf_nss_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>IRQ/DIO1 GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf_dio1\" type=\"number\" value=\"%d\" /></td>\n", config.rf_dio1_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>BUSY/DIO0 GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf_dio0\" type=\"number\" value=\"%d\" /></td>\n", config.rf_dio0_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>SCLK GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf_sclk\" type=\"number\" value=\"%d\" /></td>\n", config.rf_sclk_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>MISO GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf_miso\" type=\"number\" value=\"%d\" /></td>\n", config.rf_miso_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>MOSI GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf_mosi\" type=\"number\" value=\"%d\" /></td>\n", config.rf_mosi_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitRF\" name=\"commitRF\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitRF\"/>\n"
		"</td></tr></table>\n"
		"</form>\n");

#ifdef RF2
		/**************RF2 GPIO******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"formRF2\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>RF2 GPIO Modify</b></span></th>\n"
		"<tr>");

		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.rf1_rx_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RX ANTENNA:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf1_rx_gpio\" type=\"number\" value=\"%d\" /> Active:<input type=\"radio\" name=\"rx1_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"rx1_active\" value=\"1\" %s/>HIGH </td>\n", config.rf1_rx_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.rf1_tx_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>TX ANTENNA:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf1_tx_gpio\" type=\"number\" value=\"%d\" /> Active:<input type=\"radio\" name=\"tx1_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"tx1_active\" value=\"1\" %s/>HIGH </td>\n", config.rf1_tx_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.rf1_reset_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RESET GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf1_reset\" type=\"number\" value=\"%d\" /> Active:<input type=\"radio\" name=\"rst1_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"rst1_active\" value=\"1\" %s/>HIGH </td>\n", config.rf1_reset_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.rf1_nss_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>NSS/CS GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf1_nss\" type=\"number\" value=\"%d\" /> Active:<input type=\"radio\" name=\"nss1_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"nss1_active\" value=\"1\" %s/>HIGH </td>\n", config.rf1_nss_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>IRQ/DIO1 GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf1_dio1\" type=\"number\" value=\"%d\" /></td>\n", config.rf1_dio1_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>BUSY/DIO0 GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf1_dio0\" type=\"number\" value=\"%d\" /></td>\n", config.rf1_dio0_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>SCLK GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf1_sclk\" type=\"number\" value=\"%d\" /></td>\n", config.rf1_sclk_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>MISO GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf1_miso\" type=\"number\" value=\"%d\" /></td>\n", config.rf1_miso_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>MOSI GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rf1_mosi\" type=\"number\" value=\"%d\" /></td>\n", config.rf1_mosi_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitRF2\" name=\"commitRF2\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitRF2\"/>\n"
		"</td></tr></table>\n"
		"</form>\n");
#endif

		strcat(html, "</td><td width=\"23%\" style=\"border:unset;\">");

		/**************I2C_0 Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromI2C0\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>I2C_0(OLED) Modify</b></span></th>\n"
		"<tr>");

		char *syncFlage6 = allocateStringMemory(20);
		strcpy(syncFlage6, "");
		if (config.i2c_enable)
			strcpy(syncFlage6, "checked");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", syncFlage6);
		strcat(html, temp_buffer);
		free(syncFlage6);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>SDA GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"sda\" type=\"number\" value=\"%d\" /></td>\n", config.i2c_sda_pin);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>SCL GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"sck\" type=\"number\" value=\"%d\" /></td>\n", config.i2c_sck_pin);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Frequency:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"1000\" max=\"800000\" name=\"freq\" type=\"number\" value=\"%d\" /></td>\n", config.i2c_freq);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitI2C0\" name=\"commitI2C0\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitI2C0\"/>\n"
		"</td></tr></table>\n"
		"</form>\n");

		/**************Counter_0 Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromCOUNTER0\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Counter_0 Modify</b></span></th>\n"
		"<tr>");

		char *syncFlage7 = allocateStringMemory(20);
		strcpy(syncFlage7, "");
		if (config.counter0_enable)
			strcpy(syncFlage7, "checked");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", syncFlage7);
		strcat(html, temp_buffer);
		free(syncFlage7);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>INPUT GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"gpio\" type=\"number\" value=\"%d\" /></td>\n", config.counter0_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.counter0_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\">Active</td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input type=\"radio\" name=\"active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"active\" value=\"1\" %s/>HIGH </td>\n", LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitCOUNTER0\" name=\"commitCOUNTER0\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitCOUNTER0\"/>\n"
		"</td></tr></table>\n"
		"</form>\n");
		free(LowFlag);
		free(HighFlag);

		strcat(html, "</td><td width=\"23%\" style=\"border:unset;\">");
		/**************I2C_1 Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromI2C1\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>I2C_1 Modify</b></span></th>\n"
		"<tr>");

		char *syncFlage8 = allocateStringMemory(20);
		strcpy(syncFlage8, "");
		if (config.i2c1_enable)
			strcpy(syncFlage8, "checked");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", syncFlage8);
		strcat(html, temp_buffer);
		free(syncFlage8);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>SDA GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"sda\" type=\"number\" value=\"%d\" /></td>\n", config.i2c1_sda_pin);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>SCL GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"sck\" type=\"number\" value=\"%d\" /></td>\n", config.i2c1_sck_pin);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Frequency:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"1000\" max=\"800000\" name=\"freq\" type=\"number\" value=\"%d\" /></td>\n", config.i2c1_freq);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitI2C1\" name=\"commitI2C1\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitI2C1\"/>\n"
		"</td></tr></table>\n"
		"</form>\n");

		/**************Counter_1 Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromCOUNTER1\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Counter_1 Modify</b></span></th>\n"
		"<tr>");

		char *syncFlage9 = allocateStringMemory(20);
		strcpy(syncFlage9, "");
		if (config.counter1_enable)
			strcpy(syncFlage9, "checked");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", syncFlage9);
		strcat(html, temp_buffer);
		free(syncFlage9);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>INPUT GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"gpio\" type=\"number\" value=\"%d\" /></td>\n", config.counter1_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		LowFlag = allocateStringMemory(20);
		HighFlag = allocateStringMemory(20);
		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.counter1_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\">Active</td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input type=\"radio\" name=\"active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"active\" value=\"1\" %s/>HIGH </td>\n", LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitCOUNTER1\" name=\"commitCOUNTER1\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitCOUNTER1\"/>\n"
		"</td></tr></table>\n"
		"</form>\n");
		free(LowFlag);
		free(HighFlag);

		strcat(html, "</td></tr></table>\n");

		strcat(html, "<table style=\"text-align:unset;border-width:0px;background:unset\"><tr style=\"background:unset;vertical-align:top\"><td width=\"50%\" style=\"border:unset;vertical-align:top\">");
		/**************GNSS Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromGNSS\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>GNSS Modify</b></span></th>\n"
		"<tr>");

		// char *enFlage = allocateStringMemory(20);
		strcpy(enFlage, "");
		if (config.gnss_enable)
			strcpy(enFlage, "checked");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", enFlage);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>PORT:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"channel\" id=\"channel\">\n");
		for (int i = 0; i < 5; i++)
		{
			if (config.gnss_channel == i)
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%s </option>\n", i, GNSS_PORT[i]);
			else
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%s </option>\n", i, GNSS_PORT[i]);
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>\n"
		"</td>\n"
		"</tr>\n");

		// The GNSS has no UART of its own: it reuses the pin/baud settings of
		// the selected UART, so show them here to make misconfiguration obvious.
		{
			unsigned long gnssBaud = 0;
			int gnssRx = -1;
			bool gnssUartOn = false;
			if (config.gnss_channel == 1)
			{
				gnssBaud = config.uart0_baudrate;
				gnssRx = config.uart0_rx_gpio;
				gnssUartOn = config.uart0_enable;
			}
			else if (config.gnss_channel == 2)
			{
				gnssBaud = config.uart1_baudrate;
				gnssRx = config.uart1_rx_gpio;
				gnssUartOn = config.uart1_enable;
			}
			else if (config.gnss_channel == 3)
			{
				gnssBaud = config.uart2_baudrate;
				gnssRx = config.uart2_rx_gpio;
				gnssUartOn = config.uart2_enable;
			}
			else if (config.gnss_channel == 4)
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td align=\"right\"><b>Source:</b></td><td style=\"text-align: left;\">TCP %s:%d</td></tr>\n", config.gnss_tcp_host, config.gnss_tcp_port);
				strcat(html, temp_buffer);
			}
			if (gnssBaud > 0)
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td align=\"right\"><b>UART:</b></td><td style=\"text-align: left;\">%s, %lu bps, RX GPIO %d %s</td></tr>\n",
						 gnssUartOn ? "enabled" : "DISABLED", gnssBaud, gnssRx, gnssUartOn ? "" : "(set it in UART Modify)");
				strcat(html, temp_buffer);
			}
		}
		strcat(html, "<tr><td align=\"right\"><b>AT Command:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input maxlength=\"30\" size=\"20\" id=\"atc\" name=\"atc\" type=\"text\" value=\"%s\" /></td>\n", config.gnss_at_command);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<td align=\"right\"><b>TCP Host:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input maxlength=\"20\" size=\"15\" id=\"Host\" name=\"Host\" type=\"text\" value=\"%s\" /></td>\n", config.gnss_tcp_host);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>TCP Port:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"1024\" max=\"65535\"  id=\"Port\" name=\"Port\" type=\"number\" value=\"%d\" /></td>\n", config.gnss_tcp_port);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitGNSS\" name=\"commitGNSS\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitGNSS\"/>\n"
		"</td></tr></table>\n");

		strcat(html, "</form><br />\n");
		// free(enFlage);

		strcat(html, "</td><td width=\"23%\" style=\"border:unset;\">");

		/**************MODBUS Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromMODBUS\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>MODBUS Modify</b></span></th>\n"
		"<tr>");

		// enFlage = allocateStringMemory(20);
		strcpy(enFlage, "");
		if (config.modbus_enable)
			strcpy(enFlage, "checked");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", enFlage);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>PORT:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"channel\" id=\"channel\">\n");
		for (int i = 0; i < 5; i++)
		{
			if (config.modbus_channel == i)
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%s </option>\n", i, GNSS_PORT[i]);
			else
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%s </option>\n", i, GNSS_PORT[i]);
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>\n"
		"</td>\n"
		"</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Address:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"address\" type=\"number\" value=\"%d\" /></td>\n", config.modbus_address);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>DE:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"de\" type=\"number\" value=\"%d\" /></td>\n", config.modbus_de_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitMODBUS\" name=\"commitMODBUS\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitMODBUS\"/>\n"
		"</td></tr></table>\n"
		"</form>\n");
		// free(enFlage);

		strcat(html, "</td><td width=\"23%\" style=\"border:unset;\">");

		/**************External TNC Modify******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"fromTNC\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>External TNC Modify</b></span></th>\n"
		"<tr>");

		// enFlage = allocateStringMemory(20);
		strcpy(enFlage, "");
		if (config.ext_tnc_enable)
			strcpy(enFlage, "checked");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", enFlage);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>PORT:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"channel\" id=\"channel\">\n");
		for (int i = 0; i < 5; i++)
		{
			if (config.ext_tnc_channel == i)
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%s </option>\n", i, TNC_PORT[i]);
			else
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%s </option>\n", i, TNC_PORT[i]);
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>\n"
		"</td>\n"
		"</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>MODE:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"mode\" id=\"mode\">\n");
		for (int i = 0; i < 4; i++)
		{
			if (config.ext_tnc_mode == i)
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%s </option>\n", i, TNC_MODE[i]);
			else
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%s </option>\n", i, TNC_MODE[i]);
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>\n"
		"</td>\n"
		"</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<input class=\"button\" id=\"submitTNC\" name=\"commitTNC\" type=\"submit\" value=\"Apply\" maxlength=\"80\"/>\n"
		"<input type=\"hidden\" name=\"commitTNC\"/>\n"
		"</td></tr></table>\n"
		"</form>\n");
		// free(enFlage);
		strcat(html,
		"</td></tr></table>\n"
		"<br />\n");

		strcat(html, "<table style=\"text-align:unset;border-width:0px;background:unset\"><tr style=\"background:unset;vertical-align:top\"><td width=\"50%\" style=\"border:unset;vertical-align:top\">");

		/************************ AT-COMMAND **************************/
		strcat(html,
		"<form id='formATCommand' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>AT-COMMAND CHANNEL</b></span></th>\n"
		"<tr>\n"
		"<td width=\"150\" align=\"right\"><b>MQTT:</b></td>\n");
		char *cmdFlag = allocateStringMemory(20);
		strcpy(cmdFlag, "");
		if (config.at_cmd_mqtt)
			strcpy(cmdFlag, "checked");
		strcat(html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"mqtt\" value=\"OK\" ");
		strcat(html, cmdFlag);
		strcat(html,
		"><span class=\"slider round\"></span></label></td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>MESSAGE:</b></td>\n");
		strcpy(cmdFlag, "");
		if (config.at_cmd_msg)
			strcpy(cmdFlag, "checked");
		strcat(html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"msg\" value=\"OK\" ");
		strcat(html, cmdFlag);
		strcat(html,
		"><span class=\"slider round\"></span></label></td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>BLUETOOTH:</b></td>\n");
		strcpy(cmdFlag, "");
		if (config.at_cmd_bluetooth)
			strcpy(cmdFlag, "checked");
		strcat(html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"bluetooth\" value=\"OK\" ");
		strcat(html, cmdFlag);
		strcat(html,
		"><span class=\"slider round\"></span></label></td>\n"
		"</tr>\n");
		free(cmdFlag);

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>UART PORT:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"uart\" id=\"cmdUart\">\n");
		for (int i = 0; i < 5; i++)
		{
			if (config.at_cmd_uart == i)
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%s </option>\n", i, TNC_PORT[i]);
			else
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%s </option>\n", i, TNC_PORT[i]);
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>\n"
		"</td>\n"
		"</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitCMD'  name=\"commit\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitCMD\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br />");

#ifdef PPPOS
		strcat(html, "<br />\n");

		strcat(html, "<table style=\"text-align:unset;border-width:0px;background:unset\"><tr style=\"background:unset;vertical-align:top\"><td width=\"50%\" style=\"border:unset;vertical-align:top\">");

		/************************ PPPoS **************************/

		strcat(html,
		"<form id='formPPPoS' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>PPP Over Serial (GSM/4G-LTE)</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Enable:</b></td>\n");
		char *pppEnFlag = allocateStringMemory(20);
		strcpy(pppEnFlag, "");
		if (config.ppp_enable)
			strcpy(pppEnFlag, "checked");
		strcat(html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"pppEn\" value=\"OK\" ");
		strcat(html, pppEnFlag);
		strcat(html,
		"><span class=\"slider round\"></span></label></td>\n"
		"</tr>\n"
		"<td align=\"right\"><b>GNSS:</b></td>\n");
		strcpy(pppEnFlag, "");
		if (config.ppp_gnss)
			strcpy(pppEnFlag, "checked");
		strcat(html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"pppGnss\" value=\"OK\" ");
		strcat(html, pppEnFlag);
		strcat(html,
		"><span class=\"slider round\"></span></label></td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>NAPT:</b></td>\n");
		strcpy(pppEnFlag, "");
		if (config.ppp_napt)
			strcpy(pppEnFlag, "checked");
		strcat(html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"pppNapt\" value=\"OK\" ");
		strcat(html, pppEnFlag);
		strcat(html,
		"><span class=\"slider round\"></span></label> *WiFi NAT</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>APN:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input maxlength=\"20\" name=\"pppAPN\" type=\"text\" value=\"%s\" /></td>\n", config.ppp_apn);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n");

		strcat(html, "<td align=\"right\"><b>PIN:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"0\" max=\"999999\" name=\"pppPin\" type=\"number\" value=\"%s\" /> <i>*PIN of SIM</i></td>\n", config.ppp_pin);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n");

		strcat(html, "<td align=\"right\"><b>RX GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"rx\" type=\"number\" value=\"%d\" /></td>\n", config.ppp_rx_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>TX GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\" name=\"tx\" type=\"number\" value=\"%d\" /></td>\n", config.ppp_tx_gpio);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		LowFlag = allocateStringMemory(20);
		HighFlag = allocateStringMemory(20);
		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.ppp_rst_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RESET GPIO:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"rst\" type=\"number\" value=\"%d\" /> Active:<input type=\"radio\" name=\"rst_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"rst_active\" value=\"1\" %s/>HIGH </td>\n", config.ppp_rst_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>RESET DELAY:</b></td>\n");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"0\" max=\"999999\" name=\"rstDly\" type=\"number\" value=\"%d\" /> mSec.</td>\n", config.ppp_rst_delay);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>PORT:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"port\" id=\"port\">\n");
		#if SOC_UART_NUM > 2
		for (int i = 0; i < 3; i++)
		#else
		for (int i = 0; i < 2; i++)
		#endif
		{
			if (config.ppp_serial == i)
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%s </option>\n", i, GNSS_PORT[i + 1]);
			else
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%s </option>\n", i, GNSS_PORT[i + 1]);
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>\n"
		"</td>\n"
		"</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Baudrate:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"baudrate\" id=\"baudrate\">\n");
		for (int i = 0; i < 13; i++)
		{
			if (config.ppp_serial_baudrate == baudrate[i])
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%d </option>\n", baudrate[i], baudrate[i]);
			else
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%d </option>\n", baudrate[i], baudrate[i]);
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select> bps\n"
		"</td>\n"
		"</tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitPPPoS'  name=\"commitPPPoS\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitPPPoS\"/>\n"
		"</td></tr></table><br />\n"
		"</form>");
		free(pppEnFlag);
		free(LowFlag);
		free(HighFlag);

		strcat(html, "</td></tr></table>\n");
#endif
		const char *dataType = "text/html";
		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("MOD", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}

void handle_system(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	if (request->hasArg("updateTimeZone"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "SetTimeZone")
			{
				if (request->arg(i) != "")
				{
					config.timeZone = request->arg(i).toFloat();
					// Serial.println("WEB Config Time Zone);
					configTime(3600 * config.timeZone, 0, config.ntp_host);
				}
				break;
			}
		}
		saveConfig(request);
	}
	else if (request->hasArg("updateHostName"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			log_d("%s", request->arg(i).c_str());
			if (request->argName(i) == "SetHostName")
			{
				if (request->arg(i) != "")
				{
					strncpy(config.host_name, request->arg(i).c_str(), sizeof(config.host_name) - 1);
					config.host_name[sizeof(config.host_name) - 1] = '\0'; // Null terminate
				}
				break;
			}
		}
		saveConfig(request);
	}
	else if (request->hasArg("updateTimeNtp"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "SetTimeNtp")
			{
				if (request->arg(i) != "")
				{
					// Serial.println("WEB Config NTP");
					strlcpy(config.ntp_host, request->arg(i).c_str(), sizeof(config.ntp_host));
					configTime(3600 * config.timeZone, 0, config.ntp_host);
				}
				break;
			}
		}
		saveConfig(request);
	}
	else if (request->hasArg("updateAutoReset"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{

			if (request->argName(i) == "SetAutoReset")
			{
				if (request->arg(i) != "")
				{
					config.reset_timeout = request->arg(i).toInt();
				}
				break;
			}
		}
		saveConfig(request);
	}
	else if (request->hasArg("updateTime"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "SetTime")
			{
				if (request->arg(i) != "")
				{
					// struct tm tmn;
					String date = getValue(request->arg(i), ' ', 0);
					String time = getValue(request->arg(i), ' ', 1);
					int yyyy = getValue(date, '-', 0).toInt();
					int mm = getValue(date, '-', 1).toInt();
					int dd = getValue(date, '-', 2).toInt();
					int hh = getValue(time, ':', 0).toInt();
					int ii = getValue(time, ':', 1).toInt();
					int ss = getValue(time, ':', 2).toInt();
					// int ss = 0;

					tmElements_t timeinfo;
					timeinfo.Year = yyyy - 1970;
					timeinfo.Month = mm;
					timeinfo.Day = dd;
					timeinfo.Hour = hh;
					timeinfo.Minute = ii;
					timeinfo.Second = ss;
					time_t timeStamp = makeTime(timeinfo);

					// tmstruct.tm_year) + 1900, (tmstruct.tm_mon) + 1, tmstruct.tm_mday, tmstruct.tm_hour, tmstruct.tm_min, tmstruct.tm_sec

					time_t rtc = timeStamp - (config.timeZone * 3600);
					timeval tv = {rtc, 0};
					timezone tz = {(0) + DST_MN, 0};
					settimeofday(&tv, &tz);

					// Serial.println("Update TIME " + request->arg(i));
					// Serial.print("Set New Time at ");
					// Serial.print(dd);
					// Serial.print("/");
					// Serial.print(mm);
					// Serial.print("/");
					// Serial.print(yyyy);
					// Serial.print(" ");
					// Serial.print(hh);
					// Serial.print(":");
					// Serial.print(ii);
					// Serial.print(":");
					// Serial.print(ss);
					// Serial.print(" ");
					// Serial.println(timeStamp);
				}
				break;
			}
		}
		saveConfig(request);
	}
	else if (request->hasArg("REBOOT"))
	{
		TLM_SEQ = 0;
		IGATE_TLM_SEQ = 0;
		DIGI_TLM_SEQ = 0;
		systemRestart("web reboot request");
	}
	else if (request->hasArg("Factory"))
	{
		defaultConfig();
	}
	else if (request->hasArg("LoadCFG"))
	{
		if (loadConfiguration("/default.cfg", config))
		{
			String html = "OK";
			request->send(200, "text/html", html);
		}
	}
	else if (request->hasArg("commitWebAuth"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "webauth_user")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.http_username, request->arg(i).c_str(), sizeof(config.http_username));
				}
			}
			if (request->argName(i) == "webauth_pass")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.http_password, request->arg(i).c_str(), sizeof(config.http_password));
				}
			}
		}
		saveConfig(request);
	}
	else if (request->hasArg("commitPath"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "path1")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.path[0], request->arg(i).c_str(), sizeof(config.path[0]));
				}
			}
			if (request->argName(i) == "path2")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.path[1], request->arg(i).c_str(), sizeof(config.path[1]));
				}
			}
			if (request->argName(i) == "path3")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.path[2], request->arg(i).c_str(), sizeof(config.path[2]));
				}
			}
			if (request->argName(i) == "path4")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.path[3], request->arg(i).c_str(), sizeof(config.path[3]));
				}
			}
		}
		saveConfig(request);
	}
	else if (request->hasArg("commitPWR"))
	{
		bool PwrEn = false;
		config.pwr_sleep_activate = 0;

		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "pwr_active")
			{
				if (request->arg(i) != "")
				{
					config.pwr_active = (bool)request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
					{
						PwrEn = true;
					}
				}
			}
			if (request->argName(i) == "pwr")
			{
				if (request->arg(i) != "")
				{
					config.pwr_gpio = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "sleep")
			{
				if (request->arg(i) != "")
				{
					config.pwr_sleep_interval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "stb")
			{
				if (request->arg(i) != "")
				{
					config.pwr_stanby_delay = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "mode")
			{
				if (request->arg(i) != "")
				{
					config.pwr_mode = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "FilterTelemetry")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.pwr_sleep_activate |= ACTIVATE_TELEMETRY;
				}
			}

			if (request->argName(i) == "FilterStatus")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.pwr_sleep_activate |= ACTIVATE_STATUS;
				}
			}

			if (request->argName(i) == "FilterWeather")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.pwr_sleep_activate |= ACTIVATE_WX;
				}
			}

			if (request->argName(i) == "FilterTracker")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.pwr_sleep_activate |= ACTIVATE_TRACKER;
				}
			}

			if (request->argName(i) == "FilterIGate")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.pwr_sleep_activate |= ACTIVATE_IGATE;
				}
			}

			if (request->argName(i) == "FilterDigi")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.pwr_sleep_activate |= ACTIVATE_DIGI;
				}
			}

			if (request->argName(i) == "FilterQuery")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.pwr_sleep_activate |= ACTIVATE_QUERY;
				}
			}

			if (request->argName(i) == "FilterWifi")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.pwr_sleep_activate |= ACTIVATE_WIFI;
				}
			}
		}
		config.pwr_en = PwrEn;
		saveConfig(request);
	}
	else if (request->hasArg("commitLOG"))
	{
		bool PwrEn = false;
		config.log = 0;

		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "logStatus")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.log |= LOG_STATUS;
				}
			}

			if (request->argName(i) == "logWeather")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.log |= LOG_WX;
				}
			}

			if (request->argName(i) == "logTracker")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.log |= LOG_TRACKER;
				}
			}

			if (request->argName(i) == "logIgate")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.log |= LOG_IGATE;
				}
			}

			if (request->argName(i) == "logDigi")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.log |= LOG_DIGI;
				}
			}
		}
		saveConfig(request);
	}
	else if (request->hasArg("commitDISP"))
	{
		bool dispRX = false;
		bool dispTX = false;
		bool dispRF = false;
		bool dispINET = false;
		bool oledEN = false;
		bool dispFlip = false;

		config.dispFilter = 0;

		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "oledEnable")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
					{
						oledEN = true;
					}
				}
			}
			if (request->argName(i) == "dispFlip")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
					{
						dispFlip = true;
					}
				}
			}
			if (request->argName(i) == "filterMessage")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.dispFilter |= FILTER_MESSAGE;
				}
			}

			if (request->argName(i) == "filterTelemetry")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.dispFilter |= FILTER_TELEMETRY;
				}
			}

			if (request->argName(i) == "filterStatus")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.dispFilter |= FILTER_STATUS;
				}
			}

			if (request->argName(i) == "filterWeather")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.dispFilter |= FILTER_WX;
				}
			}

			if (request->argName(i) == "filterObject")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.dispFilter |= FILTER_OBJECT;
				}
			}

			if (request->argName(i) == "filterItem")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.dispFilter |= FILTER_ITEM;
				}
			}

			if (request->argName(i) == "filterQuery")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.dispFilter |= FILTER_QUERY;
				}
			}
			if (request->argName(i) == "filterBuoy")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.dispFilter |= FILTER_BUOY;
				}
			}
			if (request->argName(i) == "filterPosition")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.dispFilter |= FILTER_POSITION;
				}
			}

			if (request->argName(i) == "dispRF")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						dispRF = true;
				}
			}

			if (request->argName(i) == "dispINET")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						dispINET = true;
				}
			}
			if (request->argName(i) == "txdispEnable")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						dispTX = true;
				}
			}
			if (request->argName(i) == "rxdispEnable")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						dispRX = true;
				}
			}

			if (request->argName(i) == "dispBright")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.disp_brightness = request->arg(i).toInt();
#ifdef ST7735_LED_K_Pin
						ledcWrite(0, (uint32_t)config.disp_brightness);
#endif
					}
				}
			}

			if (request->argName(i) == "dispDelay")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.dispDelay = request->arg(i).toInt();
						if (config.dispDelay < 0)
							config.dispDelay = 0;
					}
				}
			}

			if (request->argName(i) == "oled_timeout")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.oled_timeout = request->arg(i).toInt();
						if (config.oled_timeout < 0)
							config.oled_timeout = 0;
					}
				}
			}
			if (request->argName(i) == "filterDX")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.filterDistant = request->arg(i).toInt();
					}
				}
			}
		}

#if defined OLED || defined ST7735_160x80
		if (oledEN && !config.oled_enable)
		{
			// display.begin(SSD1306_SWITCHCAPVCC, 0x3C, false); // initialize with the I2C addr 0x3C (for the 128x64)
			//  Initialising the UI will init the display too.
			// #ifdef SH1106
			// 			display.begin(SH1106_SWITCHCAPVCC, SCREEN_ADDRESS, false);
			// #else
			// 			display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS, false, false);
			// #endif
			//			display.clearDisplay();
		}
		config.oled_enable = oledEN;
		config.dispINET = dispINET;
		config.dispRF = dispRF;
		config.rx_display = dispRX;
		config.tx_display = dispTX;
		config.disp_flip = dispFlip;
#endif // OLED
	   // config.filterMessage = filterMessage;
	   // config.filterStatus = filterStatus;
	   // config.filterTelemetry = filterTelemetry;
	   // config.filterWeather = filterWeather;
	   // config.filterTracker = filterTracker;
	   // config.filterMove = filterMove;
	   // config.filterPosition = filterPosition;
		saveConfig(request);
	}
	else
	{
		struct tm tmstruct;
		char strTime[30];
		tmstruct.tm_year = 0;
		getLocalTime(&tmstruct, 100);
		sprintf(strTime, "%d-%02d-%02d %02d:%02d:%02d", (tmstruct.tm_year) + 1900, (tmstruct.tm_mon) + 1, tmstruct.tm_mday, tmstruct.tm_hour, tmstruct.tm_min, tmstruct.tm_sec);

		// Using dynamic memory allocation instead of String
		char *html = allocateStringMemory(32768); // Initial buffer size, adjust as needed
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return; // Memory allocation failed
		}

		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"if(e.currentTarget.id===\"formHostName\") document.getElementById(\"updateHostName\").disabled=true;\n"
		"if(e.currentTarget.id===\"formTime\") document.getElementById(\"updateTime\").disabled=true;\n"
		"if(e.currentTarget.id===\"formNTP\") document.getElementById(\"updateTimeNtp\").disabled=true;\n"
		"if(e.currentTarget.id===\"formTimeZone\") document.getElementById(\"updateTimeZone\").disabled=true;\n"
		"if(e.currentTarget.id===\"formReboot\") document.getElementById(\"REBOOT\").disabled=true;\n"
		"if(e.currentTarget.id===\"formDisp\") document.getElementById(\"submitDISP\").disabled=true;\n"
		"if(e.currentTarget.id===\"formWebAuth\") document.getElementById(\"submitWebAuth\").disabled=true;\n"
		"if(e.currentTarget.id===\"formPWR\") document.getElementById(\"submitPWR\").disabled=true;\n"
		"if(e.currentTarget.id===\"formPath\") document.getElementById(\"submitPath\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/system',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"</script>\n");

		// html += "<h2>System Setting</h2>\n";
		strcat(html,
		"<table>\n"
		"<th colspan=\"2\"><span><b>System Setting</b></span></th>\n"
		"<tr>\n"
		"<td style=\"text-align: right;\">Host Name:</td>\n");

		// Building form with snprintf to avoid string concatenation
		char temp_buffer[300];
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formHostName\" method=\"post\"><input name=\"SetHostName\" type=\"text\" value=\"%s\" />\n", config.host_name);
		strcat(html, temp_buffer);
		strcat(html,
		"<button type='submit' id='updateHostName'  name=\"updateHostName\"> Apply </button>\n"
		"<input type=\"hidden\" name=\"updateHostName\"/></form>\n</td>\n"
		"</tr>\n"
		"<tr>");
		// html += "<form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formTime\" method=\"post\">\n";
		strcat(html, "<td style=\"text-align: right;\">LOCAL DATE/TIME </td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formTime\" method=\"post\">\n<input name=\"SetTime\" type=\"text\" value=\"%s\" />\n", strTime);
		strcat(html, temp_buffer);
		strcat(html, "<span class=\"input-group-addon\">\n<span class=\"glyphicon glyphicon-calendar\">\n</span></span>\n");
		// html += "<div class=\"col-sm-3 col-xs-6\"><button class=\"btn btn-primary\" data-args=\"[true]\" data-method=\"getDate\" type=\"button\" data-related-target=\"#SetTime\" />Get Date</button></div>\n");
		strcat(html,
		"<button type='submit' id='updateTime'  name=\"commit\"> Time Update </button>\n"
		"<input type=\"hidden\" name=\"updateTime\"/></form>\n</td>\n");
		// html += "<input class=\"btn btn-primary\" id=\"updateTime\" name=\"updateTime\" type=\"submit\" value=\"Time Update\" maxlength=\"80\"/></td>\n");
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td style=\"text-align: right;\">NTP Host </td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formNTP\" method=\"post\"><input name=\"SetTimeNtp\" type=\"text\" value=\"%s\" />\n", config.ntp_host);
		strcat(html, temp_buffer);
		strcat(html,
		"<button type='submit' id='updateTimeNtp'  name=\"commit\"> NTP Update </button>\n"
		"<input type=\"hidden\" name=\"updateTimeNtp\"/></form>\n</td>\n");
		// html += "<input class=\"btn btn-primary\" id=\"updateTimeNtp\" name=\"updateTimeNtp\" type=\"submit\" value=\"NTP Update\" maxlength=\"80\"/></td>\n");
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td style=\"text-align: right;\">Auto REBOOT:</td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formAutoReset\" method=\"post\"><input  min=\"0\" max=\"65535\"  name=\"SetAutoReset\" type=\"number\" value=\"%d\" /> Minutes\n", config.reset_timeout);
		strcat(html, temp_buffer);
		strcat(html,
		"<button type='submit' id='updateAutoReset'  name=\"commit\"> Update </button> *<i>0=No reset</i>\n"
		"<input type=\"hidden\" name=\"updateAutoReset\"/></form>\n</td>\n");
		// html += "<input class=\"button\" id=\"updateTimeNtp\" name=\"updateTimeNtp\" type=\"submit\" value=\"NTP Update\" maxlength=\"80\"/></td>\n");
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td style=\"text-align: right;\">Time Zone </td>\n"
		"<td style=\"text-align: left;\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formTimeZone\" method=\"post\">\n"
		"<select name=\"SetTimeZone\" id=\"SetTimeZone\">\n");
		for (int i = 0; i < 40; i++)
		{
			if (config.timeZone == tzList[i].tz)
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%.1f\" selected>%s Sec</option>\n", tzList[i].tz, tzList[i].name);
			}
			else
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%.1f\" >%s Sec</option>\n", tzList[i].tz, tzList[i].name);
			}
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>"
		"<button type='submit' id='updateTimeZone'  name=\"commit\"> TZ Update </button>\n"
		"<input type=\"hidden\" name=\"updateTimeZone\"/></form>\n</td>\n");
		// html += "<input class=\"btn btn-primary\" id=\"updateTimeZone\" name=\"updateTimeZone\" type=\"submit\" value=\"TZ Update\" maxlength=\"80\"/></td>\n");
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td style=\"text-align: right;\">SYSTEM CONTROL </td>\n"
		"<td style=\"text-align: left;\"><table><tr><td width=\"100\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formReboot\" method=\"post\"> <button type='submit' id='REBOOT'  name=\"commit\" style=\"background-color:red;color:white\"> REBOOT </button>\n"
		" <input type=\"hidden\" name=\"REBOOT\"/></form></td><td width=\"100\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formFactory\" method=\"post\"> <button type='submit' id='Factory'  name=\"commit\" style=\"background-color:orange;color:white\"> Factory Reset </button>\n"
		" <input type=\"hidden\" name=\"Factory\"/></form></td><td width=\"100\"><form accept-charset=\"UTF-8\" action=\"#\" enctype='multipart/form-data' id=\"formLoad\" method=\"post\"> <button type='submit' id='LoadCFG'  name=\"commit\" style=\"background-color:green;color:white\"> Load Default </button>\n"
		" <input type=\"hidden\" name=\"LoadCFG\"/></form></td></tr></table></td>\n");
		// html += "<td style=\"text-align: left;\"><input type='submit' class=\"btn btn-danger\" id=\"REBOOT\" name=\"REBOOT\" value='REBOOT'></td>\n");
		strcat(html, "</tr></table><br /><br />\n");

		/************************ WEB AUTH **************************/
		strcat(html,
		"<form id='formWebAuth' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Web Authentication</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Web USER:</b></td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input size=\"32\" maxlength=\"32\" class=\"form-control\" name=\"webauth_user\" type=\"text\" value=\"%s\" /></td>\n", config.http_username);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Web PASSWORD:</b></td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input size=\"63\" maxlength=\"63\" class=\"form-control\" name=\"webauth_pass\" type=\"password\" value=\"%s\" /></td>\n", config.http_password);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitWebAuth'  name=\"commit\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitWebAuth\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br /><br />");

		/**************Power Mode******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"formPWR\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Power Save Mode</b></span></th>\n"
		"<tr>");

		char enFlage[10] = "";
		if (config.pwr_en)
			strcpy(enFlage, "checked");
		strcat(html, "<td align=\"right\"><b>Enable</b></td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", enFlage);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		char LowFlag[20] = "", HighFlag[20] = "";
		strcpy(LowFlag, "");
		strcpy(HighFlag, "");
		if (config.pwr_active)
			strcpy(HighFlag, "checked=\"checked\"");
		else
			strcpy(LowFlag, "checked=\"checked\"");
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>PWR GPIO:</b></td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"-1\" max=\"50\"  name=\"pwr\" type=\"number\" value=\"%d\" /> Output Active:<input type=\"radio\" name=\"pwr_active\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"pwr_active\" value=\"1\" %s/>HIGH </td>\n", config.pwr_gpio, LowFlag, HighFlag);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Sleep Interval:</b></td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"0\" max=\"9999\" name=\"sleep\" type=\"number\" value=\"%d\" /></td>\n", config.pwr_sleep_interval);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>StandBy Delay:</b></td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><input min=\"0\" max=\"9999\" name=\"stb\" type=\"number\" value=\"%d\" /></td>\n", config.pwr_stanby_delay);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Power Mode:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"mode\" id=\"mode\">\n");
		for (int i = 0; i < 3; i++)
		{
			if (config.pwr_mode == i)
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%s </option>\n", i, PWR_MODE[i]);
			}
			else
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%s </option>\n", i, PWR_MODE[i]);
			}
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select> A=Reduce Speed(PWR Off),B=Light Sleep(WiFi/PWR Off),C=Deep Sleep(All Off)\n"
		"</td>\n"
		"</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Event Activate:</b><br/>(For Mode C)</td>\n"
		"<td style=\"text-align: left;\">\n"
		"<fieldset id=\"FilterGrp\">\n"
		"<legend>Events</legend>\n<table style=\"text-align:unset;border-width:0px;background:unset\">\n"
		"<tr style=\"background:unset;\">");

		char filterFlageEn[10] = "";
		if (config.pwr_sleep_activate & ACTIVATE_TRACKER)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterTracker\" type=\"checkbox\" value=\"OK\" %s/>Tracker</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.pwr_sleep_activate & ACTIVATE_STATUS)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterStatus\" type=\"checkbox\" value=\"OK\" %s/>Status</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.pwr_sleep_activate & ACTIVATE_TELEMETRY)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterTelemetry\" type=\"checkbox\" value=\"OK\" %s/>Telemetry</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.pwr_sleep_activate & ACTIVATE_WX)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterWeather\" type=\"checkbox\" value=\"OK\" %s/>Weather</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.pwr_sleep_activate & ACTIVATE_IGATE)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterIGate\" type=\"checkbox\" value=\"OK\" %s/>IGate</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.pwr_sleep_activate & ACTIVATE_DIGI)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterDigi\" type=\"checkbox\" value=\"OK\" %s/>Digi</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.pwr_sleep_activate & ACTIVATE_QUERY)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterQuery\" type=\"checkbox\" value=\"OK\" %s/>Query</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.pwr_sleep_activate & ACTIVATE_WIFI)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterWifi\" type=\"checkbox\" value=\"OK\" %s/>WiFi</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		strcat(html,
		"<td style=\"border:unset;\"></td>\n"
		"</tr></table></fieldset>\n"
		"</td>\n"
		"</tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitPWR'  name=\"commitPWR\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitPWR\"/>\n"
		"</td></tr></table>\n");

		strcat(html, "</form><br /><br />\n");

		#ifdef LOG_FILE
		/**************Log File******************/
		strcat(html,
		"<form accept-charset=\"UTF-8\" action=\"#\" class=\"form-horizontal\" id=\"formLOG\" method=\"post\">\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Log File</b></span></th>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Activate:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<fieldset id=\"FilterGrp\">\n"
		"<legend>Events</legend>\n<table style=\"text-align:unset;border-width:0px;background:unset\">\n"
		"<tr style=\"background:unset;\">");

		if (config.log & LOG_TRACKER)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"logTracker\" type=\"checkbox\" value=\"OK\" %s/>Tracker</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.log & LOG_IGATE)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"logIgate\" type=\"checkbox\" value=\"OK\" %s/>IGate</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.log & LOG_DIGI)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"logDigi\" type=\"checkbox\" value=\"OK\" %s/>DIGI</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		if (config.log & LOG_WX)
			strcpy(filterFlageEn, "checked");
		else
			strcpy(filterFlageEn, "");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"logWeather\" type=\"checkbox\" value=\"OK\" %s/>Weather</td>\n", filterFlageEn);
		strcat(html, temp_buffer);

		strcat(html,
		"<td style=\"border:unset;\"></td>\n"
		"</tr></table></fieldset>\n"
		"</td>\n"
		"</tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitLOG'  name=\"commitLOG\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitLOG\"/>\n"
		"</td></tr></table>\n");

		strcat(html, "</form><br /><br />\n");
		#endif

		/************************ PATH USER define **************************/
		strcat(html,
		"<form id='formPath' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>PATH USER Define</b></span></th>\n"
		"<tr>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td align=\"right\"><b>PATH_1:</b></td>\n<td style=\"text-align: left;\"><input size=\"72\" maxlength=\"72\" class=\"form-control\" name=\"path1\" type=\"text\" value=\"%s\" /></td>\n", config.path[0]);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td align=\"right\"><b>PATH_2:</b></td>\n<td style=\"text-align: left;\"><input size=\"72\" maxlength=\"72\" class=\"form-control\" name=\"path2\" type=\"text\" value=\"%s\" /></td>\n", config.path[1]);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td align=\"right\"><b>PATH_3:</b></td>\n<td style=\"text-align: left;\"><input size=\"72\" maxlength=\"72\" class=\"form-control\" name=\"path3\" type=\"text\" value=\"%s\" /></td>\n", config.path[2]);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td align=\"right\"><b>PATH_4:</b></td>\n<td style=\"text-align: left;\"><input size=\"72\" maxlength=\"72\" class=\"form-control\" name=\"path4\" type=\"text\" value=\"%s\" /></td>\n", config.path[3]);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitPath'  name=\"commitPath\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitPath\"/>\n"
		"</td></tr></table>\n"
		"</form><br /><br />");

#if defined OLED || defined ST7735_160x80
		strcat(html, "<form id='formDisp' method=\"POST\" action='#' enctype='multipart/form-data'>\n");
		// html += "<h2>Display Setting</h2>\n";
		strcat(html,
		"<table>\n"
		"<th colspan=\"2\"><span><b>Display Setting</b></span></th>\n"
		"<tr>\n"
		"<td style=\"text-align: right;\"><b>OLED/TFT Enable</b></td>\n");
		char oledFlageEn[10] = "";
		if (config.oled_enable == true)
			strcpy(oledFlageEn, "checked");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"oledEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", oledFlageEn);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");
		if (config.disp_flip == true)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		strcat(html,
		"<tr>\n"
		"<td style=\"text-align: right;\"><b>Flip Rotate</b></td>\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"dispFlip\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", oledFlageEn);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td style=\"text-align: right;\"><b>TX Display</b></td>\n");
		if (config.tx_display == true)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"txdispEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label><label style=\"vertical-align: bottom;font-size: 8pt;\"> <i>*All TX Packet for display affter filter.</i></label></td>\n", oledFlageEn);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td style=\"text-align: right;\"><b>RX Display</b></td>\n");
		if (config.rx_display == true)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"rxdispEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label><label style=\"vertical-align: bottom;font-size: 8pt;\"> <i>*All RX Packet for display affter filter.</i></label></td>\n", oledFlageEn);
		strcat(html, temp_buffer);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td style=\"text-align: right;\"><b>Head Up</b></td>\n");
		if (config.h_up == true)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"hupEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label><label style=\"vertical-align: bottom;font-size: 8pt;\"> <i>*The compass will rotate in the direction of movement.</i></label></td>\n", oledFlageEn);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td style=\"text-align: right;\"><b>TFT Brightness</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"dispBright\" id=\"dispBright\">\n");
		for (int i = 0; i < 255; i += 25)
		{
			if (config.disp_brightness == i)
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%d</option>\n", i, i);
			}
			else
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%d</option>\n", i, i);
			}
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>\n"
		"</td></tr>\n");

		strcat(html,
		"<tr>\n"
		"<td style=\"text-align: right;\"><b>Popup Delay</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"dispDelay\" id=\"dispDelay\">\n");
		for (int i = 0; i < 16; i += 1)
		{
			if (config.dispDelay == i)
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%d Sec</option>\n", i, i);
			}
			else
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%d Sec</option>\n", i, i);
			}
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>\n"
		"</td></tr>\n"
		"<tr>\n"
		"<td style=\"text-align: right;\"><b>OLED/TFT Sleep</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"oled_timeout\" id=\"oled_timeout\">\n");
		for (int i = 0; i <= 600; i += 30)
		{
			if (config.oled_timeout == i)
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" selected>%d Sec</option>\n", i, i);
			}
			else
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<option value=\"%d\" >%d Sec</option>\n", i, i);
			}
			strcat(html, temp_buffer);
		}
		strcat(html,
		"</select>\n"
		"</td></tr>\n");
		char rfFlageEn[20] = "";
		if (config.dispRF == true)
			strcpy(rfFlageEn, "checked");
		char inetFlageEn[20] = "";
		if (config.dispINET == true)
			strcpy(inetFlageEn, "checked");
		snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td style=\"text-align: right;\"><b>RX Channel</b></td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"dispRF\" value=\"OK\" %s/>RF <input type=\"checkbox\" name=\"dispINET\" value=\"OK\" %s/>Internet </td></tr>\n", rfFlageEn, inetFlageEn);
		strcat(html, temp_buffer);
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Filter DX:</b></td>\n"
		"<td style=\"text-align: left;\"><input type=\"number\" name=\"filterDX\" min=\"0\" max=\"9999\"\n");

		snprintf(temp_buffer, sizeof(temp_buffer), "step=\"1\" value=\"%d\" /> Km.  <label style=\"vertical-align: bottom;font-size: 8pt;\"> <i>*Value 0 is all distant allow.</i></label></td>\n", config.filterDistant);
		strcat(html, temp_buffer);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Filter:</b></td>\n");

		strcat(html,
		"<td align=\"center\">\n"
		"<fieldset id=\"filterDispGrp\">\n"
		"<legend>Filter popup display</legend>\n<table style=\"text-align:unset;border-width:0px;background:unset\">\n"
		"<tr style=\"background:unset;\">");

		// html += "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"dispTNC\" name=\"dispTNC\" type=\"checkbox\" value=\"OK\" " + rfFlageEn + "/>From RF</td>\n";

		// html += "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"dispINET\" name=\"dispINET\" type=\"checkbox\" value=\"OK\" " + inetFlageEn + "/>From INET</td>\n";

		if (config.dispFilter & FILTER_MESSAGE)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"filterMessage\" name=\"filterMessage\" type=\"checkbox\" value=\"OK\" %s/>Message</td>\n", oledFlageEn);
		strcat(html, temp_buffer);
		if (config.dispFilter & FILTER_STATUS)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"filterStatus\" name=\"filterStatus\" type=\"checkbox\" value=\"OK\" %s/>Status</td>\n", oledFlageEn);
		strcat(html, temp_buffer);

		if (config.dispFilter & FILTER_TELEMETRY)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"filterTelemetry\" name=\"filterTelemetry\" type=\"checkbox\" value=\"OK\" %s/>Telemetry</td>\n", oledFlageEn);
		strcat(html, temp_buffer);

		if (config.dispFilter & FILTER_WX)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"filterWeather\" name=\"filterWeather\" type=\"checkbox\" value=\"OK\" %s/>Weather</td>\n", oledFlageEn);
		strcat(html, temp_buffer);

		if (config.dispFilter & FILTER_OBJECT)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"filterObject\" name=\"filterObject\" type=\"checkbox\" value=\"OK\" %s/>Object</td>\n", oledFlageEn);
		strcat(html, temp_buffer);

		if (config.dispFilter & FILTER_ITEM)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		strcat(html, "</tr><tr style=\"background:unset;\"><td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"filterItem\" name=\"filterItem\" type=\"checkbox\" value=\"OK\" ");
		strcat(html, oledFlageEn);
		strcat(html, "/>Item</td>\n");

		if (config.dispFilter & FILTER_QUERY)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"filterQuery\" name=\"filterQuery\" type=\"checkbox\" value=\"OK\" %s/>Query</td>\n", oledFlageEn);
		strcat(html, temp_buffer);

		if (config.dispFilter & FILTER_BUOY)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"filterBuoy\" name=\"filterBuoy\" type=\"checkbox\" value=\"OK\" %s/>Buoy</td>\n", oledFlageEn);
		strcat(html, temp_buffer);

		if (config.dispFilter & FILTER_POSITION)
			strcpy(oledFlageEn, "checked");
		else
			strcpy(oledFlageEn, "");
		snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"border:unset;\"><input class=\"field_checkbox\" id=\"filterPosition\" name=\"filterPosition\" type=\"checkbox\" value=\"OK\" %s/>Position</td>\n", oledFlageEn);
		strcat(html, temp_buffer);

		strcat(html,
		"<td style=\"border:unset;\"></td>\n"
		"</tr></table></fieldset>\n");

		strcat(html,
		"</td></tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitDISP'  name=\"commitDISP\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitDISP\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br />");
#endif

		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("System", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}

void handle_igate(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	bool aprsEn = false;
	bool rf2inetEn = false;
	bool inet2rfEn = false;
	bool posGPS = false;
	bool bcnEN = false;
	bool pos2RF = false;
	bool pos2INET = false;
#ifdef RF2
	bool pos2RF2 = false;
#endif
	bool timeStamp = false;

	if (request->hasArg("commitIGATE"))
	{

		for (int i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "igateEnable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						aprsEn = true;
				}
			}
			if (request->argName(i) == "myCall")
			{
				if (request->arg(i) != "")
				{
					String name = request->arg(i);
					name.trim();
					name.toUpperCase();
					strcpy(config.igate_mycall, name.c_str());
				}
			}
			if (request->argName(i) == "igateObject")
			{
				if (request->arg(i) != "")
				{
					String name = request->arg(i);
					name.trim();
					strcpy(config.igate_object, name.c_str());
				}
				else
				{
					memset(config.igate_object, 0, sizeof(config.igate_object));
				}
			}
			if (request->argName(i) == "mySSID")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.igate_ssid = request->arg(i).toInt();
					if (config.igate_ssid > 15)
						config.igate_ssid = 13;
				}
			}
			if (request->argName(i) == "igatePosInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.igate_interval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "igateSTSInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.igate_sts_interval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "igatePosLat")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.igate_lat = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "igatePosLon")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.igate_lon = request->arg(i).toFloat();
				}
			}
			if (request->argName(i) == "igatePosAlt")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.igate_alt = request->arg(i).toFloat();
				}
			}
			if (request->argName(i) == "igatePosSel")
			{
				if (request->arg(i) != "")
				{
					if (request->arg(i).toInt() == 1)
						posGPS = true;
				}
			}

			if (request->argName(i) == "igateTable")
			{
				if (request->arg(i) != "")
				{
					config.igate_symbol[0] = request->arg(i).charAt(0);
				}
			}
			if (request->argName(i) == "igateSymbol")
			{
				if (request->arg(i) != "")
				{
					config.igate_symbol[1] = request->arg(i).charAt(0);
				}
			}
			if (request->argName(i) == "aprsHost")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.igate_host, request->arg(i).c_str(), sizeof(config.igate_host));
				}
			}
			if (request->argName(i) == "aprsPort")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.aprs_port = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "aprsFilter")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.igate_filter, request->arg(i).c_str(), sizeof(config.igate_filter));
				}
			}
			if (request->argName(i) == "igatePath")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.igate_path = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "igateComment")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.igate_comment, request->arg(i).c_str(), sizeof(config.igate_comment));
				}
				else
				{
					memset(config.igate_comment, 0, sizeof(config.igate_comment));
				}
			}
			if (request->argName(i) == "igateStatus")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.igate_status, request->arg(i).c_str(), sizeof(config.igate_status));
				}
				else
				{
					memset(config.igate_comment, 0, sizeof(config.igate_comment));
				}
			}
			if (request->argName(i) == "texttouse")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.igate_phg, request->arg(i).c_str(), sizeof(config.igate_phg));
				}
			}

			if (request->argName(i) == "rf2inetEnable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						rf2inetEn = true;
				}
			}
			if (request->argName(i) == "inet2rfEnable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						inet2rfEn = true;
				}
			}
			if (request->argName(i) == "igatePos2RF")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2RF = true;
				}
			}
			if (request->argName(i) == "igatePos2INET")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2INET = true;
				}
			}
#ifdef RF2
			if (request->argName(i) == "igatePos2RF2")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2RF2 = true;
				}
			}
#endif
			if (request->argName(i) == "igateBcnEnable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						bcnEN = true;
				}
			}
			if (request->argName(i) == "igateTimeStamp")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						timeStamp = true;
				}
			}
			if (request->argName(i) == "igateTlmInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.igate_tlm_interval = request->arg(i).toInt();
				}
			}

			String arg;
			for (int x = 0; x < 5; x++)
			{
				arg = "sensorCH" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.igate_tlm_sensor[x] = request->arg(i).toInt();
				}
				arg = "param" + String(x);
				if (request->argName(i) == arg)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.igate_tlm_PARM[x], request->arg(i).c_str(), sizeof(config.igate_tlm_PARM[x]));
					}
				}
				arg = "unit" + String(x);
				if (request->argName(i) == arg)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.igate_tlm_UNIT[x], request->arg(i).c_str(), sizeof(config.igate_tlm_UNIT[x]));
					}
				}
				arg = "precision" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.igate_tlm_precision[x] = request->arg(i).toInt();
				}
				arg = "offset" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.igate_tlm_offset[x] = request->arg(i).toFloat();
				}
				for (int y = 0; y < 3; y++)
				{
					arg = "eqns" + String(x) + String((char)(y + 'a'));
					if (request->argName(i) == arg)
					{
						if (isValidNumber(request->arg(i)))
							config.igate_tlm_EQNS[x][y] = request->arg(i).toFloat();
					}
				}
			}
		}

		// waitISRetry = millis() + 10000; // Retry connect 5Sec
		config.igate_en = aprsEn;
		config.rf2inet = rf2inetEn;
		config.inet2rf = inet2rfEn;
		config.igate_gps = posGPS;
		config.igate_bcn = bcnEN;
		config.igate_loc2rf = pos2RF;
		config.igate_loc2inet = pos2INET;
#ifdef RF2
		config.igate_loc2rf2 = pos2RF2;
#endif
		config.igate_timestamp = timeStamp;

		initInterval = true;
		String html;
		if (saveConfiguration("/default.cfg", config))
		{
			html = "Setup completed successfully";
			request->send(200, "text/html", html); // send to someones browser when asked
		}
		else
		{
			html = "Save config failed.";
			request->send(501, "text/html", html); // Not Implemented
		}
		aprsClient.stop();
	}
	else if (request->hasArg("commitIGATEfilter"))
	{
		config.rf2inetFilter = 0;
		config.inet2rfFilter = 0;
		for (int i = 0; i < request->args(); i++)
		{
			// config rf2inet filter
			if (request->argName(i) == "rf2inetFilterMessage")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_MESSAGE;
				}
			}

			if (request->argName(i) == "rf2inetFilterTelemetry")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_TELEMETRY;
				}
			}

			if (request->argName(i) == "rf2inetFilterStatus")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_STATUS;
				}
			}

			if (request->argName(i) == "rf2inetFilterWeather")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_WX;
				}
			}

			if (request->argName(i) == "rf2inetFilterObject")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_OBJECT;
				}
			}

			if (request->argName(i) == "rf2inetFilterItem")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_ITEM;
				}
			}

			if (request->argName(i) == "rf2inetFilterQuery")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_QUERY;
				}
			}
			if (request->argName(i) == "rf2inetFilterBuoy")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_BUOY;
				}
			}
			if (request->argName(i) == "rf2inetFilterPosition")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_POSITION;
				}
			}
			if (request->argName(i) == "rf2inetFilterAll")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.rf2inetFilter |= FILTER_ENABLE_ALL;
				}
			}
			// config inet2rf filter

			if (request->argName(i) == "inet2rfFilterMessage")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.inet2rfFilter |= FILTER_MESSAGE;
				}
			}

			if (request->argName(i) == "inet2rfFilterTelemetry")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.inet2rfFilter |= FILTER_TELEMETRY;
				}
			}

			if (request->argName(i) == "inet2rfFilterStatus")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.inet2rfFilter |= FILTER_STATUS;
				}
			}

			if (request->argName(i) == "inet2rfFilterWeather")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.inet2rfFilter |= FILTER_WX;
				}
			}

			if (request->argName(i) == "inet2rfFilterObject")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.inet2rfFilter |= FILTER_OBJECT;
				}
			}

			if (request->argName(i) == "inet2rfFilterItem")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.inet2rfFilter |= FILTER_ITEM;
				}
			}

			if (request->argName(i) == "inet2rfFilterQuery")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.inet2rfFilter |= FILTER_QUERY;
				}
			}
			if (request->argName(i) == "inet2rfFilterBuoy")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.inet2rfFilter |= FILTER_BUOY;
				}
			}
			if (request->argName(i) == "inet2rfFilterPosition")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						config.inet2rfFilter |= FILTER_POSITION;
				}
			}
		}
		String html;
		if (saveConfiguration("/default.cfg", config))
		{
			html = "Setup completed successfully";
			request->send(200, "text/html", html); // send to someones browser when asked
		}
		else
		{
			html = "Save config failed.";
			request->send(501, "text/html", html); // Not Implemented
		}
	}
	else
	{
		// Allocate initial memory for HTML content
		char tempHtml[500];						  // Temporary buffer for small HTML snippets
		char *html = allocateStringMemory(32768); // Start with 8KB buffer
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return;
		}
		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n");
		// strcat(html, "document.getElementById(\"submitIGATE\").disabled=true;\n");
		strcat(html,
		"if(e.currentTarget.id===\"formIgate\") document.getElementById(\"submitIGATE\").disabled=true;\n"
		"if(e.currentTarget.id===\"formIgateFilter\") document.getElementById(\"submitIGATEfilter\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/igate',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"</script>\n<script type=\"text/javascript\">\n");

		strcat(html,
		"function openWindowSymbol() {\n"
		"var i, l, options = [{\n"
		"value: 'first',\n"
		"text: 'First'\n"
		"}, {\n"
		"value: 'second',\n"
		"text: 'Second'\n"
		"}],\n"
		"newWindow = window.open(\"/symbol\", null, \"height=400,width=400,status=no,toolbar=no,menubar=no,location=no\");\n"
		"}\n");

		strcat(html,
		"function setValue(symbol,table) {\n"
		"document.getElementById('igateSymbol').value = String.fromCharCode(symbol);\n"
		"if(table==1){\n document.getElementById('igateTable').value='/';\n"
		"}else if(table==2){\n document.getElementById('igateTable').value='\\\\';\n}\n"
		"document.getElementById('igateImgSymbol').src = \"http://aprs.nakhonthai.net/symbols/icons/\"+symbol.toString()+'-'+table.toString()+'.png';\n"
		"\n}\n"
		"function calculatePHGR(){document.forms.formIgate.texttouse.value=\"PHG\"+calcPower(document.forms.formIgate.power.value)+calcHeight(document.forms.formIgate.haat.value)+calcGain(document.forms.formIgate.gain.value)+calcDirection(document.forms.formIgate.direction.selectedIndex)}function Log2(e){return Math.log(e)/Math.log(2)}function calcPerHour(e){return e<10?e:String.fromCharCode(65+(e-10))}function calcHeight(e){return String.fromCharCode(48+Math.round(Log2(e/10),0))}function calcPower(e){if(e<1)return 0;if(e>=1&&e<4)return 1;if(e>=4&&e<9)return 2;if(e>=9&&e<16)return 3;if(e>=16&&e<25)return 4;if(e>=25&&e<36)return 5;if(e>=36&&e<49)return 6;if(e>=49&&e<64)return 7;if(e>=64&&e<81)return 8;if(e>=81)return 9}function calcDirection(e){if(e==\"0\")return\"0\";if(e==\"1\")return\"1\";if(e==\"2\")return\"2\";if(e==\"3\")return\"3\";if(e==\"4\")return\"4\";if(e==\"5\")return\"5\";if(e==\"6\")return\"6\";if(e==\"7\")return\"7\";if(e==\"8\")return\"8\"}function calcGain(e){return e>9?\"9\":e<0?\"0\":Math.round(e,0)}\n"
		"function onRF2INETCheck() {\n"
		"if (document.querySelector('#rf2inetEnable').checked) {\n");
		// Checkbox has been checked
		strcat(html,
		"document.getElementById(\"rf2inetFilterGrp\").disabled=false;\n"
		"} else {\n");
		// Checkbox has been unchecked
		strcat(html,
		"document.getElementById(\"rf2inetFilterGrp\").disabled=true;\n"
		"}\n}\n"
		"function onINET2RFCheck() {\n"
		"if (document.querySelector('#inet2rfEnable').checked) {\n");
		// Checkbox has been checked
		strcat(html,
		"document.getElementById(\"inet2rfFilterGrp\").disabled=false;\n"
		"} else {\n");
		// Checkbox has been unchecked
		strcat(html,
		"document.getElementById(\"inet2rfFilterGrp\").disabled=true;\n"
		"}\n}\n"
		"function onIgatePosSel() {\n"
		"var gps = document.querySelector('input[name=\"igatePosSel\"][value=\"1\"]').checked;\n"
		"setGrpDisabled('igateFixLatRow', gps);\n"
		"setGrpDisabled('igateFixLonRow', gps);\n"
		"setGrpDisabled('igateFixAltRow', gps);\n"
		"}\n");

		strcat(html,
		"function selPrecision(idx) {\n"
		"var x=0;\n"
		"x = document.getElementsByName(\"precision\"+idx)[0].value;\n"
		"document.getElementsByName(\"eqns\"+idx+\"b\")[0].value=1/Math.pow(10,x);\n"
		"}\n"
		"function selOffset(idx) {\n"
		"var x=0;\n"
		"x = document.getElementsByName(\"offset\"+idx)[0].value;\n"
		"document.getElementsByName(\"eqns\"+idx+\"c\")[0].value=x*(-1);\n"
		"}\n"
		"</script>\n");
		delay(1);
		/************************ IGATE Mode **************************/
		strcat(html, "<form id='formIgate' method=\"POST\" action='#' enctype='multipart/form-data'>\n");
		// strcat(html, "<h2>[IGATE] Internet Gateway Mode</h2>\n");
		strcat(html, "<table>\n");
		// strcat(html, "<tr>\n");
		// strcat(html, "<th width=\"200\"><span><b>Setting</b></span></th>\n");
		// strcat(html, "<th><span><b>Value</b></span></th>\n");
		// strcat(html, "</tr>\n");
		strcat(html,
		"<th colspan=\"2\"><span><b>[IGATE] Internet Gateway Mode</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Enable:</b></td>\n");
		char igateEnFlag[10] = "";
		if (config.igate_en)
			strcpy(igateEnFlag, "checked");
		else
			strcpy(igateEnFlag, "");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"igateEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", igateEnFlag);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station Callsign:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"7\" size=\"6\" id=\"myCall\" name=\"myCall\" type=\"text\" value=\"%s\" /></td>\n", config.igate_mycall);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station SSID:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"mySSID\" id=\"mySSID\">\n");
		for (uint8_t ssid = 0; ssid <= 15; ssid++)
		{
			if (config.igate_ssid == ssid)
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%d</option>\n", ssid, ssid);
			}
			else
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%d</option>\n", ssid, ssid);
			}
			strcat(html, tempHtml);
		}
		strcat(html,
		"</select></td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station Symbol:</b></td>\n");
		const char *table = "1";
		if (config.igate_symbol[0] == 47)
			table = "1";
		if (config.igate_symbol[0] == 92)
			table = "2";
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Table:<input maxlength=\"1\" size=\"1\" id=\"igateTable\" name=\"igateTable\" type=\"text\" value=\"%c\" style=\"background-color: rgb(97, 239, 170);\" /> Symbol:<input maxlength=\"1\" size=\"1\" id=\"igateSymbol\" name=\"igateSymbol\" type=\"text\" value=\"%c\" style=\"background-color: rgb(97, 239, 170);\" /> <img border=\"1\" style=\"vertical-align: middle;\" id=\"igateImgSymbol\" onclick=\"openWindowSymbol();\" src=\"http://aprs.nakhonthai.net/symbols/icons/%d-%s.png\"> <i>*Click icon for select symbol</i></td>\n",
				 config.igate_symbol[0], config.igate_symbol[1], (int)config.igate_symbol[1], table);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Item/Obj Name:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"9\" size=\"9\" id=\"igateObject\" name=\"igateObject\" type=\"text\" value=\"%s\" /><i> *If not used, leave it blank.In use 3-9 charactor</i></td>\n", config.igate_object);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>PATH:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"igatePath\" id=\"igatePath\">\n");
		for (uint8_t pthIdx = 0; pthIdx < PATH_LEN; pthIdx++)
		{
			if (config.igate_path == pthIdx)
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
			}
			else
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
			}
			strcat(html, tempHtml);
		}
		strcat(html, "</select></td>\n");
		// strcat(html, "<td style=\"text-align: left;\"><input maxlength=\"72\" size=\"72\" id=\"igatePath\" name=\"igatePath\" type=\"text\" value=\"" + String(config.igate_path) + "\" /></td>\n");
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Server Host:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"20\" size=\"20\" id=\"aprsHost\" name=\"aprsHost\" type=\"text\" value=\"%s\" /> *APRS-IS by T2THAI at <a href=\"http://aprs.nakhonthai.net:14501\" target=\"_t2thai\">aprs.nakhonthai.net:14580</a>,CBAPRS at <a href=\"http://aprs.nakhonthai.net:24501\" target=\"_t2thai\">aprs.nakhonthai.net:24580</a></td>\n", config.igate_host);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Server Port:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input min=\"1\" max=\"65535\" step=\"1\" id=\"aprsPort\" name=\"aprsPort\" type=\"number\" value=\"%d\" /> *AMPR Host at <a href=\"http://aprs.hs5tqa.ampr.org:14501\" target=\"_t2thai\">aprs.hs5tqa.ampr.org:14580</a></td>\n", config.aprs_port);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Server Filter:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"30\" size=\"30\" id=\"aprsFilter\" name=\"aprsFilter\" type=\"text\" value=\"%s\" /> *Filter: <a target=\"_blank\" href=\"http://www.aprs-is.net/javAPRSFilter.aspx\">http://www.aprs-is.net/javAPRSFilter.aspx</a></td>\n", config.igate_filter);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Text Comment:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"25\" size=\"30\" id=\"igateComment\" name=\"igateComment\" type=\"text\" value=\"%s\" /></td>\n", config.igate_comment);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Text Status:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"50\" size=\"60\" id=\"igateStatus\" name=\"igateStatus\" type=\"text\" value=\"%s\" />  Interval:<input min=\"0\" max=\"3600\" step=\"1\" name=\"igateSTSInv\" type=\"number\" value=\"%d\" />Sec.</td>\n", config.igate_status, config.igate_sts_interval);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n");

		char rf2inetFlag[10];
		if (config.rf2inet)
			strcpy(rf2inetFlag, "checked");
		else
			strcpy(rf2inetFlag, "");
		snprintf(tempHtml, sizeof(tempHtml), "<td align=\"right\"><b>RF2INET:</b></td>\n<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" id=\"rf2inetEnable\" name=\"rf2inetEnable\" onclick=\"onRF2INETCheck()\" value=\"OK\" %s><span class=\"slider round\"></span></label><label style=\"vertical-align: bottom;font-size: 8pt;\"><i> *Switch RF to Internet gateway</i></label></td>\n", rf2inetFlag);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n");
		char inet2rfEnFlag[10];
		if (config.inet2rf)
			strcpy(inet2rfEnFlag, "checked");
		else
			strcpy(inet2rfEnFlag, "");
		snprintf(tempHtml, sizeof(tempHtml), "<td align=\"right\"><b>INET2RF:</b></td>\n<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" id=\"inet2rfEnable\" name=\"inet2rfEnable\" onclick=\"onINET2RFCheck()\" value=\"OK\" %s><span class=\"slider round\"></span></label><label style=\"vertical-align: bottom;font-size: 8pt;\"><i> *Switch Internet to RF gateway</i></label></td>\n", inet2rfEnFlag);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n");
		const char *timeStampFlag = config.igate_timestamp ? "checked" : "";
		snprintf(tempHtml, sizeof(tempHtml), "<td align=\"right\"><b>Time Stamp:</b></td>\n<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"igateTimeStamp\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", timeStampFlag);
		strcat(html, tempHtml);
		strcat(html, "</tr>\n<tr>");

		strcat(html,
		"<td align=\"right\"><b>POSITION:</b></td>\n"
		"<td align=\"center\">\n"
		"<table>");
		const char *igateBcnEnFlag = config.igate_bcn ? "checked" : "";
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Beacon:</td><td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"igateBcnEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label><label style=\"vertical-align: bottom;font-size: 8pt;\">  Interval:<input min=\"0\" max=\"3600\" step=\"1\" id=\"igatePosInv\" name=\"igatePosInv\" type=\"number\" value=\"%d\" />Sec.</label></td></tr>", igateBcnEnFlag, config.igate_interval);
		strcat(html, tempHtml);
		const char *igatePosFixFlag = config.igate_gps ? "" : "checked=\"checked\"";
		const char *igatePosGPSFlag = config.igate_gps ? "checked=\"checked\"" : "";
		const char *igatePos2RFFlag = config.igate_loc2rf ? "checked" : "";
		const char *igatePos2INETFlag = config.igate_loc2inet ? "checked" : "";
		const char *igateFixRowDis = config.igate_gps ? " disabled" : "";

		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Location:</td><td style=\"text-align: left;\"><input type=\"radio\" name=\"igatePosSel\" value=\"0\" onclick=\"onIgatePosSel()\" %s/>Fix <input type=\"radio\" name=\"igatePosSel\" value=\"1\" onclick=\"onIgatePosSel()\" %s/>GPS </td></tr>\n", igatePosFixFlag, igatePosGPSFlag);
		strcat(html, tempHtml);

#ifdef RF2
		const char *igatePos2RF2Flag = config.igate_loc2rf2 ? "checked" : "";
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">TX Channel:</td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"igatePos2RF\" value=\"OK\" %s/>RF1 <input type=\"checkbox\" name=\"igatePos2RF2\" value=\"OK\" %s/>RF2 <input type=\"checkbox\" name=\"igatePos2INET\" value=\"OK\" %s/>Internet </td></tr>\n", igatePos2RFFlag, igatePos2RF2Flag, igatePos2INETFlag);
#else
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">TX Channel:</td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"igatePos2RF\" value=\"OK\" %s/>RF <input type=\"checkbox\" name=\"igatePos2INET\" value=\"OK\" %s/>Internet </td></tr>\n", igatePos2RFFlag, igatePos2INETFlag);
#endif
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"igateFixLatRow\"><td style=\"text-align: right;\">Latitude:</td><td style=\"text-align: left;\"><input min=\"-90\" max=\"90\" step=\"0.00001\" id=\"igatePosLat\" name=\"igatePosLat\" type=\"number\" value=\"%.5f\"%s />degrees (positive for North, negative for South)</td></tr>\n", config.igate_lat, igateFixRowDis);
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"igateFixLonRow\"><td style=\"text-align: right;\">Longitude:</td><td style=\"text-align: left;\"><input min=\"-180\" max=\"180\" step=\"0.00001\" id=\"igatePosLon\" name=\"igatePosLon\" type=\"number\" value=\"%.5f\"%s />degrees (positive for East, negative for West)</td></tr>\n", config.igate_lon, igateFixRowDis);
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"igateFixAltRow\"><td style=\"text-align: right;\">Altitude:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"10000\" step=\"0.1\" id=\"igatePosAlt\" name=\"igatePosAlt\" type=\"number\" value=\"%.2f\"%s /> meter. *Value 0 is not send height</td></tr>\n", config.igate_alt, igateFixRowDis);
		strcat(html, tempHtml);

		strcat(html,
		"</table></td>"
		"</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>PHG:</b></td>\n"
		"<td align=\"center\">\n"
		"<table>"
		"<tr>\n"
		"<td align=\"right\">Radio TX Power</td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"power\" id=\"power\">\n"
		"<option value=\"1\" selected>1</option>\n"
		"<option value=\"5\">5</option>\n"
		"<option value=\"10\">10</option>\n"
		"<option value=\"15\">15</option>\n"
		"<option value=\"25\">25</option>\n"
		"<option value=\"35\">35</option>\n"
		"<option value=\"50\">50</option>\n"
		"<option value=\"65\">65</option>\n"
		"<option value=\"80\">80</option>\n"
		"</select> Watts</td>\n"
		"</tr>\n"
		"<tr><td style=\"text-align: right;\">Antenna Gain</td><td style=\"text-align: left;\"><input size=\"3\" min=\"0\" max=\"100\" step=\"0.1\" id=\"gain\" name=\"gain\" type=\"number\" value=\"6\" /> dBi</td></tr>\n"
		"<tr>\n"
		"<td align=\"right\">Height</td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"haat\" id=\"haat\">\n");
		int k = 10;
		for (uint8_t w = 0; w < 10; w++)
		{
			char *temp_opt = allocateStringMemory(256);
			if (temp_opt)
			{
				if (w == 0)
				{
					snprintf(temp_opt, 256, "<option value=\"%d\" selected>%d</option>\n", k, k);
				}
				else
				{
					snprintf(temp_opt, 256, "<option value=\"%d\">%d</option>\n", k, k);
				}
				strcat(html, temp_opt);
				free(temp_opt);
			}
			k += k;
		}
		strcat(html,
		"</select> Feet</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\">Antenna/Direction</td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"direction\" id=\"direction\">\n"
		"<option>Omni</option><option>NE</option><option>E</option><option>SE</option><option>S</option><option>SW</option><option>W</option><option>NW</option><option>N</option>\n"
		"</select></td>\n"
		"</tr>\n");

		snprintf(tempHtml, sizeof(tempHtml), "<tr><td align=\"right\"><b>PHG Text</b></td><td align=\"left\"><input name=\"texttouse\" type=\"text\" size=\"6\" style=\"background-color: rgb(97, 239, 170);\" value=\"%s\"/> <input type=\"button\" value=\"Calculate PHG\" onclick=\"javascript:calculatePHGR()\" /></td></tr>\n", config.igate_phg);
		strcat(html, tempHtml);
		strcat(html,
		"</table></td>"
		"</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Telemetry:</b><br />(v=0->8280)</td>\n"
		"<td align=\"center\"><table>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Interval:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"1000\" step=\"1\" id=\"igateTlmInv\" name=\"igateTlmInv\" type=\"number\" value=\"%d\" /> *Number of packets interval,<i>Example: 0 not send,1 send every packet</i></label></td></tr>", config.igate_tlm_interval);
		strcat(html, tempHtml);
		for (int ax = 0; ax < 5; ax++)
		{
			snprintf(tempHtml, sizeof(tempHtml), "<tr><td align=\"right\"><b>CH A%d:</b></td>\n", ax + 1);
			strcat(html, tempHtml);

			strcat(html,
		"<td align=\"center\">\n"
		"<table>");

			strcat(html,
		"<tr><td style=\"text-align: right;\">Sensor:</td>\n"
		"<td style=\"text-align: left;\">CH: ");

			snprintf(tempHtml, sizeof(tempHtml), "<select name=\"sensorCH%d\" id=\"sensorCH%d\">\n", ax, ax);
			strcat(html, tempHtml);

			for (uint8_t idx = 0; idx < 11; idx++)
			{
				if (idx == 0)
				{
					if (config.igate_tlm_sensor[ax] == idx)
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>NONE</option>\n", idx);
					}
					else
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">NONE</option>\n", idx);
					}
				}
				else
				{
					if (config.igate_tlm_sensor[ax] == idx)
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>SENSOR#%d</option>\n", idx, idx);
					}
					else
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">SENSOR#%d</option>\n", idx, idx);
					}
				}
				strcat(html, tempHtml);
			}
			strcat(html, "</select></td>\n");

			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Name: <input maxlength=\"10\" size=\"8\" name=\"param%d\" type=\"text\" value=\"%s\" /></td>\n", ax, config.igate_tlm_PARM[ax]);
			strcat(html, tempHtml);

			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Unit: <input maxlength=\"8\" size=\"5\" name=\"unit%d\" type=\"text\" value=\"%s\" /></td>\n", ax, config.igate_tlm_UNIT[ax]);
			strcat(html, tempHtml);

			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Precision: <input min=\"0\" max=\"5\" step=\"1\" type=\"number\" style=\"width: 2em\" name=\"precision%d\" type=\"text\" value=\"%d\" onchange=\"selPrecision(%d)\"/></td></tr>\n", ax, config.igate_tlm_precision[ax], ax);
			strcat(html, tempHtml);

			snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">EQNS:</td><td colspan=\"3\" style=\"text-align: left;\">a:<input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" name=\"eqns%da\" type=\"number\" value=\"%.5f\" />  b:<input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" name=\"eqns%db\" type=\"number\" value=\"%.5f\" /> c:<input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" name=\"eqns%dc\" type=\"number\" value=\"%.5f\" /> (av<sup>2</sup>+bv+c) </td>\n",
					 ax, config.igate_tlm_EQNS[ax][0], ax, config.igate_tlm_EQNS[ax][1], ax, config.igate_tlm_EQNS[ax][2]);
			strcat(html, tempHtml);

			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Offset: <input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" type=\"number\" name=\"offset%d\" type=\"text\" value=\"%.5f\" onchange=\"selOffset(%d)\"/></td></tr>\n", ax, config.igate_tlm_offset[ax], ax);
			strcat(html, tempHtml);

			strcat(html,
		"</table></td>"
		"</tr>\n");
		}
		strcat(html, "</table></td></tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitIGATE'  name=\"commitIGATE\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitIGATE\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br /><br />");

		strcat(html,
		"<form id='formIgateFilter' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>[IGATE] Filter</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>RF2INET Filter:</b></td>\n");

		strcat(html, "<td align=\"center\">\n");
		if (config.rf2inet)
			strcat(html, "<fieldset id=\"rf2inetFilterGrp\">\n");
		else
			strcat(html, "<fieldset id=\"rf2inetFilterGrp\" disabled>\n");
		strcat(html,
		"<legend>Filter RF to Internet</legend>\n<table style=\"text-align:unset;border-width:0px;background:unset\">"
		"<tr style=\"background:unset;\">");

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterMessage\" type=\"checkbox\" value=\"OK\" %s/>Message</td>\n",
				 (config.rf2inetFilter & FILTER_MESSAGE) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterStatus\" type=\"checkbox\" value=\"OK\" %s/>Status</td>\n",
				 (config.rf2inetFilter & FILTER_STATUS) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterTelemetry\" type=\"checkbox\" value=\"OK\" %s/>Telemetry</td>\n",
				 (config.rf2inetFilter & FILTER_TELEMETRY) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterWeather\" type=\"checkbox\" value=\"OK\" %s/>Weather</td>\n",
				 (config.rf2inetFilter & FILTER_WX) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterObject\" type=\"checkbox\" value=\"OK\" %s/>Object</td>\n",
				 (config.rf2inetFilter & FILTER_OBJECT) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "</tr><tr style=\"background:unset;\"><td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterItem\" type=\"checkbox\" value=\"OK\" %s/>Item</td>\n",
				 (config.rf2inetFilter & FILTER_ITEM) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterQuery\" type=\"checkbox\" value=\"OK\" %s/>Query</td>\n",
				 (config.rf2inetFilter & FILTER_QUERY) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterBuoy\" type=\"checkbox\" value=\"OK\" %s/>Buoy</td>\n",
				 (config.rf2inetFilter & FILTER_BUOY) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterPosition\" type=\"checkbox\" value=\"OK\" %s/>Position</td>\n",
				 (config.rf2inetFilter & FILTER_POSITION) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"rf2inetFilterAll\" type=\"checkbox\" value=\"OK\" %s/>ALL</td>\n",
				 (config.rf2inetFilter & FILTER_ENABLE_ALL) ? "checked" : "");
		strcat(html, tempHtml);

		strcat(html,
		"<td style=\"border:unset;\"></td>"
		"</tr></table></fieldset>\n"
		"</td></tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>INET2RF Filter:</b></td>\n");

		strcat(html, "<td align=\"center\">\n");
		if (config.inet2rf)
			strcat(html, "<fieldset id=\"inet2rfFilterGrp\">\n");
		else
			strcat(html, "<fieldset id=\"inet2rfFilterGrp\" disabled>\n");
		strcat(html,
		"<legend>Filter Internet to RF</legend>\n<table style=\"text-align:unset;border-width:0px;background:unset\">"
		"<tr style=\"background:unset;\">");

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"inet2rfFilterMessage\" type=\"checkbox\" value=\"OK\" %s/>Message</td>\n",
				 (config.inet2rfFilter & FILTER_MESSAGE) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"inet2rfFilterStatus\" type=\"checkbox\" value=\"OK\" %s/>Status</td>\n",
				 (config.inet2rfFilter & FILTER_STATUS) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"inet2rfFilterTelemetry\" type=\"checkbox\" value=\"OK\" %s/>Telemetry</td>\n",
				 (config.inet2rfFilter & FILTER_TELEMETRY) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"inet2rfFilterWeather\" type=\"checkbox\" value=\"OK\" %s/>Weather</td>\n",
				 (config.inet2rfFilter & FILTER_WX) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"inet2rfFilterObject\" type=\"checkbox\" value=\"OK\" %s/>Object</td>\n",
				 (config.inet2rfFilter & FILTER_OBJECT) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "</tr><tr style=\"background:unset;\"><td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"inet2rfFilterItem\" type=\"checkbox\" value=\"OK\" %s/>Item</td>\n",
				 (config.inet2rfFilter & FILTER_ITEM) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"inet2rfFilterQuery\" type=\"checkbox\" value=\"OK\" %s/>Query</td>\n",
				 (config.inet2rfFilter & FILTER_QUERY) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"inet2rfFilterBuoy\" type=\"checkbox\" value=\"OK\" %s/>Buoy</td>\n",
				 (config.inet2rfFilter & FILTER_BUOY) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"inet2rfFilterPosition\" type=\"checkbox\" value=\"OK\" %s/>Position</td>\n",
				 (config.inet2rfFilter & FILTER_POSITION) ? "checked" : "");
		strcat(html, tempHtml);

		strcat(html,
		"<td style=\"border:unset;\"></td>"
		"</tr></table></fieldset>\n"
		"</td></tr>\n");

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitIGATEfilter'  name=\"commitIGATEfilter\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitIGATEfilter\"/>\n"
		"</td></tr></table><br />\n"
		"</form>\n"
		"<script type=\"text/javascript\">onIgatePosSel();</script><br />");

		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("IGATE", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}

void handle_digi(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	bool digiEn = false;
	bool digiAuto = false;
	bool posGPS = false;
	bool bcnEN = false;
	bool pos2RF = false;
	bool pos2INET = false;
#ifdef RF2
	bool pos2RF2 = false;
#endif
	bool timeStamp = false;

	if (request->hasArg("commitDIGI"))
	{
		config.digiFilter = 0;
		for (int i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "digiEnable")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						digiEn = true;
				}
			}
			if (request->argName(i) == "digiAuto")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						digiAuto = true;
				}
			}
			if (request->argName(i) == "myCall")
			{
				if (request->arg(i) != "")
				{
					String name = request->arg(i);
					name.trim();
					name.toUpperCase();
					strcpy(config.digi_mycall, name.c_str());
				}
			}
			if (request->argName(i) == "mySSID")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.digi_ssid = request->arg(i).toInt();
					if (config.digi_ssid > 15)
						config.digi_ssid = 3;
				}
			}
			if (request->argName(i) == "digiDelay")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.digi_delay = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "digiPosInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.digi_interval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "digiSTSInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.digi_sts_interval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "digiPosLat")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.digi_lat = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "digiPosLon")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.digi_lon = request->arg(i).toFloat();
				}
			}
			if (request->argName(i) == "digiPosAlt")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.digi_alt = request->arg(i).toFloat();
				}
			}
			if (request->argName(i) == "digiPosSel")
			{
				if (request->arg(i) != "")
				{
					if (request->arg(i).toInt() == 1)
						posGPS = true;
				}
			}

			if (request->argName(i) == "digiTable")
			{
				if (request->arg(i) != "")
				{
					config.digi_symbol[0] = request->arg(i).charAt(0);
				}
			}
			if (request->argName(i) == "digiSymbol")
			{
				if (request->arg(i) != "")
				{
					config.digi_symbol[1] = request->arg(i).charAt(0);
				}
			}
			if (request->argName(i) == "digiPath")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.digi_path = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "digiComment")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.digi_comment, request->arg(i).c_str(), sizeof(config.digi_comment));
				}
				else
				{
					memset(config.digi_comment, 0, sizeof(config.digi_comment));
				}
			}
			if (request->argName(i) == "texttouse")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.digi_phg, request->arg(i).c_str(), sizeof(config.digi_phg));
				}
			}
			if (request->argName(i) == "digiStatus")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.digi_status, request->arg(i).c_str(), sizeof(config.digi_status));
				}
			}
			if (request->argName(i) == "digiPos2RF")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						pos2RF = true;
				}
			}
			if (request->argName(i) == "digiPos2INET")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						pos2INET = true;
				}
			}
#ifdef RF2
			if (request->argName(i) == "digiPos2RF2")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						pos2RF2 = true;
				}
			}
#endif
			if (request->argName(i) == "digiBcnEnable")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						bcnEN = true;
				}
			}
			// Filter
			if (request->argName(i) == "FilterMessage")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.digiFilter |= FILTER_MESSAGE;
				}
			}

			if (request->argName(i) == "FilterTelemetry")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.digiFilter |= FILTER_TELEMETRY;
				}
			}

			if (request->argName(i) == "FilterStatus")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.digiFilter |= FILTER_STATUS;
				}
			}

			if (request->argName(i) == "FilterWeather")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.digiFilter |= FILTER_WX;
				}
			}

			if (request->argName(i) == "FilterObject")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.digiFilter |= FILTER_OBJECT;
				}
			}

			if (request->argName(i) == "FilterItem")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.digiFilter |= FILTER_ITEM;
				}
			}

			if (request->argName(i) == "FilterQuery")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.digiFilter |= FILTER_QUERY;
				}
			}
			if (request->argName(i) == "FilterBuoy")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.digiFilter |= FILTER_BUOY;
				}
			}
			if (request->argName(i) == "FilterPosition")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						config.digiFilter |= FILTER_POSITION;
				}
			}
			if (request->argName(i) == "digiTimeStamp")
			{
				if (request->arg(i) != "")
				{
					if (strcmp(request->arg(i).c_str(), "OK") == 0)
						timeStamp = true;
				}
			}
			if (request->argName(i) == "digiTlmInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.digi_tlm_interval = request->arg(i).toInt();
				}
			}

			for (int x = 0; x < 5; x++)
			{
				{
					char *arg = allocateStringMemory(32);
					if (arg)
					{
						snprintf(arg, 32, "sensorCH%d", x);
						if (request->argName(i) == String(arg))
						{
							if (isValidNumber(request->arg(i)))
								config.digi_tlm_sensor[x] = request->arg(i).toInt();
						}
						free(arg);
					}
				}
				{
					char *arg = allocateStringMemory(32);
					if (arg)
					{
						snprintf(arg, 32, "param%d", x);
						if (request->argName(i) == String(arg))
						{
							if (request->arg(i) != "")
							{
								strlcpy(config.digi_tlm_PARM[x], request->arg(i).c_str(), sizeof(config.digi_tlm_PARM[x]));
							}
						}
						free(arg);
					}
				}
				{
					char *arg = allocateStringMemory(32);
					if (arg)
					{
						snprintf(arg, 32, "unit%d", x);
						if (request->argName(i) == String(arg))
						{
							if (request->arg(i) != "")
							{
								strlcpy(config.digi_tlm_UNIT[x], request->arg(i).c_str(), sizeof(config.digi_tlm_UNIT[x]));
							}
						}
						free(arg);
					}
				}
				{
					char *arg = allocateStringMemory(32);
					if (arg)
					{
						snprintf(arg, 32, "precision%d", x);
						if (request->argName(i) == String(arg))
						{
							if (isValidNumber(request->arg(i)))
								config.digi_tlm_precision[x] = request->arg(i).toInt();
						}
						free(arg);
					}
				}
				{
					char *arg = allocateStringMemory(32);
					if (arg)
					{
						snprintf(arg, 32, "offset%d", x);
						if (request->argName(i) == String(arg))
						{
							if (isValidNumber(request->arg(i)))
								config.digi_tlm_offset[x] = request->arg(i).toFloat();
						}
						free(arg);
					}
				}
				for (int y = 0; y < 3; y++)
				{
					{
						char *arg = allocateStringMemory(32);
						if (arg)
						{
							snprintf(arg, 32, "eqns%d%c", x, (char)(y + 'a'));
							if (request->argName(i) == String(arg))
							{
								if (isValidNumber(request->arg(i)))
									config.digi_tlm_EQNS[x][y] = request->arg(i).toFloat();
							}
							free(arg);
						}
					}
				}
			}
		}
		config.digi_en = digiEn;
		config.digi_auto = digiAuto;
		config.digi_gps = posGPS;
		config.digi_bcn = bcnEN;
		config.digi_loc2rf = pos2RF;
		config.digi_loc2inet = pos2INET;
#ifdef RF2
		config.digi_loc2rf2 = pos2RF2;
#endif
		config.digi_timestamp = timeStamp;

		initInterval = true;
		saveConfig(request);
	}
	else
	{
		// Allocate initial memory for HTML content
		char *html = allocateStringMemory(24576); // ~19KB page + headroom
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return;
		}
		char tempHtml[512];
		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"document.getElementById(\"submitDIGI\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/digi',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"</script>\n<script type=\"text/javascript\">\n"
		"function openWindowSymbol() {\n"
		"var i, l, options = [{\n"
		"value: 'first',\n"
		"text: 'First'\n"
		"}, {\n"
		"value: 'second',\n"
		"text: 'Second'\n"
		"}],\n"
		"newWindow = window.open(\"/symbol\", null, \"height=400,width=400,status=no,toolbar=no,menubar=no,titlebar=no,location=no\");\n"
		"}\n");

		strcat(html,
		"function setValue(symbol,table) {\n"
		"document.getElementById('digiSymbol').value = String.fromCharCode(symbol);\n"
		"if(table==1){\n document.getElementById('digiTable').value='/';\n"
		"}else if(table==2){\n document.getElementById('digiTable').value='\\\\';\n}\n"
		"document.getElementById('digiImgSymbol').src = \"http://aprs.nakhonthai.net/symbols/icons/\"+symbol.toString()+'-'+table.toString()+'.png';\n"
		"\n}\n"
		"function calculatePHGR(){document.forms.formDIGI.texttouse.value=\"PHG\"+calcPower(document.forms.formDIGI.power.value)+calcHeight(document.forms.formDIGI.haat.value)+calcGain(document.forms.formDIGI.gain.value)+calcDirection(document.forms.formDIGI.direction.selectedIndex)}function Log2(e){return Math.log(e)/Math.log(2)}function calcPerHour(e){return e<10?e:String.fromCharCode(65+(e-10))}function calcHeight(e){return String.fromCharCode(48+Math.round(Log2(e/10),0))}function calcPower(e){if(e<1)return 0;if(e>=1&&e<4)return 1;if(e>=4&&e<9)return 2;if(e>=9&&e<16)return 3;if(e>=16&&e<25)return 4;if(e>=25&&e<36)return 5;if(e>=36&&e<49)return 6;if(e>=49&&e<64)return 7;if(e>=64&&e<81)return 8;if(e>=81)return 9}function calcDirection(e){if(e==\"0\")return\"0\";if(e==\"1\")return\"1\";if(e==\"2\")return\"2\";if(e==\"3\")return\"3\";if(e==\"4\")return\"4\";if(e==\"5\")return\"5\";if(e==\"6\")return\"6\";if(e==\"7\")return\"7\";if(e==\"8\")return\"8\"}function calcGain(e){return e>9?\"9\":e<0?\"0\":Math.round(e,0)}\n"
		"function selPrecision(idx) {\n"
		"var x=0;\n"
		"x = document.getElementsByName(\"precision\"+idx)[0].value;\n"
		"document.getElementsByName(\"eqns\"+idx+\"b\")[0].value=1/Math.pow(10,x);\n"
		"}\n"
		"function selOffset(idx) {\n"
		"var x=0;\n"
		"x = document.getElementsByName(\"offset\"+idx)[0].value;\n"
		"document.getElementsByName(\"eqns\"+idx+\"c\")[0].value=x*(-1);\n"
		"}\n"
		"function onDigiPosSel() {\n"
		"var gps = document.querySelector('input[name=\"digiPosSel\"][value=\"1\"]').checked;\n"
		"setGrpDisabled('digiFixLatRow', gps);\n"
		"setGrpDisabled('digiFixLonRow', gps);\n"
		"setGrpDisabled('digiFixAltRow', gps);\n"
		"}\n"
		"</script>\n");

		/************************ DIGI Mode **************************/
		strcat(html, "<form id='formDIGI' method=\"POST\" action='#' enctype='multipart/form-data'>\n");
		// strcat(html, "<h2>[DIGI] Digital Repeater Mode</h2>\n");
		strcat(html, "<table>\n");
		// strcat(html, "<tr>\n");
		// strcat(html, "<th width=\"200\"><span><b>Setting</b></span></th>\n");
		// strcat(html, "<th><span><b>Value</b></span></th>\n");
		// strcat(html, "</tr>\n");
		strcat(html,
		"<th colspan=\"2\"><span><b>[DIGI] Digital Repeater Mode</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Enable:</b></td>\n");
		char digiFlag[10] = "";
		if (config.digi_en)
			strcpy(digiFlag, "checked");
		else
			strcpy(digiFlag, "");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"digiEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", digiFlag);
		strcat(html, tempHtml);

		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Auto Enable:</b></td>\n");

		if (config.digi_auto)
			strcpy(digiFlag, "checked");
		else
			strcpy(digiFlag, "");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"digiAuto\" value=\"OK\" %s><span class=\"slider round\"></span></label> <i>*Automatic enable when APRS-IS disconnected</i></td>\n", digiFlag);
		strcat(html, tempHtml);

		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station Callsign:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"7\" size=\"6\" id=\"myCall\" name=\"myCall\" type=\"text\" value=\"%s\" /></td>\n", config.digi_mycall);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station SSID:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"mySSID\" id=\"mySSID\">\n");
		for (uint8_t ssid = 0; ssid <= 15; ssid++)
		{
			if (config.digi_ssid == ssid)
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%d</option>\n", ssid, ssid);
			}
			else
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%d</option>\n", ssid, ssid);
			}
			strcat(html, tempHtml);
		}
		strcat(html,
		"</select></td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station Symbol:</b></td>\n");
		char table[3] = "1";
		if (config.digi_symbol[0] == 47)
			strcpy(table, "1");
		if (config.digi_symbol[0] == 92)
			strcpy(table, "2");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Table:<input maxlength=\"1\" size=\"1\" id=\"digiTable\" name=\"digiTable\" type=\"text\" value=\"%c\" style=\"background-color: rgb(97, 239, 170);\" /> Symbol:<input maxlength=\"1\" size=\"1\" id=\"digiSymbol\" name=\"digiSymbol\" type=\"text\" value=\"%c\" style=\"background-color: rgb(97, 239, 170);\" /> <img border=\"1\" style=\"vertical-align: middle;\" id=\"digiImgSymbol\" onclick=\"openWindowSymbol();\" src=\"http://aprs.nakhonthai.net/symbols/icons/%d-%s.png\"> <i>*Click icon for select symbol</i></td>\n",
				 config.digi_symbol[0], config.digi_symbol[1], (int)config.digi_symbol[1], table);
		strcat(html, tempHtml);

		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>PATH:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"digiPath\" id=\"digiPath\">\n");
		for (uint8_t pthIdx = 0; pthIdx < PATH_LEN; pthIdx++)
		{
			if (config.digi_path == pthIdx)
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
			}
			else
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
			}
			strcat(html, tempHtml);
		}
		strcat(html, "</select></td>\n");
		// strcat(html, "<td style=\"text-align: left;\"><input maxlength=\"72\" size=\"72\" id=\"digiPath\" name=\"digiPath\" type=\"text\" value=\"" + String(config.digi_path) + "\" /></td>\n");
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Text Comment:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"25\" size=\"30\" id=\"digiComment\" name=\"digiComment\" type=\"text\" value=\"%s\" /></td>\n", config.digi_comment);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Text Status:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"50\" size=\"60\" id=\"digiStatus\" name=\"digiStatus\" type=\"text\" value=\"%s\" />  Interval:<input min=\"0\" max=\"3600\" step=\"1\" name=\"digiSTSInv\" type=\"number\" value=\"%d\" />Sec.</td>\n", config.digi_status, config.digi_sts_interval);
		strcat(html, tempHtml);

		strcat(html, "</tr>\n");

		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\"><b>Repeat Delay:</b></td><td style=\"text-align: left;\"><input min=\"0\" max=\"10000\" step=\"100\" id=\"digiDelay\" name=\"digiDelay\" type=\"number\" value=\"%d\" /> mSec. <i>*0 is auto,Other random of delay time</i></td></tr>", config.digi_delay);
		strcat(html, tempHtml);

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Time Stamp:</b></td>\n");
		char timeStampFlag[10];
		if (config.digi_timestamp)
			strcpy(timeStampFlag, "checked");
		else
			strcpy(timeStampFlag, "");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"digiTimeStamp\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", timeStampFlag);
		strcat(html, tempHtml);

		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td align=\"right\"><b>POSITION:</b></td>\n"
		"<td align=\"center\">\n"
		"<table>");

		if (config.digi_bcn)
			strcpy(digiFlag, "checked");
		else
			strcpy(digiFlag, "");

		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Beacon:</td><td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"digiBcnEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label><label style=\"vertical-align: bottom;font-size: 8pt;\">  Interval:<input min=\"0\" max=\"3600\" step=\"1\" id=\"digiPosInv\" name=\"digiPosInv\" type=\"number\" value=\"%d\" />Sec.</label></td></tr>", digiFlag, config.digi_interval);
		strcat(html, tempHtml);

		String digiPosFixFlag = "";
		String digiPosGPSFlag = "";
		String digiPos2RFFlag = "";
		String digiPos2INETFlag = "";
		if (config.digi_gps)
			digiPosGPSFlag = "checked=\"checked\"";
		else
			digiPosFixFlag = "checked=\"checked\"";

		if (config.digi_loc2rf)
			digiPos2RFFlag = "checked";
		if (config.digi_loc2inet)
			digiPos2INETFlag = "checked";
		const char *digiFixRowDis = config.digi_gps ? " disabled" : "";
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Location:</td><td style=\"text-align: left;\"><input type=\"radio\" name=\"digiPosSel\" value=\"0\" onclick=\"onDigiPosSel()\" %s/>Fix <input type=\"radio\" name=\"digiPosSel\" value=\"1\" onclick=\"onDigiPosSel()\" %s/>GPS </td></tr>\n",
				 digiPosFixFlag.c_str(), digiPosGPSFlag.c_str());
		strcat(html, tempHtml);

		#ifdef RF2
		String digiPos2RF2Flag = config.digi_loc2rf2 ? "checked" : "";
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">TX Channel:</td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"digiPos2RF\" value=\"OK\" %s/>RF1 <input type=\"checkbox\" name=\"digiPos2RF2\" value=\"OK\" %s/>RF2 <input type=\"checkbox\" name=\"digiPos2INET\" value=\"OK\" %s/>Internet </td></tr>\n",
				 digiPos2RFFlag.c_str(), digiPos2RF2Flag.c_str(), digiPos2INETFlag.c_str());
		#else
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">TX Channel:</td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"digiPos2RF\" value=\"OK\" %s/>RF <input type=\"checkbox\" name=\"digiPos2INET\" value=\"OK\" %s/>Internet </td></tr>\n",
				 digiPos2RFFlag.c_str(), digiPos2INETFlag.c_str());
		#endif
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"digiFixLatRow\"><td style=\"text-align: right;\">Latitude:</td><td style=\"text-align: left;\"><input min=\"-90\" max=\"90\" step=\"0.00001\" id=\"digiPosLat\" name=\"digiPosLat\" type=\"number\" value=\"%.5f\"%s />degrees (positive for North, negative for South)</td></tr>\n", config.digi_lat, digiFixRowDis);
		strcat(html, tempHtml);
		snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"digiFixLonRow\"><td style=\"text-align: right;\">Longitude:</td><td style=\"text-align: left;\"><input min=\"-180\" max=\"180\" step=\"0.00001\" id=\"digiPosLon\" name=\"digiPosLon\" type=\"number\" value=\"%.5f\"%s />degrees (positive for East, negative for West)</td></tr>\n", config.digi_lon, digiFixRowDis);
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"digiFixAltRow\"><td style=\"text-align: right;\">Altitude:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"10000\" step=\"0.1\" id=\"digiPosAlt\" name=\"digiPosAlt\" type=\"number\" value=\"%.2f\"%s /> meter. *Value 0 is not send height</td></tr>\n", config.digi_alt, digiFixRowDis);
		strcat(html, tempHtml);
		strcat(html,
		"</table></td>"
		"</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>PHG:</b></td>\n"
		"<td align=\"center\">\n"
		"<table>"
		"<tr>\n"
		"<td align=\"right\">Radio TX Power</td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"power\" id=\"power\">\n"
		"<option value=\"1\" selected>1</option>\n"
		"<option value=\"5\">5</option>\n"
		"<option value=\"10\">10</option>\n"
		"<option value=\"15\">15</option>\n"
		"<option value=\"25\">25</option>\n"
		"<option value=\"35\">35</option>\n"
		"<option value=\"50\">50</option>\n"
		"<option value=\"65\">65</option>\n"
		"<option value=\"80\">80</option>\n"
		"</select> Watts</td>\n"
		"</tr>\n"
		"<tr><td style=\"text-align: right;\">Antenna Gain</td><td style=\"text-align: left;\"><input size=\"3\" min=\"0\" max=\"100\" step=\"0.1\" id=\"gain\" name=\"gain\" type=\"number\" value=\"6\" /> dBi</td></tr>\n"
		"<tr>\n"
		"<td align=\"right\">Height</td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"haat\" id=\"haat\">\n");
		int k = 10;
		for (uint8_t w = 0; w < 10; w++)
		{
			if (w == 0)
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%d</option>\n", k, k);
			}
			else
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%d</option>\n", k, k);
			}
			strcat(html, tempHtml);
			k += k;
		}
		strcat(html,
		"</select> Feet</td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\">Antenna/Direction</td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"direction\" id=\"direction\">\n"
		"<option>Omni</option><option>NE</option><option>E</option><option>SE</option><option>S</option><option>SW</option><option>W</option><option>NW</option><option>N</option>\n"
		"</select></td>\n"
		"</tr>\n");

		snprintf(tempHtml, sizeof(tempHtml), "<tr><td align=\"right\"><b>PHG Text</b></td><td align=\"left\"><input name=\"texttouse\" type=\"text\" size=\"6\" style=\"background-color: rgb(97, 239, 170);\" value=\"%s\"/> <input type=\"button\" value=\"Calculate PHG\" onclick=\"javascript:calculatePHGR()\" /></td></tr>\n", config.digi_phg);
		strcat(html, tempHtml);

		strcat(html,
		"</table></tr>"
		"<tr>\n"
		"<td align=\"right\"><b>Filter:</b></td>\n");

		strcat(html,
		"<td align=\"center\">\n"
		"<fieldset id=\"FilterGrp\">\n"
		"<legend>Filter repeater</legend>\n<table style=\"text-align:unset;border-width:0px;background:unset\">"
		"<tr style=\"background:unset;\">");

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterMessage\" type=\"checkbox\" value=\"OK\" %s/>Message</td>\n",
				 (config.digiFilter & FILTER_MESSAGE) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterStatus\" type=\"checkbox\" value=\"OK\" %s/>Status</td>\n",
				 (config.digiFilter & FILTER_STATUS) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterTelemetry\" type=\"checkbox\" value=\"OK\" %s/>Telemetry</td>\n",
				 (config.digiFilter & FILTER_TELEMETRY) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterWeather\" type=\"checkbox\" value=\"OK\" %s/>Weather</td>\n",
				 (config.digiFilter & FILTER_WX) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterObject\" type=\"checkbox\" value=\"OK\" %s/>Object</td>\n",
				 (config.digiFilter & FILTER_OBJECT) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "</tr><tr style=\"background:unset;\"><td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterItem\" type=\"checkbox\" value=\"OK\" %s/>Item</td>\n",
				 (config.digiFilter & FILTER_ITEM) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterQuery\" type=\"checkbox\" value=\"OK\" %s/>Query</td>\n",
				 (config.digiFilter & FILTER_QUERY) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterBuoy\" type=\"checkbox\" value=\"OK\" %s/>Buoy</td>\n",
				 (config.digiFilter & FILTER_BUOY) ? "checked" : "");
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"border:unset;\"><input class=\"field_checkbox\" name=\"FilterPosition\" type=\"checkbox\" value=\"OK\" %s/>Position</td>\n",
				 (config.digiFilter & FILTER_POSITION) ? "checked" : "");
		strcat(html, tempHtml);

		strcat(html,
		"<td style=\"border:unset;\"></td>"
		"</tr></table></fieldset>\n"
		"</td></tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Telemetry:</b><br />(v=0->8280)</td>\n"
		"<td align=\"center\"><table>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Interval:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"1000\" step=\"1\" id=\"digiTlmInv\" name=\"digiTlmInv\" type=\"number\" value=\"%d\" /> *Number of packets interval,<i>Example: 0 not send,1 send every packet</i></label></td></tr>", config.digi_tlm_interval);
		strcat(html, tempHtml);
		for (int ax = 0; ax < 5; ax++)
		{
			snprintf(tempHtml, sizeof(tempHtml), "<tr><td align=\"right\"><b>CH A%d:</b></td>\n", ax + 1);
			strcat(html, tempHtml);
			strcat(html,
		"<td align=\"center\">\n"
		"<table>");

			strcat(html,
		"<tr><td style=\"text-align: right;\">Sensor:</td>\n"
		"<td style=\"text-align: left;\">CH: ");

			snprintf(tempHtml, sizeof(tempHtml), "<select name=\"sensorCH%d\" id=\"sensorCH%d\">\n", ax, ax);
			strcat(html, tempHtml);

			for (uint8_t idx = 0; idx < 11; idx++)
			{
				if (idx == 0)
				{
					if (config.digi_tlm_sensor[ax] == idx)
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>NONE</option>\n", idx);
					}
					else
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">NONE</option>\n", idx);
					}
				}
				else
				{
					if (config.digi_tlm_sensor[ax] == idx)
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>SENSOR#%d</option>\n", idx, idx);
					}
					else
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">SENSOR#%d</option>\n", idx, idx);
					}
				}
				strcat(html, tempHtml);
			}
			strcat(html, "</select></td>\n");

			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Name: <input maxlength=\"10\" size=\"8\" name=\"param%d\" type=\"text\" value=\"%s\" /></td>\n", ax, config.digi_tlm_PARM[ax]);
			strcat(html, tempHtml);
			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Unit: <input maxlength=\"8\" size=\"5\" name=\"unit%d\" type=\"text\" value=\"%s\" /></td>\n", ax, config.digi_tlm_UNIT[ax]);
			strcat(html, tempHtml);

			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Precision: <input min=\"0\" max=\"5\" step=\"1\" type=\"number\" style=\"width: 2em\" name=\"precision%d\" type=\"text\" value=\"%d\" onchange=\"selPrecision(%d)\"/></td></tr>\n", ax, config.digi_tlm_precision[ax], ax);
			strcat(html, tempHtml);

			snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">EQNS:</td><td colspan=\"3\" style=\"text-align: left;\">a:<input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" name=\"eqns%da\" type=\"number\" value=\"%.5f\" />  b:<input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" name=\"eqns%db\" type=\"number\" value=\"%.5f\" /> c:<input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" name=\"eqns%dc\" type=\"number\" value=\"%.5f\" /> (av<sup>2</sup>+bv+c) </td>\n",
					 ax, config.digi_tlm_EQNS[ax][0], ax, config.digi_tlm_EQNS[ax][1], ax, config.digi_tlm_EQNS[ax][2]);
			strcat(html, tempHtml);

			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Offset: <input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" type=\"number\" name=\"offset%d\" type=\"text\" value=\"%.5f\" onchange=\"selOffset(%d)\" /></td></tr>\n", ax, config.digi_tlm_offset[ax], ax);
			strcat(html, tempHtml);

			strcat(html,
		"</table></td>"
		"</tr>\n");
		}
		strcat(html,
		"</table></td></tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitDIGI'  name=\"commitDIGI\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitDIGI\"/>\n"
		"</td></tr></table><br />\n"
		"</form>\n"
		"<script type=\"text/javascript\">onDigiPosSel();</script><br />");

		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("digi", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}

void handle_wx(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	bool En = false;
	bool posGPS = false;
	bool pos2RF = false;
	bool pos2INET = false;
#ifdef RF2
	bool pos2RF2 = false;
#endif
	bool timeStamp = false;
	String arg = "";

	if (request->hasArg("commitWX"))
	{
		for (int x = 0; x < WX_SENSOR_NUM; x++)
			config.wx_sensor_enable[x] = false;

		for (int i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}
			if (request->argName(i) == "Object")
			{
				if (request->arg(i) != "")
				{
					String name = request->arg(i);
					name.trim();
					strcpy(config.wx_object, name.c_str());
				}
				else
				{
					config.wx_object[0] = 0;
				}
			}
			if (request->argName(i) == "myCall")
			{
				if (request->arg(i) != "")
				{
					String name = request->arg(i);
					name.trim();
					name.toUpperCase();
					strcpy(config.wx_mycall, name.c_str());
				}
			}
			if (request->argName(i) == "mySSID")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.wx_ssid = request->arg(i).toInt();
					if (config.wx_ssid > 15)
						config.wx_ssid = 3;
				}
			}
			// if (request->argName(i) == "channel")
			// {
			// 	if (request->arg(i) != "")
			// 	{
			// 		if (isValidNumber(request->arg(i)))
			// 			config.wx_channel = request->arg(i).toInt();
			// 	}
			// }
			if (request->argName(i) == "PosInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.wx_interval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "PosLat")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.wx_lat = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "PosLon")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.wx_lon = request->arg(i).toFloat();
				}
			}
			if (request->argName(i) == "PosAlt")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.wx_alt = request->arg(i).toFloat();
				}
			}
			if (request->argName(i) == "PosSel")
			{
				if (request->arg(i) != "")
				{
					if (request->arg(i).toInt() == 1)
						posGPS = true;
				}
			}

			if (request->argName(i) == "Path")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.wx_path = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "Comment")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.wx_comment, request->arg(i).c_str(), sizeof(config.wx_comment));
				}
				else
				{
					memset(config.wx_comment, 0, sizeof(config.wx_comment));
				}
			}
			if (request->argName(i) == "Pos2RF")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2RF = true;
				}
			}
			if (request->argName(i) == "Pos2INET")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2INET = true;
				}
			}
#ifdef RF2
			if (request->argName(i) == "Pos2RF2")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2RF2 = true;
				}
			}
#endif
			if (request->argName(i) == "wxTimeStamp")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						timeStamp = true;
				}
			}
			for (int x = 0; x < WX_SENSOR_NUM; x++)
			{
				arg = "senEn" + String(x);
				if (request->argName(i) == arg)
				{

					if (request->arg(i) != "")
					{
						if (String(request->arg(i)) == "OK")
							config.wx_sensor_enable[x] = true;
					}
				}
				arg = "sensorCH" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.wx_sensor_ch[x] = request->arg(i).toInt();
				}
				arg = "avgSel" + String(x);
				if (request->argName(i) == arg)
				{
					if (request->arg(i) != "")
					{
						if (request->arg(i).toInt() == 1)
							config.wx_sensor_avg[x] = true;
						else if (request->arg(i).toInt() == 0)
							config.wx_sensor_avg[x] = false;
					}
				}
			}
		}
		config.wx_en = En;
		config.wx_gps = posGPS;
		config.wx_2rf = pos2RF;
		config.wx_2inet = pos2INET;
#ifdef RF2
		config.wx_2rf2 = pos2RF2;
#endif
		config.wx_timestamp = timeStamp;

		initInterval = true;
		String html_msg;
		if (saveConfiguration("/default.cfg", config))
		{
			html_msg = "Setup completed successfully";
			request->send(200, "text/html", html_msg); // send to someones browser when asked
		}
		else
		{
			html_msg = "Save config failed.";
			request->send(501, "text/html", html_msg); // Not Implemented
		}
	}
	else
	{
		// Allocate initial memory for HTML content
		char tempHtml[512];
		char *html = allocateStringMemory(32768); // Start with 8KB buffer
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return;
		}
		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"document.getElementById(\"submitWX\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/wx',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"</script>\n");
		strcat(html,
		"<script type=\"text/javascript\">\n"
		"function onWxPosSel() {\n"
		"var gps = document.querySelector('input[name=\"PosSel\"][value=\"1\"]').checked;\n"
		"setGrpDisabled('wxFixLatRow', gps);\n"
		"setGrpDisabled('wxFixLonRow', gps);\n"
		"setGrpDisabled('wxFixAltRow', gps);\n"
		"}\n"
		"</script>\n");

		/************************ WX Mode **************************/
		strcat(html,
		"<form id='formWX' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>[WX] Weather Station</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Enable:</b></td>\n");
		char EnFlag[10] = "";
		if (config.wx_en)
			strcpy(EnFlag, "checked");

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", EnFlag);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station Callsign:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"7\" size=\"6\" id=\"myCall\" name=\"myCall\" type=\"text\" value=\"%s\" /></td>\n", config.wx_mycall);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station SSID:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"mySSID\" id=\"mySSID\">\n");
		for (uint8_t ssid = 0; ssid <= 15; ssid++)
		{
			if (config.wx_ssid == ssid)
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%d</option>\n", ssid, ssid);
			}
			else
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%d</option>\n", ssid, ssid);
			}
			strcat(html, tempHtml);
		}
		strcat(html,
		"</select></td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Object Name:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"9\" size=\"9\" name=\"Object\" type=\"text\" value=\"%s\" /><i> *If not used, leave it blank.In use 3-9 charactor</i></td>\n", config.wx_object);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>PATH:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"Path\" id=\"Path\">\n");
		for (uint8_t pthIdx = 0; pthIdx < PATH_LEN; pthIdx++)
		{
			if (config.wx_path == pthIdx)
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
			}
			else
			{
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
			}
			strcat(html, tempHtml);
		}
		strcat(html, "</select></td>\n");
		// strcat(html, "<td style=\"text-align: left;\"><input maxlength=\"72\" size=\"72\" name=\"Path\" type=\"text\" value=\"" + String(config.wx_path) + "\" /></td>\n");
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Text Comment:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"50\" size=\"50\" name=\"Comment\" type=\"text\" value=\"%s\" /></td>\n", config.wx_comment);
		strcat(html, tempHtml);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Time Stamp:</b></td>\n");
		char timeStampFlag[10];
		if (config.wx_timestamp)
			strcpy(timeStampFlag, "checked");
		else
			strcpy(timeStampFlag, "");

		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"wxTimeStamp\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", timeStampFlag);
		strcat(html, tempHtml);
		strcat(html, "</tr>\n");

		strcat(html,
		"<tr><td align=\"right\"><b>POSITION:</b></td>\n"
		"<td align=\"center\">\n"
		"<table>");
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Interval:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"3600\" step=\"1\" id=\"PosInv\" name=\"PosInv\" type=\"number\" value=\"%d\" />Sec.</td></tr>", config.wx_interval);
		strcat(html, tempHtml);
		String PosFixFlag = "";
		String PosGPSFlag = "";
		String Pos2RFFlag = "";
		String Pos2INETFlag = "";
		if (config.wx_gps)
			PosGPSFlag = "checked=\"checked\"";
		else
			PosFixFlag = "checked=\"checked\"";

		if (config.wx_2rf)
			Pos2RFFlag = "checked";
		if (config.wx_2inet)
			Pos2INETFlag = "checked";

		const char *wxFixRowDis = config.wx_gps ? " disabled" : "";
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Location:</td><td style=\"text-align: left;\"><input type=\"radio\" name=\"PosSel\" value=\"0\" onclick=\"onWxPosSel()\" %s/>Fix <input type=\"radio\" name=\"PosSel\" value=\"1\" onclick=\"onWxPosSel()\" %s/>GPS </td></tr>\n", PosFixFlag.c_str(), PosGPSFlag.c_str());
		strcat(html, tempHtml);

		#ifdef RF2
		const char *Pos2RF2Flag = config.wx_2rf2 ? "checked" : "";
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">TX Channel:</td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"Pos2RF\" value=\"OK\" %s/>RF1 <input type=\"checkbox\" name=\"Pos2RF2\" value=\"OK\" %s/>RF2 <input type=\"checkbox\" name=\"Pos2INET\" value=\"OK\" %s/>Internet </td></tr>\n", Pos2RFFlag.c_str(), Pos2RF2Flag, Pos2INETFlag.c_str());
		#else
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">TX Channel:</td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"Pos2RF\" value=\"OK\" %s/>RF <input type=\"checkbox\" name=\"Pos2INET\" value=\"OK\" %s/>Internet </td></tr>\n", Pos2RFFlag.c_str(), Pos2INETFlag.c_str());
		#endif
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"wxFixLatRow\"><td style=\"text-align: right;\">Latitude:</td><td style=\"text-align: left;\"><input min=\"-90\" max=\"90\" step=\"0.00001\" id=\"wxPosLat\" name=\"PosLat\" type=\"number\" value=\"%.5f\"%s />degrees (positive for North, negative for South)</td></tr>\n", config.wx_lat, wxFixRowDis);
		strcat(html, tempHtml);

		snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"wxFixLonRow\"><td style=\"text-align: right;\">Longitude:</td><td style=\"text-align: left;\"><input min=\"-180\" max=\"180\" step=\"0.00001\" id=\"wxPosLon\" name=\"PosLon\" type=\"number\" value=\"%.5f\"%s />degrees (positive for East, negative for West)</td></tr>\n", config.wx_lon, wxFixRowDis);
		strcat(html, tempHtml);
		snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"wxFixAltRow\"><td style=\"text-align: right;\">Altitude:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"10000\" step=\"0.1\" id=\"wxPosAlt\" name=\"PosAlt\" type=\"number\" value=\"%.2f\"%s /> meter. *The altitude in meters(m) above sea level</td></tr>\n", config.wx_alt, wxFixRowDis);
		strcat(html, tempHtml);

		strcat(html,
		"</table></td>"
		"</tr>\n");

		// strcat(html, "<tr>\n");
		// strcat(html, "<td align=\"right\"><b>PORT:</b></td>\n");
		// strcat(html, "<td style=\"text-align: left;\">\n");
		// strcat(html, "<select name=\"channel\" id=\"channel\">\n");
		// for (int i = 0; i < 5; i++)
		// {
		// 	if (config.wx_channel == i)
		// 		strcat(html, "<option value=\"" + String(i) + "\" selected>" + String(WX_PORT[i]) + " </option>\n");
		// 	else
		// 		strcat(html, "<option value=\"" + String(i) + "\" >" + String(WX_PORT[i]) + " </option>\n");
		// }
		// strcat(html, "</select>\n");
		// strcat(html, "</td>\n");
		// strcat(html, "</tr>\n");
		/************************ Sensor Config Mode **************************/
		// strcat(html, "<form id='formSENSOR' method=\"POST\" action='#' enctype='multipart/form-data'>\n");
		// strcat(html, "<table>\n");
		// strcat(html, "<th colspan=\"2\"><span><b>Sensor Config</b></span></th>\n");

		strcat(html,
		"<tr><td align=\"right\"><b>SENSOR:<br />Selection</b></td>\n"
		"<td align=\"center\">\n"
		"<table>");

		for (int ax = 0; ax < WX_SENSOR_NUM; ax++)
		{
			snprintf(tempHtml, sizeof(tempHtml), "<tr><td align=\"right\"><b>%s:</b> \n", WX_SENSOR[ax]);
			strcat(html, tempHtml);

			char EnFlag[16] = "";
			if (config.wx_sensor_enable[ax])
				snprintf(EnFlag, sizeof(EnFlag), "checked");

			snprintf(tempHtml, sizeof(tempHtml), "<label class=\"switch\"><input type=\"checkbox\" name=\"senEn%d\" value=\"OK\" %s><span class=\"slider round\"></span></label>", ax, EnFlag);
			strcat(html, tempHtml);

			strcat(html, "</td>\n");

			// strcat(html, "<td style=\"text-align: lefe;\">Sensor:</td>\n");
			strcat(html, "<td style=\"text-align: left;\">Sensor Channel: ");

			snprintf(tempHtml, sizeof(tempHtml), "<select name=\"sensorCH%d\" id=\"sensorCH%d\">\n", ax, ax);
			strcat(html, tempHtml);
			for (uint8_t idx = 0; idx < 11; idx++)
			{
				if (idx == 0)
				{
					if (config.wx_sensor_ch[ax] == idx)
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>NONE</option>\n", idx);
					}
					else
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">NONE</option>\n", idx);
					}
				}
				else
				{
					if (config.wx_sensor_ch[ax] == idx)
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>SENSOR#%d</option>\n", idx, idx);
					}
					else
					{
						snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">SENSOR#%d</option>\n", idx, idx);
					}
				}
				strcat(html, tempHtml);
			}
			strcat(html, "</select>\n");
			String avgFlag = "";
			String sampleFlag = "";
			if (config.wx_sensor_avg[ax])
				avgFlag = "checked=\"checked\"";
			else
				sampleFlag = "checked=\"checked\"";

			snprintf(tempHtml, sizeof(tempHtml), "<input type=\"radio\" name=\"avgSel%d\" value=\"0\" %s/>Sample <input type=\"radio\" name=\"avgSel%d\" value=\"1\" %s/>Average", ax, sampleFlag.c_str(), ax, avgFlag.c_str());
			strcat(html, tempHtml);
			strcat(html, "</td></tr>");
		}
		strcat(html,
		"</table></td></tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitWX'  name=\"commitWX\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitWX\"/>\n"
		"</td></tr></table><br />\n"
		"</form>\n"
		"<script type=\"text/javascript\">onWxPosSel();</script><br />");

		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("Weather", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}

void handle_tlm(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	bool En = false;
	bool pos2RF = false;
	bool pos2INET = false;
#ifdef RF2
	bool pos2RF2 = false;
#endif
	String arg = "";

	if (request->hasArg("commitTLM"))
	{
		for (int i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "Enable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						En = true;
				}
			}
			if (request->argName(i) == "myCall")
			{
				if (request->arg(i) != "")
				{
					String name = request->arg(i);
					name.trim();
					name.toUpperCase();
					strcpy(config.tlm0_mycall, name.c_str());
				}
			}
			if (request->argName(i) == "mySSID")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.tlm0_ssid = request->arg(i).toInt();
					if (config.tlm0_ssid > 15)
						config.tlm0_ssid = 3;
				}
			}
			if (request->argName(i) == "infoInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.tlm0_info_interval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "dataInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.tlm0_data_interval = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "Path")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.tlm0_path = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "Comment")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.tlm0_comment, request->arg(i).c_str(), sizeof(config.tlm0_comment));
				}
				else
				{
					memset(config.tlm0_comment, 0, sizeof(config.tlm0_comment));
				}
			}
			if (request->argName(i) == "Pos2RF")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2RF = true;
				}
			}
			if (request->argName(i) == "Pos2INET")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2INET = true;
				}
			}
#ifdef RF2
			if (request->argName(i) == "Pos2RF2")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2RF2 = true;
				}
			}
#endif
			for (int x = 0; x < 13; x++)
			{
				arg = "sensorCH" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.tml0_data_channel[x] = request->arg(i).toInt();
				}
				arg = "param" + String(x);
				if (request->argName(i) == arg)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.tlm0_PARM[x], request->arg(i).c_str(), sizeof(config.tlm0_PARM[x]));
					}
				}
				arg = "unit" + String(x);
				if (request->argName(i) == arg)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.tlm0_UNIT[x], request->arg(i).c_str(), sizeof(config.tlm0_UNIT[x]));
					}
				}
				if (x < 5)
				{
					for (int y = 0; y < 3; y++)
					{
						arg = "eqns" + String(x) + String((char)(y + 'a'));
						if (request->argName(i) == arg)
						{
							if (isValidNumber(request->arg(i)))
								config.tlm0_EQNS[x][y] = request->arg(i).toFloat();
						}
					}
				}
			}
			uint8_t b = 1;
			for (int x = 0; x < 8; x++)
			{
				arg = "bitact" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
					{
						if (request->arg(i).toInt() == 1)
						{
							config.tlm0_BITS_Active |= b;
						}
						else
						{
							config.tlm0_BITS_Active &= ~b;
						}
					}
				}
				b <<= 1;
			}
		}
		config.tlm0_en = En;
		config.tlm0_2rf = pos2RF;
		config.tlm0_2inet = pos2INET;
#ifdef RF2
		config.tlm0_2rf2 = pos2RF2;
#endif

		initInterval = true;
		String html_msg;
		if (saveConfiguration("/default.cfg", config))
		{
			html_msg = "Setup completed successfully";
			request->send(200, "text/html", html_msg); // send to someones browser when asked
		}
		else
		{
			html_msg = "Save config failed.";
			request->send(501, "text/html", html_msg); // Not Implemented
		}
	}
	else
	{
		char temp_buf[512];
		// Allocate initial memory for HTML content
		char *html = allocateStringMemory(24576); // Start with 8KB buffer
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return;
		}
		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"document.getElementById(\"submitTLM\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/tlm',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"</script>\n");

		/************************ TLM Mode **************************/
		strcat(html,
		"<form id='formTLM' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>System Telemetry</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Enable:</b></td>\n");
		char EnFlag[10] = "";
		if (config.tlm0_en)
			strcpy(EnFlag, "checked");
		snprintf(temp_buf, sizeof(temp_buf), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"Enable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", EnFlag);
		strcat(html, temp_buf);

		strcat(html,
		"</tr>\n"
		"<tr>\n");
		snprintf(temp_buf, sizeof(temp_buf), "<td align=\"right\"><b>Station Callsign:</b></td>\n<td style=\"text-align: left;\"><input maxlength=\"7\" size=\"6\" id=\"myCall\" name=\"myCall\" type=\"text\" value=\"%s\" /></td>\n", config.tlm0_mycall);
		strcat(html, temp_buf);

		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station SSID:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"mySSID\" id=\"mySSID\">\n");
		for (uint8_t ssid = 0; ssid <= 15; ssid++)
		{
				if (config.tlm0_ssid == ssid)
				{
					snprintf(temp_buf, sizeof(temp_buf), "<option value=\"%d\" selected>%d</option>\n", ssid, ssid);
				}
				else
				{
					snprintf(temp_buf, sizeof(temp_buf), "<option value=\"%d\">%d</option>\n", ssid, ssid);
				}
				strcat(html, temp_buf);
		}
		strcat(html,
		"</select></td>\n"
		"</tr>\n");

		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>PATH:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"Path\" id=\"Path\">\n");
		for (uint8_t pthIdx = 0; pthIdx < PATH_LEN; pthIdx++)
		{
					if (config.tlm0_path == pthIdx)
					{
						snprintf(temp_buf, sizeof(temp_buf), "<option value=\"%d\" selected>%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
					}
					else
					{
						snprintf(temp_buf, sizeof(temp_buf), "<option value=\"%d\">%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
					}
					strcat(html, temp_buf);
		}
		strcat(html, "</select></td>\n");
		// strcat(html, "<td style=\"text-align: left;\"><input maxlength=\"72\" size=\"72\" name=\"Path\" type=\"text\" value=\"" + String(config.tlm0_path) + "\" /></td>\n");
		strcat(html,
		"</tr>\n"
		"<tr>\n");
		{
			snprintf(temp_buf, sizeof(temp_buf), "<td align=\"right\"><b>Text Comment:</b></td>\n<td style=\"text-align: left;\"><input maxlength=\"50\" size=\"50\" name=\"Comment\" type=\"text\" value=\"%s\" /></td>\n", config.tlm0_comment);
			strcat(html, temp_buf);
		}
		strcat(html, "</tr>\n");

		snprintf(temp_buf, sizeof(temp_buf), "<tr><td style=\"text-align: right;\">Info Interval:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"3600\" step=\"1\" name=\"infoInv\" type=\"number\" value=\"%d\" />Sec.</td></tr>", config.tlm0_info_interval);
		strcat(html, temp_buf);
		snprintf(temp_buf, sizeof(temp_buf), "<tr><td style=\"text-align: right;\">Data Interval:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"3600\" step=\"1\" name=\"dataInv\" type=\"number\" value=\"%d\" />Sec.</td></tr>", config.tlm0_data_interval);
		strcat(html, temp_buf);

		char Pos2RFFlag[10] = "";
		char Pos2INETFlag[10] = "";
		if (config.tlm0_2rf)
			strcpy(Pos2RFFlag, "checked");
		if (config.tlm0_2inet)
			strcpy(Pos2INETFlag, "checked");
		#ifdef RF2
		const char *Pos2RF2Flag = config.tlm0_2rf2 ? "checked" : "";
		snprintf(temp_buf, sizeof(temp_buf), "<tr><td style=\"text-align: right;\">TX Channel:</td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"Pos2RF\" value=\"OK\" %s/>RF1 <input type=\"checkbox\" name=\"Pos2RF2\" value=\"OK\" %s/>RF2 <input type=\"checkbox\" name=\"Pos2INET\" value=\"OK\" %s/>Internet </td></tr>\n", Pos2RFFlag, Pos2RF2Flag, Pos2INETFlag);
		#else
		snprintf(temp_buf, sizeof(temp_buf), "<tr><td style=\"text-align: right;\">TX Channel:</td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"Pos2RF\" value=\"OK\" %s/>RF <input type=\"checkbox\" name=\"Pos2INET\" value=\"OK\" %s/>Internet </td></tr>\n", Pos2RFFlag, Pos2INETFlag);
		#endif
		strcat(html, temp_buf);

		// strcat(html, "<tr>\n");
		// strcat(html, "<td align=\"right\"><b>Time Stamp:</b></td>\n");
		// String timeStampFlag = "";
		// if (config.wx_timestamp)
		// 	timeStampFlag = "checked";
		// strcat(html, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"wxTimeStamp\" value=\"OK\" " + timeStampFlag + "><span class=\"slider round\"></span></label></td>\n");
		// strcat(html, "</tr>\n");
		for (int ax = 0; ax < 5; ax++)
		{
			snprintf(temp_buf, sizeof(temp_buf), "<tr><td align=\"right\"><b>Channel A%d:</b></td>\n", ax + 1);
			strcat(html, temp_buf);

			strcat(html,
		"<td align=\"center\">\n"
		"<table>");

			// strcat(html, "<tr><td style=\"text-align: right;\">Name:</td><td style=\"text-align: center;\"><i>Sensor Type</i></td><td style=\"text-align: center;\"><i>Parameter</i></td><td style=\"text-align: center;\"><i>Unit</i></td></tr>\n");

			strcat(html,
		"<tr><td style=\"text-align: right;\">Type/Name:</td>\n"
		"<td style=\"text-align: left;\">Sensor Type: ");
			snprintf(temp_buf, sizeof(temp_buf), "<select name=\"sensorCH%d\" id=\"sensorCH%d\">\n", ax, ax);
			strcat(html, temp_buf);
			for (uint8_t idx = 0; idx < SYSTEM_LEN; idx++)
			{
						if (config.tml0_data_channel[ax] == idx)
						{
							snprintf(temp_buf, sizeof(temp_buf), "<option value=\"%d\" selected>%s</option>\n", idx, SYSTEM_NAME[idx]);
						}
						else
						{
							snprintf(temp_buf, sizeof(temp_buf), "<option value=\"%d\">%s</option>\n", idx, SYSTEM_NAME[idx]);
						}
						strcat(html, temp_buf);
			}
			strcat(html, "</select></td>\n");

			snprintf(temp_buf, sizeof(temp_buf), "<td style=\"text-align: left;\">Parameter: <input maxlength=\"10\" size=\"8\" name=\"param%d\" type=\"text\" value=\"%s\" /></td>\n", ax, config.tlm0_PARM[ax]);
			strcat(html, temp_buf);
			snprintf(temp_buf, sizeof(temp_buf), "<td style=\"text-align: left;\">Unit: <input maxlength=\"8\" size=\"5\" name=\"unit%d\" type=\"text\" value=\"%s\" /></td>\n", ax, config.tlm0_UNIT[ax]);
			strcat(html, temp_buf);
			strcat(html, "</tr>\n");
			snprintf(temp_buf, sizeof(temp_buf), "<tr><td style=\"text-align: right;\">EQNS:</td><td colspan=\"3\" style=\"text-align: left;\">a:<input min=\"-9999\" max=\"9999\" step=\"0.0001\" name=\"eqns%da\" type=\"number\" value=\"%.3f\" />  b:<input min=\"-9999\" max=\"9999\" step=\"0.0001\" name=\"eqns%db\" type=\"number\" value=\"%.3f\" /> c:<input min=\"-9999\" max=\"9999\" step=\"0.0001\" name=\"eqns%dc\" type=\"number\" value=\"%.3f\" /> (av<sup>2</sup>+bv+c)</td></tr>\n",
							 ax, config.tlm0_EQNS[ax][0], ax, config.tlm0_EQNS[ax][1], ax, config.tlm0_EQNS[ax][2]);
			strcat(html, temp_buf);
			strcat(html,
		"</table></td>"
		"</tr>\n");
		}

		uint8_t b = 1;
		for (int ax = 0; ax < 8; ax++)
		{
			snprintf(temp_buf, sizeof(temp_buf), "<tr><td align=\"right\"><b>Channel B%d:</b></td>\n", ax + 1);
			strcat(html, temp_buf);
			strcat(html,
		"<td align=\"center\">\n"
		"<table>");

			// strcat(html, "<tr><td style=\"text-align: right;\">Type/Name:</td>\n");
			strcat(html, "<td style=\"text-align: left;\">Type: ");
			snprintf(temp_buf, sizeof(temp_buf), "<select name=\"sensorCH%d\" id=\"sensorCH%d\">\n", ax + 5, ax);
			strcat(html, temp_buf);
			for (uint8_t idx = 0; idx < SYSTEM_BIT_LEN; idx++)
			{
						if (config.tml0_data_channel[ax + 5] == idx)
						{
							snprintf(temp_buf, sizeof(temp_buf), "<option value=\"%d\" selected>%s</option>\n", idx, SYSTEM_BITS_NAME[idx]);
						}
						else
						{
							snprintf(temp_buf, sizeof(temp_buf), "<option value=\"%d\">%s</option>\n", idx, SYSTEM_BITS_NAME[idx]);
						}
						strcat(html, temp_buf);
			}
			strcat(html, "</select></td>\n");

			snprintf(temp_buf, sizeof(temp_buf), "<td style=\"text-align: left;\">Parameter: <input maxlength=\"10\" size=\"8\" name=\"param%d\" type=\"text\" value=\"%s\" /></td>\n", ax + 5, config.tlm0_PARM[ax + 5]);
			strcat(html, temp_buf);
			snprintf(temp_buf, sizeof(temp_buf), "<td style=\"text-align: left;\">Unit: <input maxlength=\"8\" size=\"5\" name=\"unit%d\" type=\"text\" value=\"%s\" /></td>\n", ax + 5, config.tlm0_UNIT[ax + 5]);
			strcat(html, temp_buf);
			char LowFlag[20] = "", HighFlag[20] = "";
			if (config.tlm0_BITS_Active & b)
				strcpy(HighFlag, "checked=\"checked\"");
			else
				strcpy(LowFlag, "checked=\"checked\"");
			snprintf(temp_buf, sizeof(temp_buf), "<td style=\"text-align: left;\"> Active:<input type=\"radio\" name=\"bitact%d\" value=\"0\" %s/>LOW <input type=\"radio\" name=\"bitact%d\" value=\"1\" %s/>HIGH </td>\n", ax, LowFlag, ax, HighFlag);
			strcat(html, temp_buf);
			strcat(html, "</tr>\n");
			// strcat(html, "<tr><td style=\"text-align: right;\">EQNS:</td><td colspan=\"3\" style=\"text-align: left;\">a:<input min=\"-999\" max=\"999\" step=\"0.1\" name=\"eqns" + String(ax + 1) + "a\" type=\"number\" value=\"" + String(config.tlm0_EQNS[ax][0], 3) + "\" />  b:<input min=\"-999\" max=\"999\" step=\"0.1\" name=\"eqns" + String(ax + 1) + "b\" type=\"number\" value=\"" + String(config.tlm0_EQNS[ax][1], 3) + "\" /> c:<input min=\"-999\" max=\"999\" step=\"0.1\" name=\"eqns" + String(ax + 1) + "c\" type=\"number\" value=\"" + String(config.tlm0_EQNS[ax][2], 3) + "\" /> (av<sup>2</sup>+bv+c)</td></tr>\n";
			strcat(html,
		"</table></td>"
		"</tr>\n");
			b <<= 1;
		}

		// strcat(html, "<tr><td align=\"right\"><b>Parameter Name:</b></td>\n";
		// strcat(html, "<td align=\"center\">\n";
		// strcat(html, "<table>";

		// // strcat(html, "<tr><td style=\"text-align: right;\">Latitude:</td><td style=\"text-align: left;\"><input min=\"-90\" max=\"90\" step=\"0.00001\" name=\"PosLat\" type=\"number\" value=\"" + String(config.wx_lat, 5) + "\" />degrees (positive for North, negative for South)</td></tr>\n";
		// // strcat(html, "<tr><td style=\"text-align: right;\">Longitude:</td><td style=\"text-align: left;\"><input min=\"-180\" max=\"180\" step=\"0.00001\" name=\"PosLon\" type=\"number\" value=\"" + String(config.wx_lon, 5) + "\" />degrees (positive for East, negative for West)</td></tr>\n";
		// // strcat(html, "<tr><td style=\"text-align: right;\">Altitude:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"10000\" step=\"0.1\" name=\"PosAlt\" type=\"number\" value=\"" + String(config.wx_alt, 2) + "\" /> meter. *Value 0 is not send height</td></tr>\n";
		// strcat(html, "</table></td>";
		// strcat(html, "</tr>\n";
		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitTLM'  name=\"commitTLM\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitTLM\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br />");

		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("Telemetry", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}

extern TaskHandle_t taskSensorHandle;

void handle_sensor(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);
	String arg = "";

	if (request->hasArg("commitSENSOR"))
	{
		// vTaskSuspend(taskSensorHandle);
		for (int x = 0; x < SENSOR_NUMBER; x++)
		{
			config.sensor[x].enable = false;
		}
		for (int i = 0; i < request->args(); i++)
		{
			// log_d("Arg %s: %s", request->argName(i).c_str(), request->arg(i).c_str());
			for (int x = 0; x < SENSOR_NUMBER; x++)
			{
				arg = "En" + String(x);
				if (request->argName(i) == arg)
				{

					if (request->arg(i) != "")
					{
						if (String(request->arg(i)) == "OK")
							config.sensor[x].enable = true;
					}
				}
				arg = "sensorCH" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.sensor[x].type = request->arg(i).toInt();
				}
				arg = "sensorP" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.sensor[x].port = request->arg(i).toInt();
				}
				arg = "address" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.sensor[x].address = request->arg(i).toInt();
				}
				arg = "sample" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.sensor[x].samplerate = request->arg(i).toInt();
				}
				arg = "avg" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.sensor[x].averagerate = request->arg(i).toInt();
				}
				arg = "param" + String(x);
				if (request->argName(i) == arg)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.sensor[x].parm, request->arg(i).c_str(), sizeof(config.sensor[x].parm));
					}
				}
				arg = "unit" + String(x);
				if (request->argName(i) == arg)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.sensor[x].unit, request->arg(i).c_str(), sizeof(config.sensor[x].unit));
					}
				}
				for (int y = 0; y < 3; y++)
				{
					arg = "eqns" + String(x) + String((char)(y + 'a'));
					if (request->argName(i) == arg)
					{
						if (isValidNumber(request->arg(i)))
							config.sensor[x].eqns[y] = request->arg(i).toFloat();
					}
				}
				//}
			}
		}

		sensorInit(true);
		log_d("Sensor Config Updated.");
		String html_msg;
		if (saveConfiguration("/default.cfg", config))
		{
			html_msg = "Setup completed successfully";
			request->send(200, "text/html", html_msg); // send to someones browser when asked
		}
		else
		{
			html_msg = "Save config failed.";
			request->send(501, "text/html", html_msg); // Not Implemented
		}
		// vTaskResume(taskSensorHandle);
	}
	else
	{
		// Allocate initial memory for HTML content
		char temp_buffer[512];
		char *html = allocateStringMemory(32768); // Start with 8KB buffer
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return;
		}
		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"document.getElementById(\"submitSENSOR\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/sensor',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"function setElm(name,val) {\n"
		"document.getElementById(name).value=val;\n"
		"};\n"
		"function selSensorType(idx) {\n"
		"var x=0;\n"
		"var parm=\"param\"+idx;\n"
		"var unit=\"unit\"+idx;\n"
		"x = document.getElementById(\"sensorCH\"+idx).value;\n"
		"if (x==1) {\n"
		"setElm(parm,\"Co2\");"
		"setElm(unit,\"ppm\");\n"
		"}else if (x==2) {\n"
		"setElm(parm,\"CH2O\");"
		"setElm(unit,\"ฮผg/mยณ\");\n"
		"}else if (x==3) {\n"
		"setElm(parm,\"TVOC\");"
		"setElm(unit,\"ฮผg/mยณ\");\n"
		"}else if (x==4) {\n"
		"setElm(parm,\"PM2.5\");"
		"setElm(unit,\"ฮผg/mยณ\");\n"
		"}else if (x==5) {\n"
		"setElm(parm,\"PM10.0\");"
		"setElm(unit,\"ฮผg/mยณ\");\n"
		"}else if (x==6) {\n"
		"setElm(parm,\"Temperature\");"
		"setElm(unit,\"ยฐC\");\n"
		"}else if (x==7) {\n"
		"setElm(parm,\"Humidity\");"
		"setElm(unit,\"%RH\");\n"
		"}else if (x==8) {\n"
		"setElm(parm,\"Pressure\");"
		"setElm(unit,\"hPa\");\n"
		"}else if (x==9) {\n"
		"setElm(parm,\"WindSpeed\");"
		"setElm(unit,\"kPh\");\n"
		"}else if (x==10) {\n"
		"setElm(parm,\"WindCourse\");"
		"setElm(unit,\"ยฐ\");\n"
		"}else if (x==11) {\n"
		"setElm(parm,\"Rain\");"
		"setElm(unit,\"mm\");\n"
		"}else if (x==12) {\n"
		"setElm(parm,\"Luminosity\");"
		"setElm(unit,\"W/mยณ\");\n"
		"}else if (x==13) {\n"
		"setElm(parm,\"SoilTemp\");"
		"setElm(unit,\"ยฐC\");\n"
		"}else if (x==14) {\n"
		"setElm(parm,\"SoilMoisture\");"
		"setElm(unit,\"%VWC\");\n"
		"}else if (x==15) {\n"
		"setElm(parm,\"WaterTemp\");"
		"setElm(unit,\"ยฐC\");\n"
		"}else if (x==16) {\n"
		"setElm(parm,\"WaterTDS\");"
		"setElm(unit,\" \");\n"
		"}else if (x==17) {\n"
		"setElm(parm,\"WaterLevel\");"
		"setElm(unit,\"mm\");\n"
		"}else if (x==18) {\n"
		"setElm(parm,\"WaterFlow\");"
		"setElm(unit,\"L/min\");\n"
		"}else if (x==19) {\n"
		"setElm(parm,\"Voltage\");"
		"setElm(unit,\"V\");\n"
		"}else if (x==20) {\n"
		"setElm(parm,\"Current\");"
		"setElm(unit,\"A\");\n"
		"}else if (x==21) {\n"
		"setElm(parm,\"Power\");"
		"setElm(unit,\"W\");\n"
		"}else if (x==22) {\n"
		"setElm(parm,\"Energy\");"
		"setElm(unit,\"Wh\");\n"
		"}else if (x==23) {\n"
		"setElm(parm,\"Frequency\");"
		"setElm(unit,\"Hz\");\n"
		"}else if (x==24) {\n"
		"setElm(parm,\"PF\");"
		"setElm(unit,\" \");\n"
		"}else if (x==25) {\n"
		"setElm(parm,\"Satellite\");"
		"setElm(unit,\" \");\n"
		"}else if (x==26) {\n"
		"setElm(parm,\"HDOP\");"
		"setElm(unit,\" \");\n"
		"}else if (x==27) {\n"
		"setElm(parm,\"Battery\");"
		"setElm(unit,\"V\");\n"
		"}else if (x==28) {\n"
		"setElm(parm,\"BattLevel\");"
		"setElm(unit,\"%\");\n"
		"}\n}\n");

		strcat(html,
		"function selSensor(idx) {\n"
		"var x=0;\n"
		"x = document.getElementById(\"sensorP\"+idx).value;\n"
		"if (x>=10 && x<=13) {\n");
#ifdef TTGO_T_Beam_S3_SUPREME_V3
		strcat(html, "document.getElementById(\"address\"+idx).value=119;\n");
#else
		strcat(html, "document.getElementById(\"address\"+idx).value=118;\n");
#endif
		strcat(html,
		"}else if (x==16 || x==17) {\n"
		"document.getElementById(\"address\"+idx).value=90;\n"
		"}else if (x==23) {\n"
		"document.getElementById(\"address\"+idx).value=1;\n"
		"}else if (x==24 || x==25) {\n"
		"document.getElementById(\"address\"+idx).value=1000;\n"
		"}else{\n"
		"document.getElementById(\"address\"+idx).value=0;\n"
		"}\n}\n"
		"</script>\n");

		/************************ Sensor Monitor **************************/
		// strcat(html, "<form id='formSENSOR' method=\"POST\" action='#' enctype='multipart/form-data'>\n");
		strcat(html,
		"<table>\n"
		"<th colspan=\"5\"><span><b>Sensor Monitor</b></span></th>\n");
		int ax = 0;
		for (int r = 0; r < 3; r++)
		{
			strcat(html, "<tr>\n");
			for (int c = 0; c < 5; c++)
			{
				strcat(html, "<td align=\"center\">\n");
				if (config.sensor[ax].enable)
				{
					snprintf(temp_buffer, sizeof(temp_buffer), "<fieldset id=\"SenGrp%d\">\n", ax + 1);
					strcat(html, temp_buffer);
				}
				else
				{
					snprintf(temp_buffer, sizeof(temp_buffer), "<fieldset id=\"SenGrp%d\" disabled>\n", ax + 1);
					strcat(html, temp_buffer);
				}

				snprintf(temp_buffer, sizeof(temp_buffer), "<legend>SEN#%d-%s</legend>\n", ax + 1, config.sensor[ax].parm);
				strcat(html, temp_buffer);
				snprintf(temp_buffer, sizeof(temp_buffer), "<input id=\"sVal%d\" style=\"text-align:right;\" size=\"5\" type=\"text\" value=\"%.2f\" readonly/> %s\n", ax, sen[ax].sample, config.sensor[ax].unit);
				strcat(html, temp_buffer);
				strcat(html, "</td>\n");
				ax++;
				if (ax >= SENSOR_NUMBER)
					break;
			}
			strcat(html, "</tr>\n");
			if (ax >= SENSOR_NUMBER)
				break;
		}
		strcat(html, "</table>< /br>\n");

		/************************ Sensor Config Mode **************************/
		strcat(html,
		"<form id='formSENSOR' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>Sensor Config</b></span></th>\n");
		String EnFlag = "";

		for (int ax = 0; ax < SENSOR_NUMBER; ax++)
		{
			snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td align=\"right\"><b>SENSOR#%d:</b><br />\n", ax + 1);
			strcat(html, temp_buffer);
			EnFlag = "";
			if (config.sensor[ax].enable)
				EnFlag = "checked";
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<label class=\"switch\"><input type=\"checkbox\" name=\"En%d\" value=\"OK\" %s><span class=\"slider round\"></span></label>", ax, EnFlag.c_str());
				strcat(html, temp_buffer);
			}
			strcat(html,
		"</td><td align=\"center\">\n"
		"<table>");

			strcat(html,
		"<tr><td style=\"text-align: right;\">Type:</td>\n"
		"<td style=\"text-align: left;\">");
			{
				snprintf(temp_buffer, sizeof(temp_buffer), "<select name=\"sensorCH%d\" id=\"sensorCH%d\" onchange=\"selSensorType(%d)\">\n", ax, ax, ax);
				strcat(html, temp_buffer);
			}
			// for (uint8_t idx = 0; idx < SENSOR_NAME_NUM; idx++)
			// {
			// 	if (config.sensor[ax].type == idx)
			// 	{
			// 		strcat(html, "<option value=\"" + String(idx) + "\" selected>" + String(SENSOR_NAME[idx]) + "</option>\n");
			// 	}
			// 	else
			// 	{
			// 		strcat(html, "<option value=\"" + String(idx) + "\">" + String(SENSOR_NAME[idx]) + "</option>\n");
			// 	}
			// }
			strcat(html, "</select></td>\n");

			snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\">Name: <input maxlength=\"15\" size=\"15\" name=\"param%d\" id=\"param%d\" type=\"text\" value=\"%s\" /></td>\n", ax, ax, config.sensor[ax].parm);
			strcat(html, temp_buffer);

			snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\">Unit: <input maxlength=\"10\" size=\"5\" name=\"unit%d\" id=\"unit%d\" type=\"text\" value=\"%s\" /></td>\n", ax, ax, config.sensor[ax].unit);
			strcat(html, temp_buffer);
			strcat(html, "</tr>\n");
			// strcat(html, "<tr><td style=\"text-align: right;\">Port:</td><td colspan=\"3\" style=\"text-align: left;\">a:<input min=\"-999\" max=\"999\" step=\"0.1\" name=\"eqns" + String(ax) + "a\" type=\"number\" value=\"" + String(config.sensor[ax].eqns[0], 3) + "\" />  b:<input min=\"-999\" max=\"999\" step=\"0.1\" name=\"eqns" + String(ax) + "b\" type=\"number\" value=\"" + String(config.sensor[ax].eqns[1], 3) + "\" /> c:<input min=\"-999\" max=\"999\" step=\"0.1\" name=\"eqns" + String(ax) + "c\" type=\"number\" value=\"" + String(config.sensor[ax].eqns[2], 3) + "\" /> (av<sup>2</sup>+bv+c)</td></tr>\n";
			snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td style=\"text-align: right;\">PORT:</td>\n<td style=\"text-align: left;\">\n<select name=\"sensorP%d\" id=\"sensorP%d\" onchange=\"selSensor(%d)\">\n", ax, ax, ax);
			strcat(html, temp_buffer);
			// for (uint8_t idx = 0; idx < SENSOR_PORT_NUM; idx++)
			// {
			// 	if (config.sensor[ax].port == idx)
			// 	{
			// 		strcat(html, "<option value=\"" + String(idx) + "\" selected>" + String(SENSOR_PORT[idx]) + "</option>\n";
			// 	}
			// 	else
			// 	{
			// 		strcat(html, "<option value=\"" + String(idx) + "\">" + String(SENSOR_PORT[idx]) + "</option>\n";
			// 	}
			// }
			strcat(html, "</select></td>\n");
			snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\">Addr/Reg/GPIO: <input style=\"text-align:right;\" min=\"0\" max=\"6500\" step=\"1\" name=\"address%d\" id=\"address%d\" type=\"number\" value=\"%d\" /></td>\n", ax, ax, config.sensor[ax].address);
			strcat(html, temp_buffer);
			snprintf(temp_buffer, sizeof(temp_buffer), "<td style=\"text-align: left;\">Sample: <input style=\"text-align:right;\" min=\"0\" max=\"9999\" step=\"1\" name=\"sample%d\" type=\"number\" value=\"%d\" />Sec.\n", ax, config.sensor[ax].samplerate);
			strcat(html, temp_buffer);
			snprintf(temp_buffer, sizeof(temp_buffer), "Average: <input style=\"text-align:right;\" min=\"0\" max=\"999\" step=\"1\" name=\"avg%d\" type=\"number\" value=\"%d\" />Sec.</td></tr>\n", ax, config.sensor[ax].averagerate);
			strcat(html, temp_buffer);
			snprintf(temp_buffer, sizeof(temp_buffer), "<tr><td style=\"text-align: right;\">EQNS:</td><td colspan=\"3\" style=\"text-align: left;\">a:<input min=\"-999\" max=\"999\" step=\"0.00001\" name=\"eqns%da\" type=\"number\" value=\"%.5f\" />  b:<input min=\"-999\" max=\"999\" step=\"0.00001\" name=\"eqns%db\" type=\"number\" value=\"%.5f\" /> c:<input min=\"-999\" max=\"999\" step=\"0.00001\" name=\"eqns%dc\" type=\"number\" value=\"%.5f\" /> (av<sup>2</sup>+bv+c)</td></tr>\n",
							 ax, config.sensor[ax].eqns[0], ax, config.sensor[ax].eqns[1], ax, config.sensor[ax].eqns[2]);
			strcat(html, temp_buffer);
			strcat(html,
		"</table></td>"
		"</tr>\n");
		}

		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitSENSOR'  name=\"commitSENSOR\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitSENSOR\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br />");

		strcat(html,
		"<script type=\"text/javascript\">\n"
		"if (typeof typeArry === 'undefined'){let typeArry = [];};\n"
		"typeArry = new Array(");
		for (uint8_t idx = 0; idx < SENSOR_NAME_NUM; idx++)
		{
			snprintf(temp_buffer, sizeof(temp_buffer), "'%s'", SENSOR_NAME[idx]);
			strcat(html, temp_buffer);
			if (idx < SENSOR_NAME_NUM - 1)
				strcat(html, ",");
		}
		strcat(html,
		");\n"
		"if (typeof portArry === 'undefined'){let portArry = [];};\n"
		"portArry = new Array(");
		for (uint8_t idx = 0; idx < SENSOR_PORT_NUM; idx++)
		{
			snprintf(temp_buffer, sizeof(temp_buffer), "'%s'", SENSOR_PORT[idx]);
			strcat(html, temp_buffer);
			if (idx < SENSOR_PORT_NUM - 1)
				strcat(html, ",");
		}
		strcat(html, ");\n");
		// strcat(html, "delete typeSel;delete listType;delete portSel;delete listPort;\n";
		strcat(html,
		"if (typeof typeSel === 'undefined'){var typeSel = [];};\n"
		"if (typeof listType === 'undefined'){var listType = [];};\n"
		"if (typeof portSel === 'undefined'){var portSel = [];};\n"
		"if (typeof listPort === 'undefined'){var listPort = [];};\n");
		for (int i = 0; i < 10; i++)
		{
			snprintf(temp_buffer, sizeof(temp_buffer), "listType[%d] = document.querySelector('#sensorCH%d');typeSel[%d]=%d;\n", i, i, i, config.sensor[i].type);
			strcat(html, temp_buffer);
			snprintf(temp_buffer, sizeof(temp_buffer), "listPort[%d] = document.querySelector('#sensorP%d');portSel[%d]=%d;\n", i, i, i, config.sensor[i].port);
			strcat(html, temp_buffer);
		}

		strcat(html,
		"for (let n = 0; n < 10; n++){\n"
		"for (let i = 0; i < typeArry.length; i++) {\n"
		"const optionType = new Option(typeArry[i], i);\n"
		"listType[n].add(optionType, undefined);\n"
		"};\n"
		"listType[n].options[typeSel[n]].selected = true;\n"
		"for (let p = 0; p < portArry.length; p++) {\n"
		"const optionPort = new Option(portArry[p], p);\n"
		"listPort[n].add(optionPort, undefined);\n"
		"};\n"
		"listPort[n].options[portSel[n]].selected = true;\n"
		"};\n");

		strcat(html, "</script>\n");

		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("Sensor", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}

void handle_tracker(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	bool trakerEn = false;
	bool smartEn = false;
	bool compEn = false;

	bool posGPS = false;
	bool bcnEN = false;
	bool pos2RF = false;
	bool pos2INET = false;
#ifdef RF2
	bool pos2RF2 = false;
#endif
	bool optCST = false;
	bool optAlt = false;
	bool optRSSI = false;
	bool optSNR = false;
	bool optFreqErr = false;
	bool optSat = false;
	bool timeStamp = false;

	if (request->hasArg("commitTRACKER"))
	{
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "trackerEnable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						trakerEn = true;
				}
			}
			if (request->argName(i) == "smartBcnEnable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						smartEn = true;
				}
			}
			if (request->argName(i) == "compressEnable")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						compEn = true;
				}
			}
			if (request->argName(i) == "trackerOptCST")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						optCST = true;
				}
			}
			if (request->argName(i) == "trackerOptAlt")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						optAlt = true;
				}
			}
			if (request->argName(i) == "trackeroptRSSI")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						optRSSI = true;
				}
			}
			if (request->argName(i) == "trackerOptSNR")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						optSNR = true;
				}
			}
			if (request->argName(i) == "trackerOptFreqErr")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						optFreqErr = true;
				}
			}
			if (request->argName(i) == "trackerOptSat")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						optSat = true;
				}
			}
			if (request->argName(i) == "myCall")
			{
				if (request->arg(i) != "")
				{
					String name = request->arg(i);
					name.trim();
					name.toUpperCase();
					strcpy(config.trk_mycall, name.c_str());
				}
			}
			if (request->argName(i) == "trackerObject")
			{
				if (request->arg(i) != "")
				{
					String name = request->arg(i);
					name.trim();
					strcpy(config.trk_item, name.c_str());
				}
				else
				{
					memset(config.trk_item, 0, sizeof(config.trk_item));
				}
			}
			if (request->argName(i) == "mySSID")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_ssid = request->arg(i).toInt();
					if (config.trk_ssid > 15)
						config.trk_ssid = 13;
				}
			}
			if (request->argName(i) == "trackerPosInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_interval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "trkSTSInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_sts_interval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "trackerPosLat")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_lat = request->arg(i).toFloat();
				}
			}

			if (request->argName(i) == "trackerPosLon")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_lon = request->arg(i).toFloat();
				}
			}
			if (request->argName(i) == "trackerPosAlt")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_alt = request->arg(i).toFloat();
				}
			}
			if (request->argName(i) == "trackerPosSel")
			{
				if (request->arg(i) != "")
				{
					if (request->arg(i).toInt() == 1)
						posGPS = true;
				}
			}
			if (request->argName(i) == "hspeed")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_hspeed = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "lspeed")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_lspeed = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "slowInterval")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_slowinterval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "maxInterval")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_maxinterval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "minInterval")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_mininterval = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "minAngle")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_minangle = request->arg(i).toInt();
				}
			}

			if (request->argName(i) == "trackerTable")
			{
				if (request->arg(i) != "")
				{
					config.trk_symbol[0] = request->arg(i).charAt(0);
				}
			}
			if (request->argName(i) == "trackerSymbol")
			{
				if (request->arg(i) != "")
				{
					config.trk_symbol[1] = request->arg(i).charAt(0);
				}
			}
			if (request->argName(i) == "moveTable")
			{
				if (request->arg(i) != "")
				{
					config.trk_symmove[0] = request->arg(i).charAt(0);
				}
			}
			if (request->argName(i) == "moveSymbol")
			{
				if (request->arg(i) != "")
				{
					config.trk_symmove[1] = request->arg(i).charAt(0);
				}
			}
			if (request->argName(i) == "stopTable")
			{
				if (request->arg(i) != "")
				{
					config.trk_symstop[0] = request->arg(i).charAt(0);
				}
			}
			if (request->argName(i) == "stopSymbol")
			{
				if (request->arg(i) != "")
				{
					config.trk_symstop[1] = request->arg(i).charAt(0);
				}
			}

			if (request->argName(i) == "trackerPath")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_path = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "trkMicEType")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_mice_type = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "trackerComment")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.trk_comment, request->arg(i).c_str(), sizeof(config.trk_comment));
				}
				else
				{
					memset(config.trk_comment, 0, sizeof(config.trk_comment));
				}
			}
			if (request->argName(i) == "trkStatus")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.trk_status, request->arg(i).c_str(), sizeof(config.trk_status));
				}
				else
				{
					memset(config.trk_status, 0, sizeof(config.trk_status));
				}
			}

			if (request->argName(i) == "trackerPos2RF")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2RF = true;
				}
			}
			if (request->argName(i) == "trackerPos2INET")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2INET = true;
				}
			}
#ifdef RF2
			if (request->argName(i) == "trackerPos2RF2")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						pos2RF2 = true;
				}
			}
#endif
			if (request->argName(i) == "trackerTimeStamp")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
						timeStamp = true;
				}
			}
			if (request->argName(i) == "trkTlmInv")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.trk_tlm_interval = request->arg(i).toInt();
				}
			}
			String arg;
			for (int x = 0; x < 5; x++)
			{
				arg = "sensorCH" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.trk_tlm_sensor[x] = request->arg(i).toInt();
				}
				arg = "param" + String(x);
				if (request->argName(i) == arg)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.trk_tlm_PARM[x], request->arg(i).c_str(), sizeof(config.trk_tlm_PARM[x]));
					}
				}
				arg = "unit" + String(x);
				if (request->argName(i) == arg)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.trk_tlm_UNIT[x], request->arg(i).c_str(), sizeof(config.trk_tlm_UNIT[x]));
					}
				}
				arg = "precision" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.trk_tlm_precision[x] = request->arg(i).toInt();
				}
				arg = "offset" + String(x);
				if (request->argName(i) == arg)
				{
					if (isValidNumber(request->arg(i)))
						config.trk_tlm_offset[x] = request->arg(i).toFloat();
				}
				for (int y = 0; y < 3; y++)
				{
					arg = "eqns" + String(x) + String((char)(y + 'a'));
					if (request->argName(i) == arg)
					{
						if (isValidNumber(request->arg(i)))
							config.trk_tlm_EQNS[x][y] = request->arg(i).toFloat();
					}
				}
			}
		}
		config.trk_en = trakerEn;
		config.trk_smartbeacon = smartEn;
		config.trk_compress = compEn;

		config.trk_gps = posGPS;
		config.trk_loc2rf = pos2RF;
		config.trk_loc2inet = pos2INET;
#ifdef RF2
		config.trk_loc2rf2 = pos2RF2;
#endif

		config.trk_log = optCST;
		config.trk_altitude = optAlt;
		config.trk_rssi = optRSSI;
		config.trk_snr = optSNR;
		config.trk_freqerr = optFreqErr;
		config.trk_sat = optSat;
		config.trk_timestamp = timeStamp;

		initInterval = true;
		saveConfig(request);
	}

	// Allocate initial memory for HTML content
	char tempHtml[500];
	char *html = allocateStringMemory(32768); // Start with 8KB buffer
	if (!html)
	{
		request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
		return;
	}
	strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"document.getElementById(\"submitTRACKER\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/tracker',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"</script>\n<script type=\"text/javascript\">\n"
		"function openWindowSymbol(sel) {\n"
		"var sym = (sel==1) ? document.getElementById('moveSymbol') : ((sel==2) ? document.getElementById('stopSymbol') : document.getElementById('trackerSymbol'));\n"
		"if (sym && sym.disabled) return;\n"
		"var i, l, options = [{\n"
		"value: 'first',\n"
		"text: 'First'\n"
		"}, {\n"
		"value: 'second',\n"
		"text: 'Second'\n"
		"}],\n"
		"newWindow = window.open(\"/symbol?sel=\"+sel.toString(), null, \"height=400,width=400,status=no,toolbar=no,menubar=no,location=no\");\n"
		"}\n");

	strcat(html,
		"function setValue(sel,symbol,table) {\n"
		"var txtsymbol=document.getElementById('trackerSymbol');\n"
		"var txttable=document.getElementById('trackerTable');\n"
		"var imgicon=document.getElementById('trackerImgSymbol');\n"
		"if(sel==1){\n"
		"txtsymbol=document.getElementById('moveSymbol');\n"
		"txttable=document.getElementById('moveTable');\n"
		"imgicon= document.getElementById('moveImgSymbol');\n"
		"}else if(sel==2){\n"
		"txtsymbol=document.getElementById('stopSymbol');\n"
		"txttable=document.getElementById('stopTable');\n"
		"imgicon= document.getElementById('stopImgSymbol');\n"
		"}\n"
		"txtsymbol.value = String.fromCharCode(symbol);\n"
		"if(table==1){\n txttable.value='/';\n"
		"}else if(table==2){\n txttable.value='\\\\';\n}\n"
		"imgicon.src = \"http://aprs.nakhonthai.net/symbols/icons/\"+symbol.toString()+'-'+table.toString()+'.png';\n"
		"\n}\n"
		"function onTrackerCheck() {\n"
		"var smart = document.getElementById('smartBcnEnable').checked;\n"
		"var gps = document.querySelector('input[name=\"trackerPosSel\"][value=\"1\"]').checked;\n"
		// Smart beacon ON: interval and system icon are controlled by smart beacon,
		// OFF: manual interval and system icon are used.
		"document.getElementById('smartbcnGrp').disabled = !smart;\n"
		"setGrpDisabled('trkIntervalRow', smart);\n"
		"setGrpDisabled('trkSymbolRow', smart);\n"
		// Location Fix: manual latitude/longitude/altitude, GPS: take from GPS.
		"setGrpDisabled('trkFixLatRow', gps);\n"
		"setGrpDisabled('trkFixLonRow', gps);\n"
		"setGrpDisabled('trkFixAltRow', gps);\n"
		"}\n");

	strcat(html,
		"function selPrecision(idx) {\n"
		"var x=0;\n"
		"x = document.getElementsByName(\"precision\"+idx)[0].value;\n"
		"document.getElementsByName(\"eqns\"+idx+\"b\")[0].value=1/Math.pow(10,x);\n"
		"}\n"
		"function selOffset(idx) {\n"
		"var x=0;\n"
		"x = document.getElementsByName(\"offset\"+idx)[0].value;\n"
		"document.getElementsByName(\"eqns\"+idx+\"c\")[0].value=x*(-1);\n"
		"}\n"
		"</script>\n");

	delay(1);
	/************************ tracker Mode **************************/
	strcat(html, "<form id='formtracker' method=\"POST\" action='#' enctype='multipart/form-data'>\n");
	// strcat(html, "<h2>[TRACKER] Tracker Position Mode</h2>\n");
	strcat(html, "<table>\n");
	// strcat(html, "<tr>\n");
	// strcat(html, "<th width=\"200\"><span><b>Setting</b></span></th>\n");
	// strcat(html, "<th><span><b>Value</b></span></th>\n");
	// strcat(html, "</tr>\n");
	strcat(html,
		"<th colspan=\"2\"><span><b>[TRACKER] Tracker Position Mode</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Enable:</b></td>\n");
	char trackerEnFlag[10] = "";
	if (config.trk_en)
		strcpy(trackerEnFlag, "checked");
	else
		strcpy(trackerEnFlag, "");

	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"trackerEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", trackerEnFlag);
	strcat(html, tempHtml);

	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station Callsign:</b></td>\n");
	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"7\" size=\"6\" id=\"myCall\" name=\"myCall\" type=\"text\" value=\"%s\" /></td>\n", config.trk_mycall);
	strcat(html, tempHtml);

	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Station SSID:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"mySSID\" id=\"mySSID\">\n");
	for (uint8_t ssid = 0; ssid <= 15; ssid++)
	{
		if (config.trk_ssid == ssid)
		{
			snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%d</option>\n", ssid, ssid);
		}
		else
		{
			snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%d</option>\n", ssid, ssid);
		}
		strcat(html, tempHtml);
	}
	strcat(html,
		"</select></td>\n"
		"</tr>\n");

	strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Item/Obj Name:</b></td>\n");
	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"9\" size=\"9\" id=\"trackerObject\" name=\"trackerObject\" type=\"text\" value=\"%s\" /><i> *If not used, leave it blank.In use 3-9 charactor</i></td>\n", config.trk_item);
	strcat(html, tempHtml);
	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>PATH:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"trackerPath\" id=\"trackerPath\">\n");
	for (uint8_t pthIdx = 0; pthIdx < PATH_LEN; pthIdx++)
	{
		if (config.trk_path == pthIdx)
		{
			snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
		}
		else
		{
			snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%s</option>\n", pthIdx, PATH_NAME[pthIdx]);
		}
		strcat(html, tempHtml);
	}
	strcat(html, "</select></td>\n");
	// strcat(html, "<td style=\"text-align: left;\"><input maxlength=\"72\" size=\"72\" id=\"trackerPath\" name=\"trackerPath\" type=\"text\" value=\"" + String(config.trk_path) + "\" /></td>\n";
	strcat(html, "</tr>\n");

	strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Text Comment:</b></td>\n");
	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"25\" size=\"30\" id=\"trackerComment\" name=\"trackerComment\" type=\"text\" value=\"%s\" /></td>\n", config.trk_comment);
	strcat(html, tempHtml);
	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Text Status:</b></td>\n");
	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"50\" size=\"60\" id=\"trkStatus\" name=\"trkStatus\" type=\"text\" value=\"%s\" />  Interval:<input min=\"0\" max=\"3600\" step=\"1\" name=\"trkSTSInv\" type=\"number\" value=\"%d\" />Sec.</td>\n", config.trk_status, config.trk_sts_interval);
	strcat(html, tempHtml);
	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Smart Beacon:</b></td>\n");
	char smartBcnEnFlag[10] = "";
	if (config.trk_smartbeacon)
		strcpy(smartBcnEnFlag, "checked");

	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" id=\"smartBcnEnable\" name=\"smartBcnEnable\" onclick=\"onTrackerCheck()\" value=\"OK\" %s><span class=\"slider round\"></span></label><label style=\"vertical-align: bottom;font-size: 8pt;\"><i> *Switch use to smart beacon mode</i></label></td>\n", smartBcnEnFlag);
	strcat(html, tempHtml);
	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Compress:</b></td>\n");
	char compressEnFlag[10] = "";
	if (config.trk_compress)
		strcpy(compressEnFlag, "checked");

	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"compressEnable\" value=\"OK\" %s><span class=\"slider round\"></span></label><label style=\"vertical-align: bottom;font-size: 8pt;\"><i> *Switch compress packet</i></label></td>\n", compressEnFlag);
	strcat(html, tempHtml);
	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Mic-E Type:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"trkMicEType\" id=\"trkMicEType\">\n");
	for (uint8_t micEIdx = 0; micEIdx < 9; micEIdx++)
	{
		if (config.trk_mice_type == micEIdx)
		{
			snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%s</option>\n", micEIdx, MIC_E_MSG[micEIdx]);
		}
		else
		{
			snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">%s</option>\n", micEIdx, MIC_E_MSG[micEIdx]);
		}
		strcat(html, tempHtml);
	}
	strcat(html,
		"</select><label style=\"vertical-align: bottom;font-size: 8pt;\"><i>*Support if Compress is enabled and not use Item/Obj,Time Stamp</i></label></td>\n"
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Time Stamp:</b></td>\n");

	char timeStampFlag[10] = "";
	if (config.trk_timestamp)
		strcpy(timeStampFlag, "checked");
	{
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"trackerTimeStamp\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", timeStampFlag);
		strcat(html, tempHtml);
	}
	strcat(html, "</tr>\n");
	char trackerPos2RFFlag[10] = "";
	char trackerPos2INETFlag[10] = "";
	if (config.trk_loc2rf)
		strcpy(trackerPos2RFFlag, "checked");
	if (config.trk_loc2inet)
		strcpy(trackerPos2INETFlag, "checked");
	#ifdef RF2
	const char *trackerPos2RF2Flag = config.trk_loc2rf2 ? "checked" : "";
	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\"><b>TX Channel:</b></td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"trackerPos2RF\" value=\"OK\" %s/>RF1 <input type=\"checkbox\" name=\"trackerPos2RF2\" value=\"OK\" %s/>RF2 <input type=\"checkbox\" name=\"trackerPos2INET\" value=\"OK\" %s/>Internet </td></tr>\n", trackerPos2RFFlag, trackerPos2RF2Flag, trackerPos2INETFlag);
	#else
	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\"><b>TX Channel:</b></td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"trackerPos2RF\" value=\"OK\" %s/>RF <input type=\"checkbox\" name=\"trackerPos2INET\" value=\"OK\" %s/>Internet </td></tr>\n", trackerPos2RFFlag, trackerPos2INETFlag);
	#endif
	strcat(html, tempHtml);
	char trackeroptRSSIFlag[10] = "";
	char trackerOptSNRFlag[10] = "";
	char trackerOptFreqErrFlag[10] = "";
	char trackerOptSatFlag[10] = "";
	char trackerOptAltFlag[10] = "";
	char trackerOptCSTFlag[10] = "";
	if (config.trk_rssi)
		strcpy(trackeroptRSSIFlag, "checked");
	if (config.trk_snr)
		strcpy(trackerOptSNRFlag, "checked");
	if (config.trk_freqerr)
		strcpy(trackerOptFreqErrFlag, "checked");
	if (config.trk_sat)
		strcpy(trackerOptSatFlag, "checked");
	if (config.trk_altitude)
		strcpy(trackerOptAltFlag, "checked");
	if (config.trk_log)
		strcpy(trackerOptCSTFlag, "checked");

	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\"><b>Option:</b></td><td style=\"text-align: left;\"><input type=\"checkbox\" name=\"trackerOptCST\" value=\"OK\" %s/>Telemetry <input type=\"checkbox\" name=\"trackerOptAlt\" value=\"OK\" %s/>Altutude <input type=\"checkbox\" name=\"trackeroptRSSI\" value=\"OK\" %s/>RSSI Request  <input type=\"checkbox\" name=\"trackerOptSNR\" value=\"OK\" %s/>SNR Request <input type=\"checkbox\" name=\"trackerOptFreqErr\" value=\"OK\" %s/>Frequency Error Request</td></tr>\n",
			 trackerOptCSTFlag, trackerOptAltFlag, trackeroptRSSIFlag, trackerOptSNRFlag, trackerOptFreqErrFlag);
	strcat(html, tempHtml);

	strcat(html,
		"<tr>"
		"<td align=\"right\"><b>POSITION:</b></td>\n"
		"<td align=\"center\">\n"
		"<table>");
	const char *smartRowDis = config.trk_smartbeacon ? " disabled" : "";
	const char *fixRowDis = config.trk_gps ? " disabled" : "";
	snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"trkIntervalRow\"><td style=\"text-align: right;\">Interval:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"3600\" step=\"1\" id=\"trackerPosInv\" name=\"trackerPosInv\" type=\"number\" value=\"%d\"%s />Sec.</td></tr>", config.trk_interval, smartRowDis);
	strcat(html, tempHtml);
	char trackerPosFixFlag[20] = "";
	char trackerPosGPSFlag[20] = "";

	if (config.trk_gps)
		strcpy(trackerPosGPSFlag, "checked=\"checked\"");
	else
		strcpy(trackerPosFixFlag, "checked=\"checked\"");

	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Location:</td><td style=\"text-align: left;\"><input type=\"radio\" name=\"trackerPosSel\" value=\"0\" onclick=\"onTrackerCheck()\" %s/>Fix <input type=\"radio\" name=\"trackerPosSel\" value=\"1\" onclick=\"onTrackerCheck()\" %s/>GPS </td></tr>\n",
			 trackerPosFixFlag, trackerPosGPSFlag);
	strcat(html, tempHtml);
	strcat(html,
		"<tr id=\"trkSymbolRow\">\n"
		"<td align=\"right\">Symbol Icon:</td>\n");
	char table[5] = "1";
	if (config.trk_symbol[0] == 47)
		strcpy(table, "1");
	if (config.trk_symbol[0] == 92)
		strcpy(table, "2");
	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Table:<input maxlength=\"1\" size=\"1\" id=\"trackerTable\" name=\"trackerTable\" type=\"text\" value=\"%c\"%s style=\"background-color: rgb(97, 239, 170);\" /> Symbol:<input maxlength=\"1\" size=\"1\" id=\"trackerSymbol\" name=\"trackerSymbol\" type=\"text\" value=\"%c\"%s style=\"background-color: rgb(97, 239, 170);\" /> <img border=\"1\" style=\"vertical-align: middle;\" id=\"trackerImgSymbol\" onclick=\"openWindowSymbol(0);\" src=\"http://aprs.nakhonthai.net/symbols/icons/%d-%s.png\"> <i>*Click icon for select symbol</i></td>\n",
			 config.trk_symbol[0], smartRowDis, config.trk_symbol[1], smartRowDis, (int)config.trk_symbol[1], table);
	strcat(html, tempHtml);
	strcat(html, "</tr>\n");
	snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"trkFixLatRow\"><td style=\"text-align: right;\">Latitude:</td><td style=\"text-align: left;\"><input min=\"-90\" max=\"90\" step=\"0.00001\" id=\"trackerPosLat\" name=\"trackerPosLat\" type=\"number\" value=\"%.5f\"%s />degrees (positive for North, negative for South)</td></tr>\n", config.trk_lat, fixRowDis);
	strcat(html, tempHtml);
	snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"trkFixLonRow\"><td style=\"text-align: right;\">Longitude:</td><td style=\"text-align: left;\"><input min=\"-180\" max=\"180\" step=\"0.00001\" id=\"trackerPosLon\" name=\"trackerPosLon\" type=\"number\" value=\"%.5f\"%s />degrees (positive for East, negative for West)</td></tr>\n", config.trk_lon, fixRowDis);
	strcat(html, tempHtml);
	snprintf(tempHtml, sizeof(tempHtml), "<tr id=\"trkFixAltRow\"><td style=\"text-align: right;\">Altitude:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"10000\" step=\"0.1\" id=\"trackerPosAlt\" name=\"trackerPosAlt\" type=\"number\" value=\"%.2f\"%s /> meter. *Value 0 is not send height</td></tr>\n", config.trk_alt, fixRowDis);
	strcat(html, tempHtml);
	strcat(html,
		"</table></td>"
		"</tr>\n");

	strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Smart Beacon:</b></td>\n"
		"<td align=\"center\">\n");
	if (config.trk_smartbeacon)
		strcat(html, "<fieldset id=\"smartbcnGrp\">\n");
	else
		strcat(html, "<fieldset id=\"smartbcnGrp\" disabled>\n");
	strcat(html,
		"<legend>Smart beacon configuration</legend>\n<table>"
		"<tr>\n"
		"<td align=\"right\">Move Symbol:</td>\n");
	strcpy(table, "1");
	if (config.trk_symmove[0] == 47)
		strcpy(table, "1");
	if (config.trk_symmove[0] == 92)
		strcpy(table, "2");
	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Table:<input maxlength=\"1\" size=\"1\" id=\"moveTable\" name=\"moveTable\" type=\"text\" value=\"%c\" style=\"background-color: rgb(97, 239, 170);\" /> Symbol:<input maxlength=\"1\" size=\"1\" id=\"moveSymbol\" name=\"moveSymbol\" type=\"text\" value=\"%c\" style=\"background-color: rgb(97, 239, 170);\" /> <img border=\"1\" style=\"vertical-align: middle;\" id=\"moveImgSymbol\" onclick=\"openWindowSymbol(1);\" src=\"http://aprs.nakhonthai.net/symbols/icons/%d-%s.png\"> <i>*Click icon for select MOVE symbol</i></td>\n",
			 config.trk_symmove[0], config.trk_symmove[1], (int)config.trk_symmove[1], table);
	strcat(html, tempHtml);
	strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\">Stop Symbol:</td>\n");
	strcpy(table, "1");
	if (config.trk_symstop[0] == 47)
		strcpy(table, "1");
	if (config.trk_symstop[0] == 92)
		strcpy(table, "2");
	snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Table:<input maxlength=\"1\" size=\"1\" id=\"stopTable\" name=\"stopTable\" type=\"text\" value=\"%c\" style=\"background-color: rgb(97, 239, 170);\" /> Symbol:<input maxlength=\"1\" size=\"1\" id=\"stopSymbol\" name=\"stopSymbol\" type=\"text\" value=\"%c\" style=\"background-color: rgb(97, 239, 170);\" /> <img border=\"1\" style=\"vertical-align: middle;\" id=\"stopImgSymbol\" onclick=\"openWindowSymbol(2);\" src=\"http://aprs.nakhonthai.net/symbols/icons/%d-%s.png\"> <i>*Click icon for select STOP symbol</i></td>\n",
			 config.trk_symstop[0], config.trk_symstop[1], (int)config.trk_symstop[1], table);
	strcat(html, tempHtml);
	strcat(html, "</tr>\n");
	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">High Speed:</td><td style=\"text-align: left;\"><input size=\"3\" min=\"10\" max=\"1000\" step=\"1\" id=\"hspeed\" name=\"hspeed\" type=\"number\" value=\"%d\" /> km/h</td></tr>\n", config.trk_hspeed);
	strcat(html, tempHtml);
	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Low Speed:</td><td style=\"text-align: left;\"><input size=\"3\" min=\"1\" max=\"250\" step=\"1\" id=\"lspeed\" name=\"lspeed\" type=\"number\" value=\"%d\" /> km/h</td></tr>\n", config.trk_lspeed);
	strcat(html, tempHtml);
	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Slow Interval:</td><td style=\"text-align: left;\"><input size=\"3\" min=\"60\" max=\"3600\" step=\"1\" id=\"slowInterval\" name=\"slowInterval\" type=\"number\" value=\"%d\" /> Sec.</td></tr>\n", config.trk_slowinterval);
	strcat(html, tempHtml);
	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Max Interval:</td><td style=\"text-align: left;\"><input size=\"3\" min=\"10\" max=\"255\" step=\"1\" id=\"maxInterval\" name=\"maxInterval\" type=\"number\" value=\"%d\" /> Sec.</td></tr>\n", config.trk_maxinterval);
	strcat(html, tempHtml);
	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Min Interval:</td><td style=\"text-align: left;\"><input size=\"3\" min=\"1\" max=\"100\" step=\"1\" id=\"minInterval\" name=\"minInterval\" type=\"number\" value=\"%d\" /> Sec.</td></tr>\n", config.trk_mininterval);
	strcat(html, tempHtml);
	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Min Angle:</td><td style=\"text-align: left;\"><input size=\"3\" min=\"1\" max=\"359\" step=\"1\" id=\"minAngle\" name=\"minAngle\" type=\"number\" value=\"%d\" /> Degree.</td></tr>\n", config.trk_minangle);
	strcat(html, tempHtml);

	strcat(html, "</table></fieldset></tr>");

	strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>Telemetry:</b><br />(v=0->8280)</td>\n"
		"<td align=\"center\"><table>\n");
	snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">Interval:</td><td style=\"text-align: left;\"><input min=\"0\" max=\"1000\" step=\"1\" id=\"trkTlmInv\" name=\"trkTlmInv\" type=\"number\" value=\"%d\" /> *Number of packets interval,<i>Example: 0 not send,1 send every packet</i></label></td></tr>", config.trk_tlm_interval);
	strcat(html, tempHtml);
	for (int ax = 0; ax < 5; ax++)
	{
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td align=\"right\"><b>CH A%d:</b></td>\n", ax + 1);
		strcat(html, tempHtml);
		strcat(html,
		"<td align=\"center\">\n"
		"<table>");

		strcat(html,
		"<tr><td style=\"text-align: right;\">Sensor:</td>\n"
		"<td style=\"text-align: left;\">CH: ");
		snprintf(tempHtml, sizeof(tempHtml), "<select name=\"sensorCH%d\" id=\"sensorCH%d\">\n", ax, ax);
		strcat(html, tempHtml);
		for (uint8_t idx = 0; idx < 11; idx++)
		{
			if (idx == 0)
			{
				if (config.trk_tlm_sensor[ax] == idx)
				{
					snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>NONE</option>\n", idx);
				}
				else
				{
					snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">NONE</option>\n", idx);
				}
			}
			else
			{
				if (config.trk_tlm_sensor[ax] == idx)
				{
					snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>SENSOR#%d</option>\n", idx, idx);
				}
				else
				{
					snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\">SENSOR#%d</option>\n", idx, idx);
				}
			}
			strcat(html, tempHtml);
		}
		strcat(html, "</select></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Name: <input maxlength=\"10\" size=\"8\" name=\"param%d\" type=\"text\" value=\"%s\" /></td>\n", ax, config.trk_tlm_PARM[ax]);
		strcat(html, tempHtml);
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Unit: <input maxlength=\"8\" size=\"5\" name=\"unit%d\" type=\"text\" value=\"%s\" /></td>\n", ax, config.trk_tlm_UNIT[ax]);
		strcat(html, tempHtml);
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Precision: <input min=\"0\" max=\"5\" step=\"1\" type=\"number\" style=\"width: 2em\" name=\"precision%d\" type=\"text\" value=\"%d\" onchange=\"selPrecision(%d)\" /></td></tr>\n", ax, config.trk_tlm_precision[ax], ax);
		strcat(html, tempHtml);
		snprintf(tempHtml, sizeof(tempHtml), "<tr><td style=\"text-align: right;\">EQNS:</td><td colspan=\"3\" style=\"text-align: left;\">a:<input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" name=\"eqns%da\" type=\"number\" value=\"%.5f\" />  b:<input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" name=\"eqns%db\" type=\"number\" value=\"%.5f\" /> c:<input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" name=\"eqns%dc\" type=\"number\" value=\"%.5f\" /> (av<sup>2</sup>+bv+c) </td>\n",
				 ax, config.trk_tlm_EQNS[ax][0], ax, config.trk_tlm_EQNS[ax][1], ax, config.trk_tlm_EQNS[ax][2]);
		strcat(html, tempHtml);
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\">Offset: <input min=\"-9999\" max=\"9999\" step=\"0.00001\" style=\"width: 5em\" type=\"number\" name=\"offset%d\" type=\"text\" value=\"%.5f\"  onchange=\"selOffset(%d)\" /></td></tr>\n", ax, config.trk_tlm_offset[ax], ax);
		strcat(html, tempHtml);
		strcat(html,
		"</table></td>"
		"</tr>\n");
	}
	strcat(html,
		"</table></td></tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitTRACKER'  name=\"commitTRACKER\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitTRACKER\"/>\n"
		"</td></tr></table><br />\n"
		"</form>\n"
		"<script type=\"text/javascript\">onTrackerCheck();</script><br />");

	AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
	response->addHeader("Tracker", "content");
	response->addHeader("Cache-Control", "no-cache");
	request->send(response);
}

void handle_wireless(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	StandByTick = millis() + (config.pwr_stanby_delay * 1000);

	if (request->hasArg("commitWiFiAP"))
	{
		bool wifiAP = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "wifiAP")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						wifiAP = true;
					}
				}
			}

			if (request->argName(i) == "wifi_ssidAP")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.wifi_ap_ssid, request->arg(i).c_str(), sizeof(config.wifi_ap_ssid));
				}
			}
			if (request->argName(i) == "wifi_passAP")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.wifi_ap_pass, request->arg(i).c_str(), sizeof(config.wifi_ap_pass));
				}
			}
		}
		if (wifiAP)
		{
			config.wifi_mode |= WIFI_AP_FIX;
		}
		else
		{
			config.wifi_mode &= ~WIFI_AP_FIX;
		}
		saveConfig(request);
	}
	else if (request->hasArg("commitWiFiClient"))
	{
		bool wifiSTA = false;
		for (int n = 0; n < 5; n++)
			config.wifi_sta[n].enable = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "wificlient")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						wifiSTA = true;
					}
				}
			}

			for (int n = 0; n < 5; n++)
			{
				String nameSSID = "wifiStation" + String(n);
				if (request->argName(i) == nameSSID)
				{
					if (request->arg(i) != "")
					{
						if (String(request->arg(i)) == "OK")
						{
							config.wifi_sta[n].enable = true;
						}
					}
				}
				nameSSID = "wifi_ssid" + String(n);
				if (request->argName(i) == nameSSID)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.wifi_sta[n].wifi_ssid, request->arg(i).c_str(), sizeof(config.wifi_sta[n].wifi_ssid));
					}
				}
				String namePASS = "wifi_pass" + String(n);
				if (request->argName(i) == namePASS)
				{
					if (request->arg(i) != "")
					{
						strlcpy(config.wifi_sta[n].wifi_pass, request->arg(i).c_str(), sizeof(config.wifi_sta[n].wifi_pass));
					}
				}
			}

			if (request->argName(i) == "wifi_pwr")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
					{
						config.wifi_power = (int8_t)request->arg(i).toInt();
						WiFi.setTxPower((wifi_power_t)config.wifi_power);
					}
				}
			}
		}
		if (wifiSTA)
		{
			config.wifi_mode |= WIFI_STA_FIX;
		}
		else
		{
			config.wifi_mode &= ~WIFI_STA_FIX;
		}
		wifiConfigApplyRequest(); // apply the new station list without a reboot
		saveConfig(request);
	}
	#ifdef BLUETOOTH
	else if (request->hasArg("commitBluetooth"))
	{
		bool btMaster = false;
		for (uint8_t i = 0; i < request->args(); i++)
		{
			if (request->argName(i) == "btMaster")
			{
				if (request->arg(i) != "")
				{
					if (String(request->arg(i)) == "OK")
					{
						btMaster = true;
					}
				}
			}

			if (request->argName(i) == "bt_name")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.bt_name, request->arg(i).c_str(), sizeof(config.bt_name));
				}
			}
			#if !defined(CONFIG_IDF_TARGET_ESP32)
			if (request->argName(i) == "bt_uuid")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.bt_uuid, request->arg(i).c_str(), sizeof(config.bt_uuid));
				}
			}
			if (request->argName(i) == "bt_uuid_rx")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.bt_uuid_rx, request->arg(i).c_str(), sizeof(config.bt_uuid_rx));
				}
			}
			if (request->argName(i) == "bt_uuid_tx")
			{
				if (request->arg(i) != "")
				{
					strlcpy(config.bt_uuid_tx, request->arg(i).c_str(), sizeof(config.bt_uuid_tx));
				}
			}
			#endif
			if (request->argName(i) == "bt_mode")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.bt_mode = request->arg(i).toInt();
				}
			}
			if (request->argName(i) == "bt_pin")
			{
				if (request->arg(i) != "")
				{
					if (isValidNumber(request->arg(i)))
						config.bt_pin = request->arg(i).toInt();
				}
			}
		}
		config.bt_master = btMaster;
		saveConfig(request);
	}
	#endif
	else
	{
		// Allocate initial memory for HTML content
		char tempHtml[256];
		char *html = allocateStringMemory(12288); // Start with 12KB buffer
		if (!html)
		{
			request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
			return;
		}
		strcpy(html,
		"<script type=\"text/javascript\">\n"
		"$('form').submit(function (e) {\n"
		"e.preventDefault();\n"
		"var data = new FormData(e.currentTarget);\n"
		"if(e.currentTarget.id===\"formBluetooth\") document.getElementById(\"submitBluetooth\").disabled=true;\n"
		"if(e.currentTarget.id===\"formWiFiAP\") document.getElementById(\"submitWiFiAP\").disabled=true;\n"
		"if(e.currentTarget.id===\"formWiFiClient\") document.getElementById(\"submitWiFiClient\").disabled=true;\n"
		"$.ajax({\n"
		"url: '/wireless',\n"
		"type: 'POST',\n"
		"data: data,\n"
		"contentType: false,\n"
		"processData: false,\n"
		"success: function (data) {\n"
		"alert(\"Submited Successfully\");\n"
		"},\n"
		"error: function (data) {\n"
		"alert(\"An error occurred.\");\n"
		"}\n"
		"});\n"
		"});\n"
		"</script>\n");
		/************************ WiFi AP **************************/
		strcat(html, "<form id='formWiFiAP' method=\"POST\" action='#' enctype='multipart/form-data'>\n");
		// strcat(html, "<h2>WiFi Access Point</h2>\n");
		strcat(html, "<table>\n");
		// strcat(html, "<tr>\n");
		// strcat(html, "<th width=\"200\"><span><b>Setting</b></span></th>\n");
		// strcat(html, "<th><span><b>Value</b></span></th>\n");
		// strcat(html, "</tr>\n");
		strcat(html,
		"<th colspan=\"2\"><span><b>WiFi Access Point</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\" width=\"120\"><b>Enable:</b></td>\n");
		const char *wifiAPEnFlag = (config.wifi_mode & WIFI_AP_FIX) ? "checked" : "";
		{
			char *temp_flag = allocateStringMemory(512);
			if (temp_flag)
			{
				snprintf(temp_flag, 512, "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"wifiAP\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", wifiAPEnFlag);
				strcat(html, temp_flag);
				free(temp_flag);
			}
		}
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>WiFi AP SSID:</b></td>\n");
		{
			char *temp_ssid = allocateStringMemory(512);
			if (temp_ssid)
			{
				snprintf(temp_ssid, 512, "<td style=\"text-align: left;\"><input size=\"32\" maxlength=\"32\" class=\"form-control\" id=\"wifi_ssidAP\" name=\"wifi_ssidAP\" type=\"text\" value=\"%s\" /></td>\n", config.wifi_ap_ssid);
				strcat(html, temp_ssid);
				free(temp_ssid);
			}
		}
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>WiFi AP PASSWORD:</b></td>\n");
		{
			char *temp_pass = allocateStringMemory(512);
			if (temp_pass)
			{
				snprintf(temp_pass, 512, "<td style=\"text-align: left;\"><input size=\"63\" maxlength=\"63\" class=\"form-control\" id=\"wifi_passAP\" name=\"wifi_passAP\" type=\"password\" value=\"%s\" /></td>\n", config.wifi_ap_pass);
				strcat(html, temp_pass);
				free(temp_pass);
			}
		}
		strcat(html,
		"</tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitWiFiAP'  name=\"commitWiFiAP\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitWiFiAP\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br />");
		/************************ WiFi Client **************************/
		strcat(html,
		"<br />\n"
		"<form id='formWiFiClient' method=\"POST\" action='#' enctype='multipart/form-data'>\n"
		"<table>\n"
		"<th colspan=\"2\"><span><b>WiFi Multi Station</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>WiFi STA Enable:</b></td>\n");
		String wifiClientEnFlag = "";
		if (config.wifi_mode & WIFI_STA_FIX)
			wifiClientEnFlag = "checked";
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"wificlient\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", wifiClientEnFlag.c_str());
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>WiFi RF Power:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"wifi_pwr\" id=\"wifi_pwr\">\n");
		for (int i = 0; i < 12; i++)
		{
			if (config.wifi_power == (int8_t)wifiPwr[i][0])
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" selected>%.1f dBm</option>\n", (int8_t)wifiPwr[i][0], wifiPwr[i][1]);
			else
				snprintf(tempHtml, sizeof(tempHtml), "<option value=\"%d\" >%.1f dBm</option>\n", (int8_t)wifiPwr[i][0], wifiPwr[i][1]);
			strcat(html, tempHtml);
		}
		strcat(html,
		"</select>\n"
		"</td>\n"
		"</tr>\n");
		for (int n = 0; n < 5; n++)
		{
			strcat(html, "<tr>\n");
			snprintf(tempHtml, sizeof(tempHtml), "<td align=\"right\"><b>Station #%d:</b></td>\n", n + 1);
			strcat(html, tempHtml);
			strcat(html, "<td align=\"center\">\n");
			snprintf(tempHtml, sizeof(tempHtml), "<fieldset id=\"filterDispGrp%d\">\n", n + 1);
			strcat(html, tempHtml);
			snprintf(tempHtml, sizeof(tempHtml), "<legend>WiFi Station #%d</legend>\n<table style=\"text-align:unset;border-width:0px;background:unset\">", n + 1);
			strcat(html, tempHtml);
			strcat(html, "<tr style=\"background:unset;\">");
			// strcat(html, "<tr>\n";
			strcat(html, "<td align=\"right\" width=\"120\"><b>Enable:</b></td>\n");
			char wifiClientEnFlag[10];
			if (config.wifi_sta[n].enable)
				strcpy(wifiClientEnFlag, "checked");
			else
				strcpy(wifiClientEnFlag, "");

			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"wifiStation%d\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", n, wifiClientEnFlag);
			strcat(html, tempHtml);
			strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>WiFi SSID:</b></td>\n");
			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input size=\"32\" maxlength=\"32\" name=\"wifi_ssid%d\" type=\"text\" value=\"%s\" /></td>\n", n, config.wifi_sta[n].wifi_ssid);
			strcat(html, tempHtml);
			strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>WiFi PASSWORD:</b></td>\n");
			snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input size=\"63\" maxlength=\"63\" name=\"wifi_pass%d\" type=\"password\" value=\"%s\" /></td>\n", n, config.wifi_sta[n].wifi_pass);
			strcat(html, tempHtml);
			strcat(html,
		"</tr>\n"
		"</tr></table></fieldset>\n"
		"</td></tr>\n");
		}
		strcat(html,
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitWiFiClient'  name=\"commitWiFiClient\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitWiFiClient\"/>\n"
		"</td></tr></table><br />\n"
		"</form><br />");
		/************************ Bluetooth **************************/
#ifdef BLUETOOTH
		strcat(html,
		"<br />\n"
		"<form id='formBluetooth' method=\"POST\" action='#' enctype='multipart/form-data'>\n");
		// strcat(html, "<h2>Bluetooth Master (BLE)</h2>\n";
		strcat(html, "<table>\n");
		// strcat(html, "<tr>\n";
		// strcat(html, "<th width=\"200\"><span><b>Setting</b></span></th>\n";
		// strcat(html, "<th><span><b>Value</b></span></th>\n";
		// strcat(html, "</tr>\n";
		strcat(html,
		"<th colspan=\"2\"><span><b>Bluetooth Master (BLE)</b></span></th>\n"
		"<tr>\n"
		"<td align=\"right\"><b>Enable:</b></td>\n");

		char btFlag[10];
		if (config.bt_master)
			strcpy(btFlag, "checked");
		else
			strcpy(btFlag, "");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><label class=\"switch\"><input type=\"checkbox\" name=\"btMaster\" value=\"OK\" %s><span class=\"slider round\"></span></label></td>\n", btFlag);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>NAME:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"20\" id=\"bt_name\" name=\"bt_name\" type=\"text\" value=\"%s\" /></td>\n", config.bt_name);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>PIN:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input min=\"0\" max=\"999999\" id=\"bt_pin\" name=\"bt_pin\" type=\"number\" value=\"%d\" /></td> <i>*Value 0 is no auth.</i>\n", config.bt_pin);
		strcat(html, tempHtml);
		strcat(html, "</tr>\n");
		#if !defined(CONFIG_IDF_TARGET_ESP32)
		strcat(html,
		"<tr>\n"
		"<td align=\"right\"><b>UUID:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"37\" size=\"38\" id=\"bt_uuid\" name=\"bt_uuid\" type=\"text\" value=\"%s\" /></td>\n", config.bt_uuid);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>UUID RX:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"37\" size=\"38\" id=\"bt_uuid_rx\" name=\"bt_uuid_rx\" type=\"text\" value=\"%s\" /></td>\n", config.bt_uuid_rx);
		strcat(html, tempHtml);
		strcat(html,
		"</tr>\n"
		"<tr>\n"
		"<td align=\"right\"><b>UUID TX:</b></td>\n");
		snprintf(tempHtml, sizeof(tempHtml), "<td style=\"text-align: left;\"><input maxlength=\"37\" size=\"38\" id=\"bt_uuid_tx\" name=\"bt_uuid_tx\" type=\"text\" value=\"%s\" /></td>\n", config.bt_uuid_tx);
		strcat(html, tempHtml);
		strcat(html, "</tr>\n");
		#endif
		strcat(html,
		"<td align=\"right\"><b>MODE:</b></td>\n"
		"<td style=\"text-align: left;\">\n"
		"<select name=\"bt_mode\" id=\"bt_mode\">\n");
		const char *btModeOff = (config.bt_mode == 0) ? "selected" : "";
		const char *btModeTNC2 = (config.bt_mode == 1) ? "selected" : "";
		const char *btModeKISS = (config.bt_mode == 2) ? "selected" : "";
		snprintf(tempHtml, sizeof(tempHtml), "<option value=\"0\" %s>NONE</option>\n<option value=\"1\" %s>TNC2</option>\n<option value=\"2\" %s>KISS</option>\n", btModeOff, btModeTNC2, btModeKISS);
		strcat(html, tempHtml);
		strcat(html, "</select>\n");

		strcat(html,
		"<label style=\"font-size: 8pt;text-align: right;\">*See the following for generating UUIDs: <a href=\"https://www.uuidgenerator.net\" target=\"_blank\">https://www.uuidgenerator.net</a></label></td>\n"
		"</tr>\n"
		"<tr><td colspan=\"2\" align=\"right\">\n"
		"<div><button class=\"button\" type='submit' id='submitBluetooth'  name=\"commitBluetooth\"> Apply Change </button></div>\n"
		"<input type=\"hidden\" name=\"commitBluetooth\"/>\n"
		"</td></tr></table><br />\n"
		"</form>");
#endif

		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("wifi", "content");
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
	}
}

extern bool afskSync;
extern String lastPkgRaw;
extern float rssi;
extern float snr;
extern float freqErr;
extern uint8_t rfch;

void handle_realtime(AsyncWebServerRequest *request)
{
	// char jsonMsg[1000];
	char *jsonMsg;
	time_t timeStamp;
	time(&timeStamp);

	if (afskSync && (lastPkgRaw.length() > 5))
	{
		int input_length = lastPkgRaw.length();
		jsonMsg = (char *)calloc((input_length * 2) + 100, sizeof(char));
		char *input_buffer = (char *)calloc(input_length + 2, sizeof(char));
		char *output_buffer = (char *)calloc(input_length * 2, sizeof(char));
		if (jsonMsg && input_buffer && output_buffer)
		{
			// lastPkgRaw.toCharArray(input_buffer, lastPkgRaw.length(), 0);
			memcpy(input_buffer, lastPkgRaw.c_str(), lastPkgRaw.length());
			lastPkgRaw.clear();
			encode_base64((unsigned char *)input_buffer, input_length, (unsigned char *)output_buffer);
			// Serial.println(output_buffer);
			sprintf(jsonMsg, "{\"Active\":\"1\",\"rssi\":\"%d\",\"snr\":\"%d\",\"freqErr\":\"%d\",\"rfch\":\"%d\",\"RAW\":\"%s\",\"timeStamp\":\"%lli\"}", (int)rssi, (int)snr, (int)freqErr, (int)rfch, output_buffer, (long long)timeStamp);
			// Serial.println(jsonMsg);
		}
		free(input_buffer);
		free(output_buffer);
	}
	else
	{
		jsonMsg = (char *)calloc(200, sizeof(char));
		if (jsonMsg)
		{
			if (afskSync)
				sprintf(jsonMsg, "{\"Active\":\"1\",\"rssi\":\"%d\",\"snr\":\"%d\",\"freqErr\":\"%d\",\"rfch\":\"%d\",\"RAW\":\"REVDT0RFIEZBSUwh\",\"timeStamp\":\"%lli\"}", (int)rssi, (int)snr, (int)freqErr, (int)rfch, (long long)timeStamp);
			else
				sprintf(jsonMsg, "{\"Active\":\"0\",\"rssi\":\"-140\",\"snr\":\"0\",\"freqErr\":\"0\",\"rfch\":\"0\",\"RAW\":\"\",\"timeStamp\":\"%lli\"}", (long long)timeStamp);
		}
	}
	afskSync = false;
	if (jsonMsg == NULL)
	{
		request->send(500, "text/plain", "Out of memory");
		return;
	}
	request->send(200, "text/html", String(jsonMsg));

	delay(100);
	free(jsonMsg);
}

void handle_ws()
{
	// char jsonMsg[1000];
	char *jsonMsg;
	time_t timeStamp;
	time(&timeStamp);

	if (afskSync && (lastPkgRaw.length() > 5))
	{
		int input_length = lastPkgRaw.length();
		jsonMsg = (char *)calloc((input_length * 2) + 100, sizeof(char));
		char *input_buffer = (char *)calloc(input_length + 2, sizeof(char));
		char *output_buffer = (char *)calloc(input_length * 2, sizeof(char));
		if (jsonMsg && input_buffer && output_buffer)
		{
			memset(input_buffer, 0, (input_length + 2));
			memset(output_buffer, 0, (input_length * 2));
			// lastPkgRaw.toCharArray(input_buffer, input_length, 0);
			memcpy(input_buffer, lastPkgRaw.c_str(), lastPkgRaw.length());
			lastPkgRaw.clear();
			encode_base64((unsigned char *)input_buffer, input_length, (unsigned char *)output_buffer);
			// Serial.println(output_buffer);
			sprintf(jsonMsg, "{\"Active\":\"1\",\"rssi\":\"%d\",\"snr\":\"%d\",\"freqErr\":\"%d\",\"rfch\":\"%d\",\"RAW\":\"%s\",\"timeStamp\":\"%lli\"}", (int)rssi, (int)snr, (int)freqErr, (int)rfch, output_buffer, (long long)timeStamp);
			// Serial.println(jsonMsg);
		}
		free(input_buffer);
		free(output_buffer);
	}
	else
	{
		jsonMsg = (char *)calloc(200, sizeof(char));
		if (jsonMsg)
		{
			if (afskSync)
				sprintf(jsonMsg, "{\"Active\":\"1\",\"rssi\":\"%d\",\"snr\":\"%d\",\"freqErr\":\"%d\",\"rfch\":\"%d\",\"RAW\":\"REVDT0RFIEZBSUwh\",\"timeStamp\":\"%lli\"}", (int)rssi, (int)snr, (int)freqErr, (int)rfch, (long long)timeStamp);
			else
				sprintf(jsonMsg, "{\"Active\":\"0\",\"rssi\":\"-140\",\"snr\":\"0\",\"freqErr\":\"0\",\"rfch\":\"0\",\"RAW\":\"\",\"timeStamp\":\"%lli\"}", (long long)timeStamp);
		}
	}
	afskSync = false;
	if (jsonMsg != NULL)
	{
		ws.textAll(jsonMsg);
		free(jsonMsg);
	}
}

void handle_ws_gnss(char *nmea, size_t size)
{
	if (ws_gnss.count() < 1)
		return;

	ws_gnss.textAll(nmea);
	// // NMEA lines are shorter than 100 byte; clamp so a corrupted length can
	// // never overflow the buffers below.
	// if (size > 200)
	// 	size = 200;

	// time_t timeStamp;
	// time(&timeStamp);

	// // taskGPS runs on a few KB of stack and the %f conversions below pull in
	// // newlib's dtoa (_dtoa_r + _Balloc), which needs a lot of stack on top of
	// // the output buffer. Keep both buffers in the heap instead.
	// size_t encSize = encode_base64_length(size) + 1;
	// size_t jsonSize = encSize + 340;
	// char *nmea_enc = (char *)calloc(encSize, sizeof(char));
	// char *jsonMsg = (char *)calloc(jsonSize, sizeof(char));
	// if (nmea_enc == NULL || jsonMsg == NULL)
	// {
	// 	free(nmea_enc);
	// 	free(jsonMsg);
	// 	return;
	// }

	// encode_base64((unsigned char *)nmea, size, (unsigned char *)nmea_enc);
	// // time_t is 64 bit on ESP-IDF 5: %li consumed only half of it and the %s
	// // that follows then read an invalid pointer, which crashed in snprintf.
	// snprintf(jsonMsg, jsonSize, "{\"en\":\"%d\",\"fix\":\"%d\",\"lat\":\"%.5f\",\"lng\":\"%.5f\",\"alt\":\"%.2f\",\"spd\":\"%.2f\",\"csd\":\"%.1f\",\"hdop\":\"%.2f\",\"sat\":\"%d\",\"time\":\"%d\",\"timeStamp\":\"%lli\",\"RAW\":\"%s\"}", (int)config.gnss_enable, (int)gps.location.isValid(), gps.location.lat(), gps.location.lng(), gps.altitude.meters(), gps.speed.kmph(), gps.course.deg(), gps.hdop.hdop(), (int)gps.satellites.value(), (int)gps.time.value(), (long long)timeStamp, nmea_enc);
	// ws_gnss.textAll(jsonMsg);

	// free(nmea_enc);
	// free(jsonMsg);
}

void handle_test(AsyncWebServerRequest *request)
{
	// if (request->hasArg("sendBeacon"))
	// {
	// 	String tnc2Raw = send_fix_location();
	// 	if (config.rf_en)
	// 		pkgTxPush(tnc2Raw.c_str(), tnc2Raw.length(), 0);
	// 	// APRS_sendTNC2Pkt(tnc2Raw); // Send packet to RF
	// }
	// else if (request->hasArg("sendRaw"))
	// {
	// 	for (uint8_t i = 0; i < request->args(); i++)
	// 	{
	// 		if (request->argName(i) == "raw")
	// 		{
	// 			if (request->arg(i) != "")
	// 			{
	// 				String tnc2Raw = request->arg(i);
	// 				if (config.rf_en)
	// 				{
	// 					pkgTxPush(tnc2Raw.c_str(), tnc2Raw.length(), 0);
	// 					// APRS_sendTNC2Pkt(request->arg(i)); // Send packet to RF
	// 					// Serial.println("Send RAW: " + tnc2Raw);
	// 				}
	// 			}
	// 			break;
	// 		}
	// 	}
	// }
	// setHTML(6);

	String webString = "<html>\n<head>\n";
	webString +=
		"<script src=\"https://apps.bdimg.com/libs/jquery/2.1.4/jquery.min.js\"></script>\n"
		"<script src=\"https://code.highcharts.com/highcharts.js\"></script>\n"
		"<script src=\"https://code.highcharts.com/highcharts-more.js\"></script>\n"
		"<script language=\"JavaScript\">"
		"$(document).ready(function() {\nvar chart = {\ntype: 'gauge',plotBorderWidth: 1,plotBackgroundColor: {linearGradient: { x1: 0, y1: 0, x2: 0, y2: 1 },stops: [[0, '#FFFFC6'],[0.3, '#FFFFFF'],[1, '#FFF4C6']]},plotBackgroundImage: null,height: 200};\n"
		"var credits = {enabled: false};\n"
		"var title = {text: 'RX Meter'};\n"
		"var pane = [{startAngle: -45,endAngle: 45,background: null,center: ['50%', '145%'],size: 300}];\n"
		"var yAxis = [{min: -140,max: 1,minorTickPosition: 'outside',tickPosition: 'outside',labels: {rotation: 'auto',distance: 20},\n"
		"plotBands: [{from: -60,to: 0,color: '#C02316',innerRadius: '100%',outerRadius: '105%'},{from: -90,to: -60,color: '#00C000',innerRadius: '100%',outerRadius: '105%'},{from: -120,to: -90,color: '#AFFF0F',innerRadius: '100%',outerRadius: '105%'},{from: -140,to: -120,color: '#C0A316',innerRadius: '100%',outerRadius: '105%'}],\n"
		"pane: 0,title: {text: '<span style=\"font-size:14px\">dBm</span>',y: -40}}];\n"
		"var plotOptions = {gauge: {dataLabels: {enabled: false},dial: {radius: '100%'}}};\n"
		"var series= [{data: [-140],yAxis: 0}];\n"
		"var json = {};\n json.chart = chart;\n json.credits = credits;\n json.title = title;\n json.pane = pane;\n json.yAxis = yAxis;\n json.plotOptions = plotOptions;\n json.series = series;\n";
	// Add some life
	webString +=
		"var chartFunction = function (chart) { \n"
		"var rssi=-140;\nvar snr=0;\nvar freqErr=0;\nvar rfch=0;\nvar active=0;var raw=\"\";var timeStamp;\n"
		"if (chart.series) {\n"
		"var left = chart.series[0].points[0];\n"
		"var host='ws://'+location.hostname+':81/ws'\n"
		"const ws = new WebSocket(host);\n"
		"ws.onopen = function() { console.log('Connection opened');};\n ws.onclose = function() { console.log('Connection closed');};\n"
		"ws.onmessage = function(event) {\n  console.log(event.data);\n"
		"const jsonR=JSON.parse(event.data);\n"
		"active=parseInt(jsonR.Active);\n"
		"rssi=parseFloat(jsonR.rssi);\n"
		"snr=parseFloat(jsonR.snr);\n"
		"freqErr=parseFloat(jsonR.freqErr);\n"
		"rfch=parseInt(jsonR.rfch);\n"
		"if(isNaN(rfch)) rfch=0;\n"
		"if(rssi<-140) rssi=-140;\n"
		"raw=jsonR.RAW;\n"
		"timeStamp=Number(jsonR.timeStamp);\n"
		"if(active==1){\nleft.update(rssi,false);\nchart.redraw();\n"
		"var d=new Date(timeStamp * 1000);\n"
		"var rfName=(rfch==2)?\"RF2\":((rfch==1)?\"RF1\":\"RF?\");\n"
		"var head=d.getFullYear()+\"-\"+(d.getMonth()+1)+\"-\"+d.getDate()+\",\"+d.getHours()+\":\"+d.getMinutes()+\":\"+d.getSeconds()+\" [\"+rfName+\" RSSI:\"+rssi.toFixed(0)+\"dBm,SNR:\"+snr.toFixed(0)+\"dB,FreqErr:\"+freqErr.toFixed(0)+\"Hz]\\n\";\n";
	// webString += "document.getElementById(\"raw_txt\").value+=head+atob(raw)+\"\\n\";\n";
	webString +=
		"var textArea=document.getElementById(\"raw_txt\");\n"
		"textArea.value+=head+atob(raw)+\"\\n\";\n"
		"textArea.scrollTop = textArea.scrollHeight;\n"
		"}\n"
		"}\n"
		"}};\n"
		"$('#vumeter').highcharts(json, chartFunction);\n"
		"});\n</script>\n"
		"</head><body>\n<table>\n";
	// webString += "<tr><td><form accept-charset=\"UTF-8\" action=\"/test\" class=\"form-horizontal\" id=\"test_form\" method=\"post\">\n";
	// webString += "<div style=\"margin-left: 20px;\"><input type='submit' class=\"btn btn-danger\" name=\"sendBeacon\" value='SEND BEACON'></div><br />\n";
	// webString += "<div style=\"margin-left: 20px;\">TNC2 RAW: <input id=\"raw\" name=\"raw\" type=\"text\" size=\"60\" value=\"" + String(config.igate_mycall) + ">APE32I,WIDE1-1:>Test Status\"/></div>\n";
	// webString += "<div style=\"margin-left: 20px;\"><input type='submit' class=\"button\" name=\"sendRaw\" value='SEND RAW'></div> <br />\n";
	// webString += "</form></td></tr>\n";
	// webString += "<tr><td><hr width=\"80%\" /></td></tr>\n";
	webString +=
		"<tr><td><div id=\"vumeter\" style=\"width: 300px; height: 200px; margin: 10px;\"></div></td>\n"
		"<tr><td><div style=\"margin: 15px;\">Terminal<br /><textarea id=\"raw_txt\" name=\"raw_txt\" rows=\"50\" cols=\"80\" /></textarea></div></td></tr>\n"
		"</table>\n";

	webString += "</body></html>\n";
	request->send(200, "text/html", webString); // send to someones browser when asked

	delay(100);
	webString.clear();
}

// ---------------------------------------------------------------------------
// Minimal HTTP/1.1 GET client (plain http:// only).
// Replaces HTTPClient, which always links NetworkClientSecure + mbedTLS
// (~13KB of flash) even though the OTA/version endpoints are plain HTTP.
// ---------------------------------------------------------------------------
struct HttpGetClient
{
	WiFiClient client;
	int status = -1;
	long contentLength = -1;
	bool chunked = false;

	bool begin(const char *url, uint32_t timeoutMs = 10000)
	{
		if (url == NULL || strncmp(url, "http://", 7) != 0)
			return false;
		const char *hostStart = url + 7;
		const char *slash = strchr(hostStart, '/');
		size_t hostLen = slash ? (size_t)(slash - hostStart) : strlen(hostStart);
		if (hostLen == 0 || hostLen >= 128)
			return false;

		char hostPort[128];
		memcpy(hostPort, hostStart, hostLen);
		hostPort[hostLen] = '\0';
		const char *path = slash ? slash : "/";

		char host[128];
		strcpy(host, hostPort);
		uint16_t port = 80;
		char *colon = strchr(host, ':');
		if (colon != NULL)
		{
			*colon = '\0';
			port = (uint16_t)atoi(colon + 1);
		}

		client.setTimeout(timeoutMs);
		if (!client.connect(host, port, (int32_t)timeoutMs))
			return false;

		client.printf("GET %s HTTP/1.1\r\nHost: %s\r\nUser-Agent: ESP32APRS_LoRa\r\nConnection: close\r\n\r\n", path, hostPort);

		String line = client.readStringUntil('\n');
		if (!line.startsWith("HTTP/"))
			return false;
		int sp = line.indexOf(' ');
		status = (sp > 0) ? line.substring(sp + 1).toInt() : -1;

		String lc;
		while (client.connected() || client.available())
		{
			line = client.readStringUntil('\n');
			if (line.length() == 0 || line == "\r")
				break;
			line.trim();
			lc = line;
			lc.toLowerCase();
			if (lc.startsWith("content-length:"))
				contentLength = lc.substring(15).toInt();
			else if (lc.startsWith("transfer-encoding:") && lc.indexOf("chunked") >= 0)
				chunked = true;
		}
		return true;
	}

	// Reads the next piece of the response body. Returns bytes read, 0 at end.
	int readBody(uint8_t *buf, size_t len)
	{
		if (!chunked)
		{
			if (contentLength >= 0)
			{
				if (bufRead >= contentLength)
					return 0;
				long left = contentLength - bufRead;
				if ((long)len > left)
					len = (size_t)left;
			}
			int n = client.readBytes(buf, len);
			if (n <= 0)
				return 0;
			bufRead += n;
			return n;
		}

		if (chunkRemaining == 0)
		{
			client.readStringUntil('\n'); // CRLF that ends the previous chunk
			chunkRemaining = -1;
		}
		if (chunkRemaining < 0)
		{
			String sz = client.readStringUntil('\n');
			sz.trim();
			if (sz.length() == 0)
				return 0;
			chunkRemaining = strtol(sz.c_str(), NULL, 16);
			if (chunkRemaining <= 0)
				return 0;
		}
		if ((long)len > chunkRemaining)
			len = (size_t)chunkRemaining;
		int n = client.readBytes(buf, len);
		if (n <= 0)
			return 0;
		chunkRemaining -= n;
		return n;
	}

	String readAll(size_t maxLen = 8192)
	{
		String out;
		uint8_t buf[128];
		int n;
		while (out.length() < maxLen && (n = readBody(buf, sizeof(buf))) > 0)
			out.concat((const char *)buf, n);
		return out;
	}

	void end() { client.stop(); }

private:
	long bufRead = 0;
	long chunkRemaining = -1;
};

static void ota_url_task(void *pvParameters)
{
	char *url = (char *)pvParameters;
	HttpGetClient http;
	if (http.begin(url, 30000) && http.status == 200)
	{
		bool started = (http.contentLength > 0) ? Update.begin(http.contentLength) : Update.begin(UPDATE_SIZE_UNKNOWN);
		if (started)
		{
			if (http.chunked)
			{
				uint8_t buf[512];
				int n;
				while ((n = http.readBody(buf, sizeof(buf))) > 0)
				{
					if (Update.write(buf, n) != (size_t)n)
						break;
				}
			}
			else
			{
				Update.writeStream(http.client);
			}
			if (Update.end(true))
			{
				log_i("OTA URL update success, rebooting");
				systemRestart("OTA URL update complete");
			}
			else
			{
				Update.printError(Serial);
			}
		}
		else
		{
			log_e("OTA URL: Update.begin failed");
		}
	}
	else
	{
		log_e("OTA URL: HTTP GET failed, code=%d", http.status);
	}
	http.end();
	free(url);
	vTaskDelete(NULL);
}

void handle_ota_url(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password)) {
		return request->requestAuthentication();
	}
	if (!request->hasParam("url", true)) {
		request->send(400, "text/plain", "Missing url parameter");
		return;
	}
	String urlStr = request->getParam("url", true)->value();
	if (urlStr.length() == 0) {
		request->send(400, "text/plain", "Empty url");
		return;
	}
	// The lightweight HTTP client used here supports plain http:// only
	// (HTTPS would require the mbedTLS stack removed to save flash).
	if (!urlStr.startsWith("http://")) {
		request->send(400, "text/plain", "Only http:// URLs are supported");
		return;
	}
	char *urlBuf = (char *)malloc(urlStr.length() + 1);
	if (!urlBuf) {
		request->send(500, "text/plain", "Out of memory");
		return;
	}
	strcpy(urlBuf, urlStr.c_str());
	request->send(200, "text/plain", "OTA update started");
	xTaskCreate(ota_url_task, "ota_url_task", 8192, urlBuf, 5, NULL);
}

// Remote version file published by copy_firmware.py, checked against the
// running VERSION/VERSION_BUILD to let the "about" page report new releases.
#define VERSION_CHECK_URL "http://fw.nakhonthai.net/LoRa/version.json"

void handle_check_version(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}

	HttpGetClient http;
	if (!http.begin(VERSION_CHECK_URL, 5000) || http.status != 200)
	{
		int httpCode = http.status;
		http.end();
		char errBuf[100];
		snprintf(errBuf, sizeof(errBuf), "{\"error\":\"HTTP GET failed, code=%d\"}", httpCode);
		request->send(500, "application/json", errBuf);
		return;
	}

	String payload = http.readAll();
	http.end();

	JsonDocument doc;
	DeserializationError err = deserializeJson(doc, payload);
	if (err)
	{
		request->send(500, "application/json", "{\"error\":\"Invalid version data\"}");
		return;
	}

	const char *latestVersion = doc["version"] | "";
	const char *latestBuild = doc["build"] | "";
	const char *latestDate = doc["date"] | "";

	bool updateAvailable = (strcmp(latestVersion, VERSION) != 0) || (strcmp(latestBuild, VERSION_BUILD) != 0);

	char resp[400];
	snprintf(resp, sizeof(resp),
			 "{\"current_version\":\"%s\",\"current_build\":\"%s\",\"latest_version\":\"%s\",\"latest_build\":\"%s\",\"latest_date\":\"%s\",\"update_available\":%s}",
			 VERSION, VERSION_BUILD, latestVersion, latestBuild, latestDate, updateAvailable ? "true" : "false");
	request->send(200, "application/json", resp);
}

void handle_about(AsyncWebServerRequest *request)
{
	if (!request->authenticate(config.http_username, config.http_password))
	{
		return request->requestAuthentication();
	}
	char FirmwareOTA[50];
	char strCID[50];
	uint64_t chipid = ESP.getEfuseMac();
	sprintf(strCID, "%04X%08X", (uint16_t)(chipid >> 32), (uint32_t)chipid);

	// Allocate memory for HTML content
	char *webString = allocateStringMemory(16384); // Start with 16KB buffer
	if (!webString)
	{
		request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
		return;
	}
	strcpy(webString, "<table style=\"text-align:unset;border-width:0px;background:unset\"><tr style=\"background:unset;\"><td width=\"49%\" style=\"border:unset;\">");

	strcat(webString,
		"<table>"
		"<th colspan=\"2\"><span><b>System Information</b></span></th>\n");
	// strcat(webString, "<tr><th width=\"200\"><span><b>Name</b></span></th><th><span><b>Information</b></span></th></tr>";
	strcat(webString, "<tr><td align=\"right\"><b>Hardware Version: </b></td><td align=\"left\">");

	// Build a dot-free version string for use in firmware filenames
	char verNoDot[20];
	{
		const char *src = VERSION;
		char *dst = verNoDot;
		while (*src) { if (*src != '.') *dst++ = *src; src++; }
		*dst = '\0';
	}
	char ver[20];
	sprintf(ver, "V%s%s.bin", verNoDot, VERSION_BUILD);
#ifdef HT_CT62
	strcat(webString, "HT-CT62,ESP32-C3 DIY");
	sprintf(FirmwareOTA, "HTCT62_%s", ver);
#elif LORA_TRACKER
	strcat(webString, "APRS LoRa Tracker Rev.1");
	sprintf(FirmwareOTA, "LoRaTracker_%s", ver);
#elif ESP32C3_MINI
	strcat(webString, "ESP32-C3-Mini,ESP32-C3 DIY");
	sprintf(FirmwareOTA, "ESP32C3mini_%s", ver);
#elif defined(TTGO_LORA32_V1)
	strcat(webString, "TTGO LORA32 V1,ESP32 DIY");
	sprintf(FirmwareOTA, "TTGO_LoRa32V1_%s", ver);
#elif defined(TTGO_LORA32_V1_6)
	strcat(webString, "TTGO LORA32(T3) V1.6,ESP32 DIY");
	sprintf(FirmwareOTA, "TTGO_LoRa32_V16_%s", ver);
#elif defined(TTGO_T_Beam_V1_2)
	strcat(webString, "TTGO_T_Beam_V1.2,ESP32 DIY");
	sprintf(FirmwareOTA, "TTGO_TBeam_V12_%s", ver);
#elif defined(TTGO_LORA32_V21)
	strcat(webString, "TTGO_T_LORA32_V2.1-GPS,ESP32 DIY");
	sprintf(FirmwareOTA, "TTGO_LoRa32_V21_%s", ver);
#elif defined(T_BEAM_S3_SUPREME)
	strcat(webString, "T_BEAM_S3_SUPREME");
	sprintf(FirmwareOTA, "TBEAM_S3_SUPREME_%s", ver);
#elif defined(T_BEAM_S3_BPF)
	strcat(webString, "LilyGo T-Beam-BPF");
	sprintf(FirmwareOTA, "TBEAM_S3_BPF_%s", ver);
#elif defined(T_BEAM_S3_1W)
	strcat(webString, "LilyGo T-Beam-1W");
	sprintf(FirmwareOTA, "TBEAM_S3_1W_%s", ver);
#elif defined(HELTEC_HTIT_TRACKER)
	strcat(webString, "HELTEC HTIT-TRACKER,ESP32-S3 DIY");
	sprintf(FirmwareOTA, "HTITTracker_%s", ver);
#elif defined(HELTEC_V3_GPS)
	strcat(webString, "HELTEC WiFi LoRa32 V3,ESP32-S3 DIY");
	sprintf(FirmwareOTA, "HELTEC_LoRa32_V3_%s", ver);
#elif defined(APRS_LORA_HT)
	strcat(webString, "APRS LoRa HT,ESP32-S3 DIY");
	sprintf(FirmwareOTA, "LoRaHT_%s", ver);
#elif defined(NAWS4)
	strcat(webString, "NAWS4,ESP32-S3 DIY");
	sprintf(FirmwareOTA, "NAWS4_%s", ver);
#elif defined(APRS_LORA_DONGLE)
	strcat(webString, "APRS LoRa Dongle,ESP32-S3 DIY");
	sprintf(FirmwareOTA, "LoRaDongle_V%s%s.bin", verNoDot, VERSION_BUILD);
#elif defined(TTGO_T_Beam_V1_2_SX1262) || defined(TTGO_T_Beam_V1_2_SX1268)
	strcat(webString, "TTGO_T_Beam_V1_2_SX1262,TTGO_T_Beam_V1_2_SX1268");
#elif defined(BV5DJ_BOARD)
	strcat(webString, "BV5DJ BOARD");
#else
	strcat(webString, "UNKNOW BOARD");
#endif
	strcat(webString, "</td></tr>");

	char *temp_str = allocateStringMemory(512);
	if (temp_str)
	{
		snprintf(temp_str, 512, "<tr><td align=\"right\"><b>Firmware Version: </b></td><td align=\"left\"> V%s%s</td></tr>\n", VERSION, VERSION_BUILD);
		strcat(webString, temp_str);

		snprintf(temp_str, 512, "<tr><td align=\"right\"><b>RF Module: </b></td><td align=\"left\"> %s</td></tr>\n", RF_TYPE[config.rf_type]);
		strcat(webString, temp_str);

		snprintf(temp_str, 512, "<tr><td align=\"right\"><b>ESP32 Model: </b></td><td align=\"left\"> %s</td></tr>", ESP.getChipModel());
		strcat(webString, temp_str);

		snprintf(temp_str, 512, "<tr><td align=\"right\"><b>Revision: </b></td><td align=\"left\"> %d</td></tr>", ESP.getChipRevision());
		strcat(webString, temp_str);

		snprintf(temp_str, 512, "<tr><td align=\"right\"><b>Chip ID: </b></td><td align=\"left\"> %s</td></tr>", strCID);
		strcat(webString, temp_str);

		snprintf(temp_str, 512, "<tr><td align=\"right\"><b>Flash: </b></td><td align=\"left\">%d KByte</td></tr>", ESP.getFlashChipSize() / 1024);
		strcat(webString, temp_str);

		snprintf(temp_str, 512, "<tr><td align=\"right\"><b>PSRAM: </b></td><td align=\"left\">%.1f/%.1f KByte</td></tr>",
				 (float)ESP.getFreePsram() / 1024, (float)ESP.getPsramSize() / 1024);
		strcat(webString, temp_str);

		snprintf(temp_str, 512, "<tr><td align=\"right\"><b>FILE SYSTEM: </b></td><td align=\"left\">%.1f/%.1f KByte</td></tr>",
				 (float)LITTLEFS.usedBytes() / 1024, (float)LITTLEFS.totalBytes() / 1024);
		strcat(webString, temp_str);

		free(temp_str);
	}

	strcat(webString,
		"</table>"
		"</td><td width=\"2%\" style=\"border:unset;\"></td>"
		"<td width=\"49%\" style=\"border:unset;\">");

	strcat(webString,
		"<table>"
		"<th colspan=\"2\"><span><b>Developer/Support Information</b></span></th>\n"
		"<tr><td align=\"right\"><b>Author: </b></td><td align=\"left\">Mr.Somkiat Nakhonthai </td></tr>"
		"<tr><td align=\"right\"><b>Callsign: </b></td><td align=\"left\">HS5TQA,Atten,Nakhonthai</td></tr>\n"
		"<tr><td align=\"right\"><b>Country: </b></td><td align=\"left\">Bangkok,Thailand</td></tr>\n"
		"<tr><td align=\"right\"><b>Github: </b></td><td align=\"left\"><a href=\"https://github.com/nakhonthai\" target=\"_github\">https://github.com/nakhonthai</a></td></tr>"
		"<tr><td align=\"right\"><b>Youtube: </b></td><td align=\"left\"><a href=\"https://www.youtube.com/@HS5TQA\" target=\"_youtube\">https://www.youtube.com/@HS5TQA</a></td></tr>"
		"<tr><td align=\"right\"><b>Facebook: </b></td><td align=\"left\"><a href=\"https://www.facebook.com/atten\" target=\"_facebook\">https://www.facebook.com/atten</a></td></tr>"
		"<tr><td align=\"right\"><b>Chat: </b></td><td align=\"left\">Telegram:<a href=\"https://t.me/HS5TQA\" target=\"_line\">@HS5TQA</a> , WeChat:HS5TQA</td></tr>"
		"<tr><td align=\"right\"><b>Sponsors: </b></td><td align=\"left\"><a href=\"https://github.com/sponsors/nakhonthai\" target=\"_sponsor\">https://github.com/sponsors/nakhonthai</a></td></tr>"
		"<tr><td align=\"right\"><b>Donate: </b></td><td align=\"left\"><a href=\"https://www.paypal.me/0hs5tqa0\" target=\"_sponsor\">https://www.paypal.me/0hs5tqa0</a></td></tr>");

	strcat(webString,
		"</table>"
		"</td></tr></table><br />");

	strcat(webString, "<table style=\"text-align:unset;border-width:0px;background:unset\"><tr style=\"background:unset;\"><td width=\"49%\" style=\"border:unset;\">");

	strcat(webString,
		"<table>\n"
		"<th colspan=\"2\"><span><b>WiFi Status</b></span></th>\n"
		"<tr><td align=\"right\"><b>Mode:</b></td>\n"
		"<td align=\"left\">");
	uint8_t wifiMode = wifiModeEffective();
	if (wifiMode == WIFI_AP_FIX)
	{
		strcat(webString, "AP");
	}
	else if (wifiMode == WIFI_STA_FIX)
	{
		strcat(webString, "STA");
	}
	else if (wifiMode == WIFI_AP_STA_FIX)
	{
		strcat(webString, "AP+STA");
	}
	else
	{
		strcat(webString, "OFF");
	}
	uint8_t proto = 0;
	esp_wifi_get_protocol(WIFI_IF_STA, &proto);
	strcat(webString, " (802.11");
	if (proto & WIFI_PROTOCOL_11B)
		strcat(webString, "b");
	if (proto & WIFI_PROTOCOL_11G)
		strcat(webString, "g");
	if (proto & WIFI_PROTOCOL_11N)
		strcat(webString, "n");
	if (proto & WIFI_PROTOCOL_LR)
		strcat(webString, "lr");
	strcat(webString, ")");

	wifi_power_t wpr = WiFi.getTxPower();
	char wifipower[20] = "";
	if (wpr < 8)
	{
		strcpy(wifipower, "-1 dBm");
	}
	else if (wpr < 21)
	{
		strcpy(wifipower, "2 dBm");
	}
	else if (wpr < 29)
	{
		strcpy(wifipower, "5 dBm");
	}
	else if (wpr < 35)
	{
		strcpy(wifipower, "8.5 dBm");
	}
	else if (wpr < 45)
	{
		strcpy(wifipower, "11 dBm");
	}
	else if (wpr < 53)
	{
		strcpy(wifipower, "13 dBm");
	}
	else if (wpr < 61)
	{
		strcpy(wifipower, "15 dBm");
	}
	else if (wpr < 69)
	{
		strcpy(wifipower, "17 dBm");
	}
	else if (wpr < 75)
	{
		strcpy(wifipower, "18.5 dBm");
	}
	else if (wpr < 77)
	{
		strcpy(wifipower, "19 dBm");
	}
	else if (wpr < 80)
	{
		strcpy(wifipower, "19.5 dBm");
	}
	else
	{
		strcpy(wifipower, "20 dBm");
	}

	strcat(webString, "</td></tr>\n");

	char *temp_str1 = allocateStringMemory(512);
	if (temp_str1)
	{
		snprintf(temp_str1, 512, "<tr><td align=\"right\" width=\"30%%\"><b>MAC:</b></td>\n<td align=\"left\">%s</td></tr>\n", WiFi.macAddress().c_str());
		strcat(webString, temp_str1);
		snprintf(temp_str1, 512, "<tr><td align=\"right\"><b>Channel:</b></td>\n<td align=\"left\">%d</td></tr>\n", WiFi.channel());
		strcat(webString, temp_str1);

		snprintf(temp_str1, 512, "<tr><td align=\"right\"><b>TX Power:</b></td>\n<td align=\"left\">%s</td></tr>\n", wifipower);
		strcat(webString, temp_str1);

		snprintf(temp_str1, 512, "<tr><td align=\"right\"><b>SSID:</b></td>\n<td align=\"left\">%s</td></tr>\n", WiFi.SSID().c_str());
		strcat(webString, temp_str1);

		snprintf(temp_str1, 512, "<tr><td align=\"right\"><b>Local IP:</b></td>\n<td align=\"left\">%s</td></tr>\n", WiFi.localIP().toString().c_str());
		strcat(webString, temp_str1);

		snprintf(temp_str1, 512, "<tr><td align=\"right\"><b>Gateway IP:</b></td>\n<td align=\"left\">%s</td></tr>\n", WiFi.gatewayIP().toString().c_str());
		strcat(webString, temp_str1);
		snprintf(temp_str1, 512, "<tr><td align=\"right\"><b>DNS:</b></td>\n<td align=\"left\">%s</td></tr>\n", WiFi.dnsIP().toString().c_str());
		strcat(webString, temp_str1);

		free(temp_str1);
	}

	strcat(webString, "</table>\n");

	strcat(webString,
		"</td><td width=\"2%\" style=\"border:unset;\"></td>"
		"<td width=\"49%\" style=\"border:unset;\">"
		"<table>\n");
#ifdef PPPOS
	strcat(webString, "<th colspan=\"2\"><span><b>PPPoS Status</b></span></th>\n");

	char *temp_str2 = allocateStringMemory(512);
	if (temp_str2)
	{
		snprintf(temp_str2, 512, "<tr><td align=\"right\" width=\"30%%\"><b>Manufacturer:</b></td>\n<td align=\"left\">%s</td></tr>\n", pppStatus.manufacturer);
		strcat(webString, temp_str2);

		snprintf(temp_str2, 512, "<tr><td align=\"right\"><b>Model:</b></td>\n<td align=\"left\">%s</td></tr>\n", pppStatus.model);
		strcat(webString, temp_str2);

		snprintf(temp_str2, 512, "<tr><td align=\"right\"><b>IMEI:</b></td>\n<td align=\"left\">%s</td></tr>\n", pppStatus.imei);
		strcat(webString, temp_str2);
		snprintf(temp_str2, 512, "<tr><td align=\"right\"><b>IMSI:</b></td>\n<td align=\"left\">%s</td></tr>\n", pppStatus.imsi);
		strcat(webString, temp_str2);

		snprintf(temp_str2, 512, "<tr><td align=\"right\"><b>Operator:</b></td>\n<td align=\"left\">%s</td></tr>\n", pppStatus.oper);
		strcat(webString, temp_str2);

		if (pppStatus.rssi <= -127)
			snprintf(temp_str2, 512, "<tr><td align=\"right\"><b>RSSI:</b></td>\n<td align=\"left\">N/A</td></tr>\n");
		else
			snprintf(temp_str2, 512, "<tr><td align=\"right\"><b>RSSI:</b></td>\n<td align=\"left\">%d dBm</td></tr>\n", pppStatus.rssi);
		strcat(webString, temp_str2);

		snprintf(temp_str2, 512, "<tr><td align=\"right\"><b>IP:</b></td>\n<td align=\"left\">%s</td></tr>\n", IPAddress(pppStatus.ip).toString().c_str());
		strcat(webString, temp_str2);

		snprintf(temp_str2, 512, "<tr><td align=\"right\"><b>Gateway:</b></td>\n<td align=\"left\">%s</td></tr>\n", IPAddress(pppStatus.gateway).toString().c_str());
		strcat(webString, temp_str2);
		free(temp_str2);
	}

// strcat(webString, "<tr><td align=\"right\"><b>DNS:</b></td>\n");
// strcat(webString, "<td align=\"left\">%s</td></tr>\n", IPAddress(pppStatus.dns).toString().c_str());
#endif
	strcat(webString,
		"</table>\n"
		"</td></tr></table><br />");

// strcat(webString, "<table style=\"text-align:unset;border-width:0px;background:unset\"><tr style=\"background:unset;\"><td width=\"96%\" style=\"border:unset;\">");
#ifndef NO_OTA
	strcat(webString,
		"<form method='POST' action='#' enctype='multipart/form-data' id='upload_form' class=\"form-horizontal\">\n"
		"<table>"
		"<th colspan=\"2\"><span><b>Manual Firmware Update</b></span></th>\n"
		"<tr><td align=\"right\"><b>File:</b></td><td align=\"left\"><input id=\"file\" name=\"update\" type=\"file\" onchange='sub(this)' /></td></tr>\n"
		"<tr><td align=\"right\"><b>Progress:</b></td><td><div id='prgbar'><div id='bar' style=\"width: 0px;\"><label id='prg'></label></div></div></td></tr>\n"
		"<tr><td align=\"right\"><b>Support Firmware:</b></td><td align=\"left\"><a target=\"_download\" href=\"https://github.com/nakhonthai/ESP32APRS_LoRa/releases\">https://github.com/nakhonthai/ESP32APRS_LoRa/releases</a></td></tr>\n");
	
	strcat(webString,
		"<tr><td colspan=\"2\" align=\"right\"><div class=\"col-sm-3 col-xs-4\"><input type='submit' class=\"btn btn-danger\" id=\"update_sumbit\" value='Firmware UpLoad'></div></td></tr>\n"
		"</table><br />\n"
		"</form>\n");
	// strcat(webString, "</td></tr></table><br />");

	strcat(webString, "<script>"
					  "function sub(obj){"
					  "var fileName = obj.value.split('\\\\');"
					  "document.getElementById('file-input').innerHTML = '   '+ fileName[fileName.length-1];"
					  "};"
					  "$('form').submit(function(e){"
					  "e.preventDefault();"
					  "var form = $('#upload_form')[0];"
					  "var data = new FormData(form);"
					  "document.getElementById('update_sumbit').disabled = true;"
					  "$.ajax({"
					  "url: '/update',"
					  "type: 'POST',"
					  "data: data,"
					  "contentType: false,"
					  "processData:false,"
					  "xhr: function() {"
					  "var xhr = new window.XMLHttpRequest();"
					  "xhr.upload.addEventListener('progress', function(evt) {"
					  "if (evt.lengthComputable) {"
					  "var per = evt.loaded / evt.total;"
					  "$('#prg').html(Math.round(per*100) + '%');"
					  "$('#bar').css('width',Math.round(per*100) + '%');"
					  "}"
					  "}, false);"
					  "return xhr;"
					  "},"
					  "success:function(d, s) {"
					  "alert('Wait for system reboot 10sec');"
					  "},"
					  "error: function (a, b, c) {"
					  "}"
					  "});"
					  "});"
					  "</script>");

	{
		char ota_url_buf[200];
		snprintf(ota_url_buf, sizeof(ota_url_buf), "http://fw.nakhonthai.net/LoRa/%s", FirmwareOTA);

		// Derive the board-specific firmware name prefix (FirmwareOTA minus the
		// trailing "_V<ver><build>.bin") so the client JS can rebuild the filename
		// for a newer release once /check_version reports one is available.
		char FirmwarePrefix[50] = "";
		{
			char suffix[40];
			snprintf(suffix, sizeof(suffix), "_V%s%s.bin", verNoDot, VERSION_BUILD);
			size_t suffixLen = strlen(suffix);
			size_t fwLen = strlen(FirmwareOTA);
			if (fwLen > suffixLen)
			{
				size_t prefixLen = fwLen - suffixLen;
				if (prefixLen >= sizeof(FirmwarePrefix))
					prefixLen = sizeof(FirmwarePrefix) - 1;
				memcpy(FirmwarePrefix, FirmwareOTA, prefixLen);
				FirmwarePrefix[prefixLen] = '\0';
			}
		}

		strcat(webString,
		"<table>"
		"<th colspan=\"2\"><span><b>OTA Online Firmware Update</b></span></th>\n");
		char ota_row[512];
		snprintf(ota_row, sizeof(ota_row),
			"<tr><td align=\"right\"><b>Firmware File:</b></td><td align=\"left\"><a id=\"fw_file_link\" href=\"%s\" target=\"_blank\">%s</a></td></tr>\n",
			ota_url_buf, FirmwareOTA);
		strcat(webString, ota_row);
		snprintf(ota_row, sizeof(ota_row),
			"<tr><td align=\"right\"><b>Current Version:</b></td><td align=\"left\">V%s%s</td></tr>\n",
			VERSION, VERSION_BUILD);
		strcat(webString, ota_row);
		strcat(webString, "<tr><td align=\"right\"><b>Status:</b></td><td><span id='ota_prg'>Ready</span></td></tr>\n");
		snprintf(ota_row, sizeof(ota_row),
			"<tr><td colspan=\"2\" align=\"right\"><div class=\"col-sm-3 col-xs-4\">"
			"<input type='hidden' id='ota_url' value='%s'>"
			"<input type='hidden' id='fw_prefix' value='%s'>"
			"<input type='button' class=\"btn btn-danger\" id=\"check_ver_btn\" value='Check New Version'>"
			"<input type='button' class=\"btn btn-danger\" id=\"ota_sumbit\" value='Firmware Update'>"
			"</div></td></tr>\n",
			ota_url_buf, FirmwarePrefix);
		strcat(webString, ota_row);
		strcat(webString, "</table><br />\n");
	}

	// strcat(webString, "<table>");
	// strcat(webString, "<th colspan=\"2\"><span><b>Check for New Version</b></span></th>\n");
	// strcat(webString, "<tr><td align=\"right\"><b>Update Server:</b></td><td align=\"left\"><a href=\"" VERSION_CHECK_URL "\" target=\"_blank\">" VERSION_CHECK_URL "</a></td></tr>\n");
	// strcat(webString, "<tr><td align=\"right\"><b>Status:</b></td><td align=\"left\"><span id='ver_check_result'>-</span></td></tr>\n");
	// strcat(webString, "<tr><td colspan=\"2\" align=\"right\"><div class=\"col-sm-3 col-xs-4\"><input type='button' class=\"btn btn-danger\" id=\"check_ver_btn\" value='Check New Version'></div></td></tr>\n");
	// strcat(webString, "</table><br />\n");

	strcat(webString, "<script>"
					  "document.getElementById('check_ver_btn').addEventListener('click', function(){"
					  "document.getElementById('check_ver_btn').disabled = true;"
					  "document.getElementById('ota_prg').innerHTML = 'Checking...';"
					  "$.ajax({"
					  "url: '/check_version',"
					  "type: 'GET',"
					  "dataType: 'json',"
					  "success: function(d) {"
					  "document.getElementById('check_ver_btn').disabled = false;"
					  "if (d.update_available) {"
					  "var noDotVer = d.latest_version.replace(/\\./g, '');"
					  "var prefix = document.getElementById('fw_prefix').value;"
					  "var newFile = prefix + '_V' + noDotVer + d.latest_build + '.bin';"
					  "var newUrl = 'http://fw.nakhonthai.net/LoRa/' + newFile;"
					  "var fwLink = document.getElementById('fw_file_link');"
					  "fwLink.href = newUrl;"
					  "fwLink.innerHTML = newFile;"
					  "document.getElementById('ota_url').value = newUrl;"
					  "document.getElementById('ota_prg').innerHTML = 'New version available: V' + d.latest_version + d.latest_build + ' (' + d.latest_date + ') - firmware link updated.';"
					  "} else {"
					  "document.getElementById('ota_prg').innerHTML = 'You are using the latest version.';"
					  "}"
					  "},"
					  "error: function(a, b, c) {"
					  "document.getElementById('check_ver_btn').disabled = false;"
					  "document.getElementById('ota_prg').innerHTML = 'Error checking version: ' + c;"
					  "}"
					  "});"
					  "});"
					  "</script>");

	strcat(webString, "<script>"
					  "document.getElementById('ota_sumbit').addEventListener('click', function(){"
					  "if (!confirm('Download and install firmware from URL?\\n' + document.getElementById('ota_url').value)) return;"
					  "document.getElementById('ota_sumbit').disabled = true;"
					  "document.getElementById('ota_prg').innerHTML = 'Downloading... Please wait ~30 sec';"
					  "$.ajax({"
					  "url: '/ota_url',"
					  "type: 'POST',"
					  "data: { url: document.getElementById('ota_url').value },"
					  "success: function(d, s) {"
					  "document.getElementById('ota_prg').innerHTML = 'Update started. Rebooting...';"
					  "alert('OTA update started. Wait for system reboot (~30sec).');"
					  "},"
					  "error: function(a, b, c) {"
					  "document.getElementById('ota_prg').innerHTML = 'Error: ' + c;"
					  "document.getElementById('ota_sumbit').disabled = false;"
					  "alert('OTA update failed: ' + c);"
					  "}"
					  "});"
					  "});"
					  "</script>");
#endif
	strcat(webString, "</body></html>\n");

	AsyncWebServerResponse *response = beginHtmlResponse(request, webString, strlen(webString));
	response->addHeader("About", "content");
	response->addHeader("Cache-Control", "no-cache");
	request->send(response);
}

void handle_gnss(AsyncWebServerRequest *request)
{
	// The whole page is assembled in one heap buffer. allocateStringMemory()
	// returns exactly the requested size when PSRAM is missing (the NAWS4 board
	// fails PSRAM init), so every append is bounds checked instead of strcat.
	const size_t cap = 16384;
	char *webString = allocateStringMemory(cap);
	if (!webString)
	{
		request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
		return;
	}
	size_t len = 0;
	auto add = [&](const char *s)
	{
		if (s == NULL)
			return;
		size_t n = strlen(s);
		if (len + n >= cap)
			return;
		memcpy(webString + len, s, n);
		len += n;
		webString[len] = '\0';
	};
	auto addf = [&](const char *fmt, ...)
	{
		// Format straight into the page buffer: the previous 320 byte temp buffer
		// cut longer fragments in half, which broke the HTML at the NMEA counter
		// card ("</spa") and swallowed everything after it, including the
		// terminal textarea.
		if (len + 1 >= cap)
			return;
		size_t room = cap - len;
		va_list ap;
		va_start(ap, fmt);
		int n = vsnprintf(webString + len, room, fmt, ap);
		va_end(ap);
		if (n < 0)
			return;
		len += ((size_t)n < room) ? (size_t)n : (room - 1);
		webString[len] = '\0';
	};

	add("<!DOCTYPE html><html lang='th'><head><meta charset='utf-8'>"
		"<meta name='viewport' content='width=device-width,initial-scale=1'>"
		"<title>GNSS Monitor</title><style>");
	add("*{box-sizing:border-box}"
		"body{margin:0;font:14px/1.4 system-ui,'Segoe UI',Roboto,sans-serif;background:#0f172a;color:#e2e8f0}"
		"header{display:flex;align-items:center;gap:10px;flex-wrap:wrap;padding:12px 16px;"
		"background:linear-gradient(90deg,#0e7490,#155e75)}"
		"h1{margin:0;font-size:17px;font-weight:600;letter-spacing:.4px}.sp{flex:1}"
		".badge{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;"
		"background:rgba(2,6,23,.55);font-size:12px}"
		".dot{display:inline-block;width:8px;height:8px;border-radius:50%;background:#64748b}"
		".dot.on{background:#22c55e}.dot.off{background:#ef4444}.dot.warn{background:#f59e0b}"
		"main{display:grid;gap:12px;padding:14px;grid-template-columns:repeat(auto-fit,minmax(190px,1fr))}"
		".card{background:#111c33;border:1px solid #1e293b;border-radius:12px;padding:12px 14px}"
		".k{display:block;margin-bottom:6px;font-size:11px;letter-spacing:.08em;text-transform:uppercase;color:#7c8aa5}"
		".v{font-family:ui-monospace,Consolas,monospace;font-size:22px;font-weight:600;"
		"font-variant-numeric:tabular-nums;min-height:31px}"
		".v small{font-size:12px;font-weight:400;color:#94a3b8}"
		".s{margin-top:5px;font-size:12px;color:#94a3b8;min-height:17px}.wide{grid-column:span 2}"
		".wide4{grid-column:1/-1}"
		".t{margin-top:5px;font-size:12px;color:#94a3b8}"
		".hd{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin-bottom:6px}"
		"@media(max-width:700px){.wide{grid-column:1/-1}}"
		".arrow{display:inline-block;color:#38bdf8;transition:transform .25s}"
		".chip{display:inline-block;margin:2px 4px 0 0;padding:2px 9px;border-radius:999px;"
		"background:#1e293b;color:#64748b;font-size:11px}"
		".chip.ok{background:#164e63;color:#67e8f9}"
		".sats{display:flex;align-items:flex-end;gap:7px;overflow-x:auto;padding-bottom:2px}"
		".sb{display:flex;flex-direction:column;align-items:center;justify-content:flex-end;min-width:26px}"
		".bw{display:flex;align-items:flex-end;width:15px;height:84px;border-radius:4px;"
		"background:#1e293b;overflow:hidden}"
		".bw i{display:block;width:100%;border-radius:3px 3px 0 0;transition:height .3s}"
		".sv{font:10px ui-monospace,Consolas,monospace;color:#cbd5e1;margin-bottom:3px}"
		".sn{font:10px ui-monospace,Consolas,monospace;color:#94a3b8;margin-top:4px}"
		"details{margin:0 14px 16px;padding:10px 14px;background:#111c33;border:1px solid #1e293b;border-radius:12px}"
		"summary{cursor:pointer;font-size:13px;color:#cbd5e1}"
		"textarea{display:block;width:100%;max-width:100%;min-width:0;height:260px;min-height:120px;"
		"margin-top:2px;padding:8px;border-radius:8px;border:1px solid #1e293b;box-sizing:border-box;"
		"background:#020617;color:#86efac;font:12px ui-monospace,Consolas,monospace;resize:vertical}"
		"button{margin-left:6px;padding:4px 10px;border:0;border-radius:7px;background:#1e293b;"
		"color:#cbd5e1;font-size:12px;cursor:pointer}"
		"button:hover{background:#334155}a{color:#38bdf8;text-decoration:none}"
		"</style></head><body>");

	add("<header><h1>GNSS Monitor</h1><div class='sp'></div>"
		"<span class='badge'><i class='dot' id='wsdot'></i><span id='ws_status'>connecting...</span></span>"
		"<span class='badge'><i class='dot' id='fixdot'></i><span id='fixtxt'>NO FIX</span></span></header><main>");

	add("<div class='card wide'><span class='k'>Latitude</span><div class='v' id='lat'>--</div>"
		"<div class='s' id='latd'>--</div></div>");
	add("<div class='card wide'><span class='k'>Longitude</span><div class='v' id='lng'>--</div>"
		"<div class='s' id='lngd'>--</div></div>");
	add("<div class='card'><span class='k'>Altitude</span>"
		"<div class='v'><span id='alt'>--</span> <small>m</small></div>"
		"<div class='s'><span id='altft'>--</span> ft &middot; geoid <span id='geo'>--</span> m</div></div>");
	add("<div class='card'><span class='k'>Speed</span>"
		"<div class='v'><span id='spd'>--</span> <small>km/h</small></div>"
		"<div class='s'><span id='kn'>--</span> kn &middot; <span id='mph'>--</span> mph</div></div>");
	add("<div class='card'><span class='k'>Course</span>"
		"<div class='v'><span class='arrow' id='arrow'>&#10148;</span> <span id='csd'>--</span>&deg;</div>"
		"<div class='s' id='csdt'>--</div></div>");
	add("<div class='card'><span class='k'>Fix quality</span><div class='v' id='fixq' style='font-size:18px'>--</div>"
		"<div class='s' id='acc'>no GST data</div></div>");
	add("<div class='card'><span class='k'>Satellites</span><div class='v'>"
		"<span id='sats'>--</span> <small id='inview'></small></div><div class='s' id='snr'>no signal data</div></div>");
	add("<div class='card'><span class='k'>DOP</span><div class='v' id='hdop'>--</div>"
		"<div class='s'><span id='hdopp'>--</span> &middot; <span id='dop'>H - V - P -</span></div></div>");
	add("<div class='card'><span class='k'>UTC time (NMEA)</span><div class='v' id='utc'>--:--:--</div>"
		"<div class='s' id='date'>--</div></div>");
	add("<div class='card'><span class='k'>Device clock</span><div class='v' id='dev'>--:--:--</div>"
		"<div class='s' id='devd'>--</div></div>");
	add("<div class='card'><span class='k'>Last fix</span>"
		"<div class='v'><span id='age'>--</span> <small>s ago</small></div>"
		"<div class='s'><a id='mapa'>no fix</a></div></div>");
	add("<div class='card'><span class='k'>Source</span><div class='v' id='talker' style='font-size:18px'>--</div>"
		"<div class='s'>checksum <span id='csum'>0 ok / 0 bad</span></div></div>");
	// Satellite SNR bars: full width so the rows flow into columns on wide screens.
	add("<div class='card wide4'><span class='k'>Satellite signal (SNR dB-Hz)</span>"
		"<div class='sats' id='sats2'><span class='s'>waiting for GSV...</span></div></div>");

	addf("<div class='card wide'><span class='k'>NMEA sentences received</span>"
		"<span class='chip' id='c_GGA'>GGA 0</span><span class='chip' id='c_RMC'>RMC 0</span>"
		"<span class='chip' id='c_GSA'>GSA 0</span><span class='chip' id='c_GSV'>GSV 0</span>"
		"<span class='chip' id='c_GLL'>GLL 0</span><span class='chip' id='c_VTG'>VTG 0</span>"
		"<span class='chip' id='c_ZDA'>ZDA 0</span><span class='chip' id='c_GST'>GST 0</span>"
		"<span class='chip' id='c_TXT'>TXT 0</span>"
		"<div class='s'>GNSS enable = <b id='en'>%d</b> &middot; <span id='txt'>-</span></div></div>",
		 (int)config.gnss_enable);

	// Always visible terminal. The old markup wrapped an empty <details> around a
	// summary while the textarea sat outside it, and "grid-column:span 4" forced
	// implicit grid columns that pushed the textarea off screen once the window
	// was narrower than four columns.
	add("<div class='card wide4'><div class='hd'>"
		"<span class='k' style='margin:0'>NMEA terminal <span class='s' id='cnt'></span></span>"
		"<span class='sp'></span>"
		"<button id='pbtn' onclick='togglePause(event)'>pause</button>"
		"<button onclick='clearLog(event)'>clear</button></div>"
		"<textarea id='raw_txt' readonly></textarea></div></main>");
	

	add("<script>var ws,cnt={},lines=0,paused=false,fixOK=false,lastFix=0,cOk=0,cBad=0,snr={},"
		"satTmp={},ivw={},satT=0;"
		"var st={lat:0,lng:0,alt:0,geoid:0,spdKn:0,spdKmh:0,csd:0,hdop:0,vdop:0,pdop:0,"
		"satsUsed:0,inView:0,fixQ:0,utc:'',date:'',mode:'',stdLat:0,stdLon:0,talker:'--',txt:''};"
		"var PFX={GP:'G',GL:'R',GA:'E',GB:'C',BD:'C',GQ:'J',GN:'N'};");
	addf("var devTs=%llu,devT0=Date.now();", (unsigned long long)time(NULL));
	addf("var en=%d;", (int)config.gnss_enable);
	add("function $(i){return document.getElementById(i)}"
		"function p2(n){return('0'+n).slice(-2)}"
		"function dm2deg(v,h){if(!v)return 0;var a=parseFloat(v);if(isNaN(a))return 0;"
		"var d=Math.floor(a/100),m=a-d*100,g=d+m/60;return(h==='S'||h==='W')?-g:g}"
		"function dms(v,lat){var a=Math.abs(v),d=Math.floor(a),m=(a-d)*60,mi=Math.floor(m),s=(m-mi)*60;"
		"return d+'\\u00B0'+p2(mi)+String.fromCharCode(39)+(s<10?'0':'')+s.toFixed(2)+String.fromCharCode(34)"
		"+(lat?(v>=0?'N':'S'):(v>=0?'E':'W'))}"
		"function cmp(d){var c=['N','NNE','NE','ENE','E','ESE','SE','SSE','S','SSW','SW','WSW','W','WNW','NW','NNW'];"
		"return c[Math.round((((d%360)+360)%360)/22.5)%16]}"
		"function ql(h){if(!(h>0))return['n/a','#94a3b8'];if(h<1)return['ideal','#22c55e'];"
		"if(h<2)return['excellent','#34d399'];if(h<5)return['good','#a3e635'];"
		"if(h<10)return['moderate','#f59e0b'];return['poor','#ef4444']}"
		"function qname(q){var n=['no fix','GPS fix','DGPS','PPS','RTK fixed','RTK float','estimated','manual','simulation'];"
		"return n[q]||('quality '+q)}"
		"function fmtT(v){if(!v)return '--:--:--';var s=String(v).split('.')[0];"
		"if(s.length<6)s=('000000'+s).slice(-6);return s.substr(0,2)+':'+s.substr(2,2)+':'+s.substr(4,2)}"
		"function num(v,d){var n=parseFloat(v);return isNaN(n)?d:n}");

	add("function parseLine(raw){var line=String(raw).replace(/[\\r\\n]+$/,'');"
		"var star=line.indexOf('*');if(line.charAt(0)!=='$'||star<0)return '';"
		"var body=line.substring(1,star),want=parseInt(line.substr(star+1,2),16),sum=0;"
		"for(var i=0;i<body.length;i++)sum^=body.charCodeAt(i);"
		"if(sum===want)cOk++;else{cBad++;return ''}"
		"var f=body.split(','),t=f[0].substr(2);st.talker=f[0].substr(0,2);"
		"if(t==='GGA'){"
		"st.fixQ=num(f[6],0);if(f[1])st.utc=f[1];"
		"if(f[2]&&f[3])st.lat=dm2deg(f[2],f[3]);if(f[4]&&f[5])st.lng=dm2deg(f[4],f[5]);"
		"if(f[7]!=='')st.satsUsed=num(f[7],st.satsUsed);"
		"if(f[8]!=='')st.hdop=num(f[8],st.hdop);if(f[9]!=='')st.alt=num(f[9],st.alt);"
		"if(f[11]!=='')st.geoid=num(f[11],st.geoid);"
		"if(st.fixQ>0){fixOK=true;lastFix=Date.now()}}"
		"else if(t==='RMC'){var act=(f[2]==='A');if(f[1])st.utc=f[1];"
		"if(f[3]&&f[4])st.lat=dm2deg(f[3],f[4]);if(f[5]&&f[6])st.lng=dm2deg(f[5],f[6]);"
		"if(f[7]!=='')st.spdKn=num(f[7],st.spdKn);if(f[8]!=='')st.csd=num(f[8],st.csd);"
		"if(f[9]&&f[9].length===6){var yy=parseInt(f[9].substr(4,2),10);"
		"st.date=(yy<80?2000+yy:1900+yy)+'-'+f[9].substr(2,2)+'-'+f[9].substr(0,2)}"
		"if(f[12])st.mode=f[12];"
		"if(act){fixOK=true;lastFix=Date.now()}}"
		"else if(t==='GSA'){var used=0;for(var i=3;i<=14;i++)if(num(f[i],0))used++;"
		"if(used)st.satsUsed=used;if(f[2])st.mode=f[2]==='3'?'3D':(f[2]==='2'?'2D':'1');"
		"if(f[15]!=='')st.pdop=num(f[15],st.pdop);if(f[16]!=='')st.hdop=num(f[16],st.hdop);"
		"if(f[17]!=='')st.vdop=num(f[17],st.vdop)}"
		"else if(t==='GSV'){var tk=st.talker,m1=num(f[1],1),m2=num(f[2],1);"
		"if(!snr[tk]||m2===1){snr[tk]=[];satTmp[tk]=[]}"
		"ivw[tk]=num(f[3],0);st.inView=0;for(var q in ivw)st.inView+=ivw[q];"
		"for(var j=4;j+3<f.length;j+=4){var prn=num(f[j],0),s=num(f[j+3],0);"
		"if(prn){satTmp[tk].push([prn,s]);if(s>0)snr[tk].push(s)}}"
		"if(m2>=m1&&Date.now()-satT>800){satT=Date.now();drawSats()}}"
		"else if(t==='GLL'){if(f[1]&&f[2])st.lat=dm2deg(f[1],f[2]);if(f[3]&&f[4])st.lng=dm2deg(f[3],f[4]);"
		"if(f[6]==='A'){fixOK=true;lastFix=Date.now()}}"
		"else if(t==='VTG'){if(f[1]!=='')st.csd=num(f[1],st.csd);"
		"if(f[5]!=='')st.spdKn=num(f[5],st.spdKn);if(f[7]!=='')st.spdKmh=num(f[7],st.spdKmh)}"
		"else if(t==='ZDA'){if(f[1])st.utc=f[1];if(f[2]&&f[3]&&f[4])st.date=f[4]+'-'+p2(f[3])+'-'+p2(f[2])}"
		"else if(t==='GST'){st.stdLat=num(f[5],st.stdLat);st.stdLon=num(f[6],st.stdLon)}"
		"else if(t==='TXT'){st.txt=f.slice(4).join(' ').trim()}"
		"return t}");

	add("function drawChips(){var k=['GGA','RMC','GSA','GSV','GLL','VTG','ZDA','GST','TXT'];"
		"for(var i=0;i<k.length;i++){var e=$('c_'+k[i]);if(!e)continue;var n=cnt[k[i]]||0;"
		"e.textContent=k[i]+' '+n;e.className='chip'+(n?' ok':'')}"
		"$('cnt').textContent=lines+' lines'}");
	add("function drawSats(){var box=$('sats2'),rows=[],k,i,a,p;"
		"for(k in satTmp){a=satTmp[k];p=PFX[k]||'N';"
		"for(i=0;i<a.length;i++)rows.push([p+(a[i][0]<10?'0':'')+a[i][0],a[i][1]])}"
		"rows.sort(function(x,y){return y[1]-x[1]});if(rows.length>16)rows.length=16;"
		"box.textContent='';"
		"for(i=0;i<rows.length;i++){var v=rows[i][1],"
		"d=document.createElement('div');d.className='sb';"
		"var n=document.createElement('span');n.className='sn';n.textContent=rows[i][0];"
		"var w=document.createElement('span');w.className='bw';"
		"var b=document.createElement('i');b.style.height=Math.min(100,Math.round(v*2))+'%';"
		"b.style.background=v>=40?'#22c55e':v>=30?'#a3e635':v>=20?'#f59e0b':v>0?'#ef4444':'#334155';"
		"var s=document.createElement('span');s.className='sv';s.textContent=v;"
		"w.appendChild(b);d.appendChild(s);d.appendChild(w);d.appendChild(n);box.appendChild(d)}"
		"if(!rows.length)box.textContent='no GSV data'}");
	add("function render(){"
		"$('lat').textContent=fixOK?st.lat.toFixed(5):'--';$('latd').textContent=fixOK?dms(st.lat,1):'--';"
		"$('lng').textContent=fixOK?st.lng.toFixed(5):'--';$('lngd').textContent=fixOK?dms(st.lng,0):'--';"
		"$('alt').textContent=fixOK?st.alt.toFixed(1):'--';"
		"$('altft').textContent=fixOK?Math.round(st.alt*3.28084):'--';"
		"$('geo').textContent=st.geoid?st.geoid.toFixed(1):'--';"
		"var kmh=st.spdKmh||st.spdKn*1.852;"
		"$('spd').textContent=fixOK?kmh.toFixed(1):'--';$('kn').textContent=fixOK?(kmh/1.852).toFixed(1):'--';"
		"$('mph').textContent=fixOK?(kmh/1.609344).toFixed(1):'--';"
		"$('csd').textContent=fixOK?st.csd.toFixed(0):'--';$('csdt').textContent=fixOK?cmp(st.csd):'--';"
		"$('arrow').style.transform='rotate('+(fixOK?st.csd:0)+'deg)';"
		"$('fixq').textContent=fixOK?(qname(st.fixQ)+(st.mode?' '+st.mode:'')):'no fix';"
		"$('fixq').style.color=fixOK?'#22c55e':'#ef4444';"
		"$('acc').textContent=(st.stdLat||st.stdLon)?('GST +-'+Math.max(st.stdLat,st.stdLon).toFixed(2)+' m'):'no GST data';"
		"$('sats').textContent=st.satsUsed;"
		"$('inview').textContent=st.inView?('of '+st.inView+' in view'):'';"
		"var mx=0,avg=0,n=0;for(var k in snr){var a=snr[k];for(var i=0;i<a.length;i++){"
		"n++;avg+=a[i];if(a[i]>mx)mx=a[i]}}"
		"$('snr').textContent=mx?('SNR max '+mx+', avg '+(avg/n).toFixed(0)+' dB-Hz'):'no signal data';"
		"var q=ql(st.hdop);"
		"$('hdop').textContent=st.hdop?st.hdop.toFixed(2):'--';"
		"$('hdopp').textContent=q[0];$('hdopp').style.color=q[1];"
		"$('dop').textContent='H '+(st.hdop?st.hdop.toFixed(1):'-')+' V '+(st.vdop?st.vdop.toFixed(1):'-')"
		"+' P '+(st.pdop?st.pdop.toFixed(1):'-');"
		"$('utc').textContent=fmtT(st.utc);$('date').textContent=st.date||'--';"
		"var d=new Date(devTs*1000+(Date.now()-devT0));"
		"$('dev').textContent=p2(d.getHours())+':'+p2(d.getMinutes())+':'+p2(d.getSeconds());"
		"$('devd').textContent=d.toLocaleDateString();"
		"$('age').textContent=fixOK?((Date.now()-lastFix)/1000).toFixed(0):'--';"
		"$('talker').textContent=st.talker;$('csum').textContent=cOk+' ok / '+cBad+' bad';"
		"$('txt').textContent=st.txt||'-';$('en').textContent=en;"
		"$('fixdot').className='dot '+(fixOK?'on':'off');$('fixtxt').textContent=fixOK?'FIX':'NO FIX';"
		"var a=$('mapa');if(fixOK){a.href='https://www.openstreetmap.org/?mlat='+st.lat.toFixed(5)"
		"+'&mlon='+st.lng.toFixed(5)+'#map=16/'+st.lat.toFixed(5)+'/'+st.lng.toFixed(5);"
		"a.textContent='open map'}else{a.removeAttribute('href');a.textContent='no fix'}}");

	add("function onNmea(txt){var ta=$('raw_txt');"
		"if(!paused){ta.value+=txt;if(ta.value.length>16000)ta.value=ta.value.slice(-12000);"
		"ta.scrollTop=ta.scrollHeight}"
		"var ls=txt.split(/[\\r\\n]+/);for(var i=0;i<ls.length;i++){"
		"var t=parseLine(ls[i]);if(t){cnt[t]=(cnt[t]||0)+1;lines++}}"
		"drawChips();render()}");
	add("function connect(){ws=new WebSocket('ws://'+location.hostname+':81/ws_gnss');"
		"ws.onopen=function(){$('ws_status').textContent='connected';$('wsdot').className='dot on'};"
		"ws.onclose=function(){$('ws_status').textContent='disconnected - retrying';"
		"$('wsdot').className='dot off';setTimeout(connect,3000)};"
		"ws.onerror=function(){$('ws_status').textContent='websocket error (port 81?)'};"
		"ws.onmessage=function(ev){try{onNmea(ev.data)}catch(e){console.log('nmea',e)}}}");
	add("function togglePause(e){e.preventDefault();paused=!paused;"
		"$('pbtn').textContent=paused?'resume':'pause'}"
		"function clearLog(e){e.preventDefault();$('raw_txt').value='';cnt={};lines=0;drawChips()}"
		"setInterval(function(){if(fixOK)$('age').textContent=((Date.now()-lastFix)/1000).toFixed(0)},1000);"
		"connect();</script></body></html>");

	if (len >= cap - 1)
		log_e("GNSS page truncated at %u byte (cap %u) - the terminal would be cut off",
			  (unsigned int)len, (unsigned int)cap);
	else
		log_d("GNSS page: %u byte", (unsigned int)len);

	AsyncWebServerResponse *response = beginHtmlResponse(request, webString, strlen(webString));
	response->addHeader("GNSS", "content");
	response->addHeader("Cache-Control", "no-cache");
	request->send(response);
}

// Escapes the characters that would break the APRS info markup.
static void aprsHtmlEscape(const char *in, size_t inLen, char *out, size_t outSize)
{
	size_t o = 0;
	if (outSize == 0)
		return;
	for (size_t i = 0; i < inLen && in[i] != '\0' && o + 6 < outSize; i++)
	{
		const char *rep = NULL;
		switch (in[i])
		{
		case '<':
			rep = "&lt;";
			break;
		case '>':
			rep = "&gt;";
			break;
		case '&':
			rep = "&amp;";
			break;
		case '"':
			rep = "&quot;";
			break;
		default:
			break;
		}
		if (rep != NULL)
		{
			size_t n = strlen(rep);
			memcpy(out + o, rep, n);
			o += n;
		}
		else if ((unsigned char)in[i] >= 32 || in[i] == '\t')
		{
			out[o++] = in[i];
		}
	}
	out[o] = '\0';
}

// Splits a stored TNC2 packet (src>dst,path:info) and runs the APRS parser on
// it, so the popup shows exactly what the LAST HEARD table received.
static bool aprsDecodePkg(const pkgListType &pkg, struct pbuf_t &aprs, ParseAPRS &aprsParse,
						  char *src, size_t srcSize, char *dst, size_t dstSize,
						  char *path, size_t pathSize)
{
	src[0] = '\0';
	dst[0] = '\0';
	path[0] = '\0';
	if (pkg.raw == NULL || pkg.length == 0)
		return false;

	memset(&aprs, 0, sizeof(pbuf_t));
	size_t len = pkg.length;
	if (len > sizeof(aprs.data) - 1)
		len = sizeof(aprs.data) - 1;
	aprs.buf_len = sizeof(aprs.data);
	aprs.packet_len = (int)len;
	memcpy(aprs.data, pkg.raw, len);
	aprs.data[len] = '\0';

	const char *pos_gt = strchr(aprs.data, '>');
	const char *pos_colon = strchr(aprs.data, ':');
	if (pos_gt == NULL || pos_colon == NULL || pos_colon <= pos_gt)
		return false;

	int start_dst = (int)(pos_gt - aprs.data);
	int start_info = (int)(pos_colon - aprs.data);
	if (start_dst <= 0 || start_dst >= (int)srcSize - 1 || start_info <= start_dst + 1)
		return false;
	memcpy(src, aprs.data, start_dst);
	src[start_dst] = '\0';

	const char *pos_comma = strchr(aprs.data, ',');
	int end_ssid = pos_comma ? (int)(pos_comma - aprs.data) : start_info;
	if (end_ssid <= start_dst || end_ssid > start_info)
		end_ssid = start_info;
	int dst_len = end_ssid - start_dst - 1;
	if (dst_len < 0 || dst_len >= (int)dstSize)
		return false;
	memcpy(dst, aprs.data + start_dst + 1, dst_len);
	dst[dst_len] = '\0';

	if (end_ssid < start_info)
	{
		int plen = start_info - end_ssid - 1;
		if (plen >= (int)pathSize)
			plen = (int)pathSize - 1;
		memcpy(path, aprs.data + end_ssid + 1, plen);
		path[plen] = '\0';
	}

	const char *pos_dash = strchr(aprs.data + start_dst, '-');
	if (pos_dash != NULL && pos_dash > aprs.data + end_ssid)
		pos_dash = NULL;
	aprs.dstcall_end_or_ssid = pos_dash ? pos_dash : &aprs.data[end_ssid];
	aprs.info_start = &aprs.data[start_info + 1];
	aprs.dstname = &aprs.data[start_dst + 1];
	aprs.dstname_len = end_ssid - start_dst;
	aprs.dstcall_end = &aprs.data[end_ssid];
	aprs.srccall_end = &aprs.data[start_dst];
	return aprsParse.parse_aprs(&aprs);
}

// /aprsinfo?idx=N - detail popup for one entry of the LAST HEARD list.
void handle_aprsinfo(AsyncWebServerRequest *request)
{
	const size_t cap = 8192;
	char *html = allocateStringMemory(cap);
	if (!html)
	{
		request->send(503, "text/html", "<h3>Device busy, please reload</h3>");
		return;
	}
	size_t len = 0;
	auto add = [&](const char *s)
	{
		if (s == NULL)
			return;
		size_t n = strlen(s);
		if (len + n >= cap)
			return;
		memcpy(html + len, s, n);
		len += n;
		html[len] = '\0';
	};
	auto addf = [&](const char *fmt, ...)
	{
		if (len + 1 >= cap)
			return;
		size_t room = cap - len;
		va_list ap;
		va_start(ap, fmt);
		int n = vsnprintf(html + len, room, fmt, ap);
		va_end(ap);
		if (n < 0)
			return;
		len += ((size_t)n < room) ? (size_t)n : (room - 1);
		html[len] = '\0';
	};

	int idx = request->hasArg("idx") ? request->arg("idx").toInt() : 0;
	if (idx < 0 || idx >= PKGLISTSIZE)
		idx = 0;
	pkgListType pkg = getPkgList(idx);

	add("<!DOCTYPE html><html lang='th'><head><meta charset='utf-8'>"
		"<meta name='viewport' content='width=device-width,initial-scale=1'>"
		"<title>APRS info</title><style>");
	add("*{box-sizing:border-box}"
		"body{margin:0;padding:12px 14px;font:13px/1.45 system-ui,'Segoe UI',Roboto,sans-serif;"
		"background:#0f172a;color:#e2e8f0}"
		"h1{margin:0 0 2px;font-size:16px;color:#67e8f9}.sub{margin:0 0 10px;font-size:12px;color:#94a3b8}"
		".ico{width:26px;height:26px;vertical-align:-7px;margin-right:6px}"
		"table{width:100%;border-collapse:collapse}"
		"td{padding:3px 0;vertical-align:top;border-bottom:1px solid #1e293b;word-break:break-word}"
		"td.k{width:33%;color:#94a3b8}td.v{font-family:ui-monospace,Consolas,monospace}"
		"pre{margin:10px 0 0;padding:8px;border-radius:8px;background:#020617;color:#86efac;"
		"font:11px ui-monospace,Consolas,monospace;white-space:pre-wrap;word-break:break-all}"
		"a{color:#38bdf8}</style></head><body>");

	if (pkg.time == 0 || pkg.raw == NULL || pkg.length == 0)
	{
		add("<h1>APRS info</h1><p class='sub'>No packet at this index any more. "
			"Close this window and click the callsign again.</p></body></html>");
		AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
		response->addHeader("Cache-Control", "no-cache");
		request->send(response);
		return;
	}

	struct pbuf_t aprs;
	ParseAPRS aprsParse;
	char src[12], dst[12], path[160];
	bool parsed = aprsDecodePkg(pkg, aprs, aprsParse, src, sizeof(src), dst, sizeof(dst), path, sizeof(path));

	char esc[320], buf[220], typeTxt[128], tbuf[40], title[16];
	struct tm tmv;
	time_t tval = pkg.time;
	localtime_r(&tval, &tmv);
	strftime(tbuf, sizeof(tbuf), "%d/%m/%Y %H:%M:%S", &tmv);

	// Object/item packets are titled with the object/item name, and the station
	// that transmitted it is shown as "VIA <callsign>" in the subtitle.
	char objName[10];
	objName[0] = '\0';
	if (parsed && (aprs.packettype & (T_OBJECT | T_ITEM)) && aprs.srcname != NULL &&
		aprs.srcname_len > 0 && aprs.srcname_len < sizeof(objName))
	{
		memcpy(objName, aprs.srcname, aprs.srcname_len);
		objName[aprs.srcname_len] = '\0';
	}
	else if (pkg.object[0] != '\0')
	{
		snprintf(objName, sizeof(objName), "%s", pkg.object);
	}
	const char *viaCall = (pkg.calsign[0] != '\0') ? pkg.calsign : src;

	snprintf(title, sizeof(title), "%s", (objName[0] != '\0') ? objName : viaCall);
	aprsHtmlEscape(title, strlen(title), esc, sizeof(esc));

	// Symbol icon, same file naming as the icons used by the LAST HEARD table.
	char iconFile[24];
	strcpy(iconFile, "dot.png");
	uint8_t symCode = (uint8_t)aprs.symbol[1];
	if (symCode > 31 && symCode < 127)
	{
		if (aprs.symbol[0] > 64 && aprs.symbol[0] < 91) // overlay A-Z uses the primary table
			snprintf(iconFile, sizeof(iconFile), "%d-1.png", symCode);
		else if (aprs.symbol[0] == '\\')
			snprintf(iconFile, sizeof(iconFile), "%d-2.png", symCode);
		else if (aprs.symbol[0] == '/')
			snprintf(iconFile, sizeof(iconFile), "%d-1.png", symCode);
	}
	buf[0] = '\0';
	if (objName[0] != '\0')
	{
		char viaTxt[24];
		snprintf(viaTxt, sizeof(viaTxt), "VIA %s", viaCall);
		aprsHtmlEscape(viaTxt, strlen(viaTxt), buf, sizeof(buf));
	}
	addf("<h1><img class='ico' src='http://aprs.nakhonthai.net/symbols/icons/%s' alt=''>%s</h1>"
		 "<p class='sub'>%s%s%s</p>",
		 iconFile, esc, tbuf, (objName[0] != '\0') ? " - " : "", buf);
	add("<table>");
	auto row = [&](const char *k, const char *v)
	{
		aprsHtmlEscape(v, strlen(v), esc, sizeof(esc));
		addf("<tr><td class='k'>%s</td><td class='v'>%s</td></tr>", k, esc);
	};

	// packet type
	typeTxt[0] = '\0';
	auto addType = [&](const char *name)
	{
		if (typeTxt[0] != '\0')
			strcat(typeTxt, ", ");
		strncat(typeTxt, name, sizeof(typeTxt) - strlen(typeTxt) - 1);
	};
	if (!parsed)
		addType("unparsed");
	if (aprs.packettype & T_POSITION)
		addType("Position");
	if (aprs.packettype & T_OBJECT)
		addType("Object");
	if (aprs.packettype & T_ITEM)
		addType("Item");
	if (aprs.packettype & T_MESSAGE)
		addType("Message");
	if (aprs.packettype & T_STATUS)
		addType("Status");
	if (aprs.packettype & T_WX)
		addType("Weather");
	if (aprs.packettype & T_TELEMETRY)
		addType("Telemetry");
	if (aprs.packettype & T_QUERY)
		addType("Query");
	if (aprs.packettype & T_THIRDPARTY)
		addType("Third-party");
	if (aprs.flags & F_B91TLM)
		addType("Telemetry (Base-91)");
	if (typeTxt[0] == '\0')
		strcpy(typeTxt, "Other");
	row("Type", typeTxt);
	row("Source", src);
	row("Destination", dst);
	row("Path", (path[0] != '\0') ? path : "DIRECT");

	char sym[8];
	snprintf(sym, sizeof(sym), "%c%c", aprs.symbol[0] ? aprs.symbol[0] : ' ', aprs.symbol[1] ? aprs.symbol[1] : ' ');
	row("Symbol", sym);

	if (aprs.packettype & T_POSITION)
	{
		double latDeg = aprs.lat;
		double lonDeg = aprs.lng;
		if (latDeg != 0.0 || lonDeg != 0.0)
		{
			// Show degrees with hemisphere, plus the DMS form used by /gnss.
			double alat = fabs(latDeg), alon = fabs(lonDeg);
			int latD = (int)alat, lonD = (int)alon;
			double latMf = (alat - latD) * 60.0, lonMf = (alon - lonD) * 60.0;
			int latM = (int)latMf, lonM = (int)lonMf;
			double latS = (latMf - latM) * 60.0, lonS = (lonMf - lonM) * 60.0;
			addf("<tr><td class='k'>Position</td><td class='v'>%.5f&deg; %c, %.5f&deg; %c</td></tr>",
				 alat, (latDeg >= 0.0) ? 'N' : 'S', alon, (lonDeg >= 0.0) ? 'E' : 'W');
			addf("<tr><td class='k'>Position (DMS)</td><td class='v'>"
				 "%d&deg;%02d'%05.2f\"%c &nbsp; %d&deg;%02d'%05.2f\"%c</td></tr>",
				 latD, latM, latS, (latDeg >= 0.0) ? 'N' : 'S',
				 lonD, lonM, lonS, (lonDeg >= 0.0) ? 'E' : 'W');
			// Station page on the APRS Thailand site, keyed by the packet source.
			char stationUrl[96], linkTxt[80];
			snprintf(stationUrl, sizeof(stationUrl), "http://aprs.nakhonthai.net/station/%s/", src);
			snprintf(linkTxt, sizeof(linkTxt), "aprs.nakhonthai.net/station/%s/", src);
			aprsHtmlEscape(stationUrl, strlen(stationUrl), esc, sizeof(esc));
			aprsHtmlEscape(linkTxt, strlen(linkTxt), buf, sizeof(buf));
			addf("<tr><td class='k'>Map</td><td class='v'><a target='_blank' rel='noopener' "
				 "href='%s'>%s</a></td></tr>", esc, buf);

			double baseLat, baseLon;
			if (gps.location.isValid())
			{
				baseLat = gps.location.lat();
				baseLon = gps.location.lng();
			}
			else
			{
				baseLat = config.igate_lat;
				baseLon = config.igate_lon;
			}
			double dist = aprsParse.distance(baseLon, baseLat, aprs.lng, aprs.lat);
			double dir = aprsParse.direction(baseLon, baseLat, aprs.lng, aprs.lat);
			snprintf(buf, sizeof(buf), "%.1f km / %.0f deg", dist, dir);
			row("Distance", buf);
		}
		if (aprs.speed > 0.0)
		{
			snprintf(buf, sizeof(buf), "%.1f km/h", aprs.speed);
			row("Speed", buf);
		}
		if (aprs.course > 0)
		{
			snprintf(buf, sizeof(buf), "%u deg", (unsigned int)aprs.course);
			row("Course", buf);
		}
		if (aprs.altitude != 0.0)
		{
			snprintf(buf, sizeof(buf), "%.1f m", aprs.altitude);
			row("Altitude", buf);
		}
	}

	if (aprs.comment != NULL && aprs.comment_len > 0)
	{
		size_t clen = aprs.comment_len;
		if (clen > sizeof(buf) - 1)
			clen = sizeof(buf) - 1;
		memcpy(buf, aprs.comment, clen);
		buf[clen] = '\0';
		row("Comment", buf);
	}

	if ((aprs.packettype & T_MESSAGE) && aprs.msg.body != NULL)
	{
		size_t mlen = aprs.msg.body_len;
		if (mlen > sizeof(buf) - 1)
			mlen = sizeof(buf) - 1;
		memcpy(buf, aprs.msg.body, mlen);
		buf[mlen] = '\0';
		char mkey[40];
		snprintf(mkey, sizeof(mkey), "to %.10s", (aprs.dstname != NULL) ? aprs.dstname : "?");
		row(mkey, buf);
	}

	if (aprs.packettype & T_WX)
	{
		buf[0] = '\0';
		if (aprs.wx_report.flags & W_TEMP)
			snprintf(buf + strlen(buf), sizeof(buf) - strlen(buf), "temp %.1fC ", aprs.wx_report.temp);
		if (aprs.wx_report.flags & W_HUM)
			snprintf(buf + strlen(buf), sizeof(buf) - strlen(buf), "hum %.0f%% ", aprs.wx_report.humidity);
		if (aprs.wx_report.flags & W_PAR)
			snprintf(buf + strlen(buf), sizeof(buf) - strlen(buf), "baro %.1fmb ", aprs.wx_report.pressure);
		if (aprs.wx_report.flags & W_WS)
			snprintf(buf + strlen(buf), sizeof(buf) - strlen(buf), "wind %.1fm/s ", aprs.wx_report.wind_speed);
		if (aprs.wx_report.flags & W_WD)
			snprintf(buf + strlen(buf), sizeof(buf) - strlen(buf), "dir %u ", aprs.wx_report.wind_dir);
		if (aprs.wx_report.flags & W_R1H)
			snprintf(buf + strlen(buf), sizeof(buf) - strlen(buf), "rain1h %.1fmm", aprs.wx_report.rain_1h);
		if (buf[0] != '\0')
			row("Weather", buf);
	}

	/* Telemetry: prefer the table entry that pkgListUpdate() filled, because it
	 * also holds the channel names (PARM), units and equations (EQNS). */
	const char *pkgName = (pkg.object[0] != '\0') ? pkg.object
												  : ((pkg.calsign[0] != '\0') ? pkg.calsign : src);
	char wantName[10];
	size_t wn = strlen(pkgName);
	while (wn > 0 && pkgName[wn - 1] == ' ')
		wn--;
	if (wn > sizeof(wantName) - 1)
		wn = sizeof(wantName) - 1;
	memcpy(wantName, pkgName, wn);
	wantName[wn] = '\0';

	const int tlmIdx = (pkg.tlm >= 0 && pkg.tlm < TLMLISTSIZE) ? (int)pkg.tlm : -1;
	if (tlmIdx >= 0 && Telemetry != NULL && strcmp(Telemetry[tlmIdx].callsign, wantName) == 0 &&
		(Telemetry[tlmIdx].ch_mask != 0 || Telemetry[tlmIdx].bits_valid))
	{
		const TelemetryType *tlm = &Telemetry[tlmIdx];
		char ttbuf[24];
		struct tm tt;
		localtime_r(&tlm->time, &tt);
		strftime(ttbuf, sizeof(ttbuf), "%d/%m/%Y %H:%M:%S", &tt);
		snprintf(buf, sizeof(buf), "seq %lu, %s", (unsigned long)tlm->seq, ttbuf);
		row("Telemetry", buf);

		for (int ch = 0; ch < 5; ch++)
		{
			if ((tlm->ch_mask & (1u << ch)) == 0)
				continue;
			/* APRS telemetry equation: value = a * raw^2 + b * raw + c */
			const double rawVal = (double)tlm->VAL[ch];
			double value = rawVal;
			bool scaled = false;
			if (tlm->EQNS_FLAG)
			{
				const double a = (double)tlm->EQNS[ch * 3];
				const double b = (double)tlm->EQNS[ch * 3 + 1];
				const double c = (double)tlm->EQNS[ch * 3 + 2];
				if (a != 0.0 || b != 0.0 || c != 0.0)
				{
					value = (a * rawVal * rawVal) + (b * rawVal) + c;
					scaled = true;
				}
			}
			char key[24];
			if (tlm->PARM[ch][0] != '\0')
				snprintf(key, sizeof(key), "CH%d %s", ch + 1, tlm->PARM[ch]);
			else
				snprintf(key, sizeof(key), "CH%d", ch + 1);
			const bool whole = (fmod(value, 1.0) == 0.0);
			if (!scaled)
				snprintf(buf, sizeof(buf), "%.0f%s", value, tlm->UNIT[ch]);
			else if (whole)
				snprintf(buf, sizeof(buf), "%.0f%s (raw %.0f)", value, tlm->UNIT[ch], rawVal);
			else
				snprintf(buf, sizeof(buf), "%.2f%s (raw %.0f)", value, tlm->UNIT[ch], rawVal);
			row(key, buf);
		}

		if (tlm->bits_valid)
		{
			char bits[48];
			size_t used = 0;
			bits[0] = '\0';
			for (int b = 0; b < 8 && (used + 8) < sizeof(bits); b++)
			{
				int n = snprintf(bits + used, sizeof(bits) - used, "B%d=%d ", b + 1, (tlm->BITS >> b) & 1);
				if (n > 0)
					used += (size_t)n;
			}
			row("Bits", bits);
		}
	}
	else if (aprs.flags & F_B91TLM)
	{
		int n = snprintf(buf, sizeof(buf), "seq %u", aprs.telemetry.seq);
		size_t used = (n > 0) ? (((size_t)n < sizeof(buf)) ? (size_t)n : sizeof(buf) - 1) : 0;
		for (uint8_t ch = 0; ch < aprs.b91_ch && ch < 5 && (used + 16) < sizeof(buf); ch++)
		{
			n = snprintf(buf + used, sizeof(buf) - used, ", CH%u %.0f",
						 (unsigned)(ch + 1), aprs.telemetry.val[ch]);
			if (n > 0)
				used += (size_t)n;
			if (used >= sizeof(buf))
			{
				used = sizeof(buf) - 1;
				break;
			}
		}
		if (aprs.b91_bits && (used + 14) < sizeof(buf))
			snprintf(buf + used, sizeof(buf) - used, ", BITS 0x%02X", aprs.telemetry.bits);
		row("Telemetry", buf);
	}

	// rfch identifies the link that delivered the stored packet: 1 = RF1,
	// 2 = RF2, 0 = APRS-IS/external TNC (no RF level was recorded).
	const char *rfSrc = (pkg.rfch == 2) ? "RF2" : ((pkg.rfch == 0) ? "INET" : "RF1");
	if (pkg.rfch != 0)
		snprintf(buf, sizeof(buf), "%s - RSSI %.1f dBm, SNR %.1f, FreqErr %d Hz", rfSrc,
				 pkg.rssi, pkg.snr, (int)pkg.freqErr);
	else
		snprintf(buf, sizeof(buf), "INET (from APRS-IS/network)");
	row("Received", buf);

	snprintf(buf, sizeof(buf), "%u byte", (unsigned int)pkg.length);
	row("Length", buf);
	add("</table>");

	aprsHtmlEscape(pkg.raw, pkg.length, esc, sizeof(esc));
	addf("<pre>%s</pre>", esc);
	add("<p class='sub'>Parsed from the stored TNC2 packet. Reload to refresh.</p>"
		"</body></html>");

	AsyncWebServerResponse *response = beginHtmlResponse(request, html, strlen(html));
	response->addHeader("Cache-Control", "no-cache");
	request->send(response);
}
void handle_default()
{
	defaultSetting = true;
	defaultConfig();
	defaultSetting = false;
}

void handleUpload(AsyncWebServerRequest *request, String filename, size_t index, uint8_t *data, size_t len, bool final)
{
	if (!index)
	{
		// Open the file in write mode on the first chunk
		request->_tempFile = LITTLEFS.open("/" + filename, "w");
	}
	if (len < (LITTLEFS.totalBytes() - LITTLEFS.usedBytes()))
	{
		// Write the data chunk to the file
		request->_tempFile.write(data, len);
	}
	else
	{
		// Not enough space to write the file
		request->_tempFile.close();
		LITTLEFS.remove("/" + filename); // Remove the incomplete file
		request->send(500, "text/plain", "Not enough space to upload the file");
		return;
	}
	if (final)
	{
		// Close the file on the last chunk and redirect
		request->_tempFile.close();
		request->redirect("/"); // Redirect back to the main page
	}
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len)
{

	if (type == WS_EVT_CONNECT)
	{

		log_d("Websocket client connection received");
	}
	else if (type == WS_EVT_DISCONNECT)
	{

		log_d("Client disconnected");
	}
}

bool webServiceBegin = true;
void webService()
{
	if (webServiceBegin)
	{
		webServiceBegin = false;
	}
	else
	{
		return;
	}
	ws.onEvent(onWsEvent);

	// web client handlers
	async_server.on("/", HTTP_GET, [](AsyncWebServerRequest *request)
					{ setMainPage(request); });
	async_server.on("/symbol", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_symbol(request); });
	// async_server.on("/symbol2", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
	// 				{ handle_symbol2(request); });
	async_server.on("/logout", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_logout(request); });
	async_server.on("/radio", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_radio(request); });
#ifndef NO_WIREGUARD
	async_server.on("/vpn", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_vpn(request); });
#endif
#ifdef MQTT
	async_server.on("/mqtt", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_mqtt(request); });
#endif
	async_server.on("/msg", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_msg(request); });
	async_server.on("/mod", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_mod(request); });
	async_server.on("/default", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_default(); });
	async_server.on("/igate", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_igate(request); });
	async_server.on("/digi", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_digi(request); });
	async_server.on("/tracker", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_tracker(request); });
	async_server.on("/wx", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_wx(request); });
	async_server.on("/tlm", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_tlm(request); });
	async_server.on("/sensor", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_sensor(request); });
	async_server.on("/system", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_system(request); });
	async_server.on("/wireless", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_wireless(request); });
	async_server.on("/tnc2", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_test(request); });
	async_server.on("/gnss", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_gnss(request); });
	async_server.on("/aprsinfo", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_aprsinfo(request); });
	async_server.on("/realtime", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_realtime(request); });
	async_server.on("/about", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_about(request); });
	async_server.on("/dashboard", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_dashboard(request); });
	async_server.on("/sidebarInfo", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_sidebar(request); });
	async_server.on("/sysinfo", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_sysinfo(request); });
	// async_server.on("/lastHeard", HTTP_GET, [](AsyncWebServerRequest *request)
	// 				{ handle_lastHeard(request); });
	async_server.on("/style.css", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_css(request); });
	async_server.on("/jquery-3.7.1.js", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_jquery(request); });
	async_server.on("/storage", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_storage(request); });
	async_server.on("/download", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_download(request); });
	async_server.on("/delete", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_delete(request); });
	async_server.on("/format", HTTP_GET | HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_format(request); });

	// Route to handle the file upload
	async_server.on("/upload", HTTP_POST, [](AsyncWebServerRequest *request)
					{ request->send(200, "text/plain", "File uploaded successfully!"); }, handleUpload); // Pass the handleUpload function as the upload handler

	async_server.on(
		"/update", HTTP_POST, [](AsyncWebServerRequest *request)
		{
  		bool espShouldReboot = !Update.hasError();
  		AsyncWebServerResponse *response = request->beginResponse(200, "text/html", espShouldReboot ? "<h1><strong>Update DONE</strong></h1><br><a href='/'>Return Home</a>" : "<h1><strong>Update FAILED</strong></h1><br><a href='/updt'>Retry?</a>");
  		response->addHeader("Connection", "close");
  		request->send(response); },
		[](AsyncWebServerRequest *request, String filename, size_t index, uint8_t *data, size_t len, bool final)
		{
			if (!index)
			{
				String clientIP = request->client() ? request->client()->remoteIP().toString() : String("-");
				log_d("Update Start: %s from %s\n", filename.c_str(), clientIP.c_str());

				// The upload endpoint used to be open to anyone who could reach
				// the device: refuse firmware from unauthenticated clients.
				if (config.http_username[0] != 0 && !request->authenticate(config.http_username, config.http_password))
				{
					log_e("Update rejected: client %s is not authenticated", clientIP.c_str());
					Update.abort();
					request->requestAuthentication();
					return;
				}

				if (!Update.begin((ESP.getFreeSketchSpace() - 0x1000) & 0xFFFFF000))
				{
					Update.printError(Serial);
				}
				else
				{
					//disableLoopWDT();
					//disableCore0WDT();
					// disableCore1WDT();
					// esp_task_wdt_delete(taskAPRSPollHandle); // Delete watchdog task
					// disableCore1WDT();
					// vTaskSuspend(taskAPRSPollHandle);
					// vTaskSuspend(taskAPRSHandle);
					// vTaskSuspend(taskSensorHandle);
					// vTaskSuspend(taskSerialHandle);
					// vTaskSuspend(taskGPSHandle);
				}
			}
			if (!Update.hasError())
			{
				if (Update.write(data, len) != len)
				{
					Update.printError(Serial);
				}
			}
			if (final)
			{
				if (Update.end(true))
				{
					String clientIP = request->client() ? request->client()->remoteIP().toString() : String("-");
					log_d("Update Success: %uByte from %s\n", index + len, clientIP.c_str());
					delay(1000);
					systemRestart("OTA upload complete");
				}
				else
				{
					Update.printError(Serial);
				}
			}
		});

	async_server.on("/ota_url", HTTP_POST, [](AsyncWebServerRequest *request)
					{ handle_ota_url(request); });

	async_server.on("/check_version", HTTP_GET, [](AsyncWebServerRequest *request)
					{ handle_check_version(request); });

	lastheard_events.onConnect([](AsyncEventSourceClient *client)
							   {
								   if (client->lastId())
								   {
#if (CORE_DEBUG_LEVEL > 0)
									   log_d("Client reconnected! Last message ID that it got is: %u\n", client->lastId());
#endif
								   }
							   });
	async_server.addHandler(&lastheard_events);

	message_events.onConnect([](AsyncEventSourceClient *client)
							 {
								 if (client->lastId())
								 {
#if (CORE_DEBUG_LEVEL > 0)
									 log_d("Client reconnected! Last message ID that it got is: %u\n", client->lastId());
#endif
								 }
								 // send event with message "hello!", id current millis
								 // and set reconnect delay to 1 second
								 // String html = event_chatMessage(true);
								 // client->send(html.c_str(), "chatMsg", time(NULL), 5000);
							 });
	async_server.addHandler(&message_events);

	async_server.onNotFound(notFound);
	async_server.begin();
	async_websocket.addHandler(&ws);
	async_websocket.addHandler(&ws_gnss);
	async_websocket.begin();
}