/*
=========================================================
       ESP32-S3 MOTOR HEALTH MONITORING SYSTEM
=========================================================
HARDWARE CONNECTIONS (ESP32-S3 Dev Module):
- Hall Sensor (RPM) : VCC->3.3V, GND->GND, Signal->GPIO 4
- DS18B20 (Temp)    : VCC->3.3V, GND->GND, Data->GPIO 5 (Requires 4.7k Pull-up to 3.3V)
- ADXL345 (Vib)     : VCC->3.3V, GND->GND, SDA->GPIO 8, SCL->GPIO 9
SERIAL MONITOR BAUD: 115200
*/
#include <WiFi.h>
#include <WebServer.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <math.h>

// WIFI CREDENTIALS
const char* ssid = "ID";
const char* password = "Password";
WebServer server(80);
unsigned long lastWiFiRetry = 0;

// SENSOR PINS & VARIABLES
// 1. Digital Hall Sensor (RPM)
const int hallPin = 4;
volatile int magnetCount = 0;
bool magnetPresent = false;
int currentRPM = 0;
unsigned long lastRpmTime = 0;
int lastMagnetCount = 0;

// 2. DS18B20 Temperature
const int oneWireBus = 5;
OneWire oneWire(oneWireBus);
DallasTemperature sensors(&oneWire);
float currentTempC = 0.0;
unsigned long lastTempRequest = 0;
bool tempReady = false;

// 3. ADXL345 Accelerometer (Direct I2C - S3 Pins 8 & 9)
const int I2C_SDA = 8;
const int I2C_SCL = 9;
uint8_t adxlAddress = 0;
bool adxlReady = false;
float vibX = 0.0, vibY = 0.0, vibZ = 0.0, vibMag = 0.0;
unsigned long lastVibTime = 0;

// 4. Serial Monitor Timer
unsigned long lastSerialTime = 0;

// MOTOR HEALTH % CALCULATION
int calcHealthPercent(float tempC, float vibG, int rpm) {
  float pT = fminf(40.0f, fmaxf(0.0f, tempC - 65.0f) * 3.0f);
  float pV = fminf(40.0f, fmaxf(0.0f, vibG - 1.2f) * 30.0f);
  float pR = fminf(20.0f, fmaxf(0.0f, (1200.0f - (float)rpm) / 20.0f));
  int score = (int)roundf(100.0f - pT - pV - pR);
  return score < 0 ? 0 : score;
}

// EMBEDDED DASHBOARD
const char index_html[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="en" data-theme="dark">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Motor Health — ESP32 Monitor</title>
<style>
:root{
  --sans:system-ui,-apple-system,"Segoe UI",Roboto,Helvetica,Arial,sans-serif;
  --mono:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;
  --bg:#0b0f17;--fg:#e6ecf5;--card:#131926;--card2:#192132;--border:#263044;
  --muted:#8a96ad;--primary:#2dd4bf;--primary-fg:#06201d;
  --healthy:#34d399;--warning:#fbbf24;--critical:#f43f5e;
  --temperature:#fb713c;--vibration:#22d3ee;--speed:#c084fc;
  --grid:rgba(138,150,173,.07);--shadow:0 6px 24px rgba(0,0,0,.28);--overlay:rgba(5,8,14,.82);
}
[data-theme="light"]{
  --bg:#f3f6fa;--fg:#0f172a;--card:#ffffff;--card2:#eef2f7;--border:#d6dfeb;
  --muted:#5b677d;--primary:#0d9488;--primary-fg:#ffffff;
  --healthy:#059669;--warning:#d97706;--critical:#e11d48;
  --temperature:#ea580c;--vibration:#0284c7;--speed:#7c3aed;
  --grid:rgba(15,23,42,.05);--shadow:0 4px 18px rgba(15,23,42,.07);--overlay:rgba(15,23,42,.55);
}
*{box-sizing:border-box;margin:0;padding:0;border-color:var(--border)}
body{background:var(--bg);color:var(--fg);font:13px/1.5 var(--sans);background-image:linear-gradient(var(--grid) 1px,transparent 1px),linear-gradient(90deg,var(--grid) 1px,transparent 1px);background-size:40px 40px;transition:background .2s,color .2s}
button,input,select{font:inherit;color:inherit;background:transparent;border:1px solid var(--border);border-radius:6px;outline:none}
button,select{cursor:pointer}
input:not([type="range"]),select{background:var(--bg);padding:6px 9px}
input:focus,select:focus{border-color:var(--primary)}
[hidden]{display:none!important}
.dot{width:7px;height:7px;border-radius:50%;background:currentColor;display:inline-block;flex-shrink:0}

.pill{font:600 10px var(--mono);letter-spacing:.6px;padding:6px 10px;border-radius:5px;border:1px solid var(--border);display:inline-flex;align-items:center;gap:7px;background:var(--card2)}
.st-healthy{color:var(--healthy);border-color:rgba(52,211,153,.4)}
.st-warning{color:var(--warning);border-color:rgba(251,191,36,.4)}
.st-critical{color:var(--critical);border-color:rgba(244,63,94,.4)}
.st-offline{color:var(--muted)}
.st-healthy .dot,.st-warning .dot,.st-critical .dot{animation:pulse 1.8s infinite}
@keyframes pulse{50%{opacity:.4}}

.btn{height:33px;padding:0 12px;font-size:12px;font-weight:600;display:inline-flex;align-items:center;gap:6px;background:var(--card);transition:.15s}
.btn:hover:not(:disabled){background:var(--card2);border-color:var(--primary)}
.btn:disabled{opacity:.45;cursor:not-allowed}
.btn-primary{background:var(--primary);color:var(--primary-fg);border-color:var(--primary)}
.btn-primary:hover:not(:disabled){opacity:.9;background:var(--primary)}
.btn-active{background:var(--card2);border-color:var(--primary);color:var(--primary)}

/* Container & Title */
.wrap{max-width:1540px;margin:0 auto;padding:24px 28px 30px}
.title-row{display:flex;justify-content:space-between;align-items:flex-end;gap:12px;margin-bottom:18px;flex-wrap:wrap}
h1{font-size:25px;font-weight:750;display:flex;align-items:center;gap:9px}
.sub{color:var(--muted);font-size:12px;margin-top:2px}
.sess{text-align:right;font:11px var(--mono)}
.eyebrow{font:600 9px var(--mono);letter-spacing:.9px;color:var(--muted);display:block;margin-bottom:3px}

/* Toolbar */
.toolbar{border-top:1px solid var(--border);border-bottom:1px solid var(--border);padding:10px 0;margin-bottom:18px;display:flex;align-items:center;gap:8px;flex-wrap:wrap}
.seg{display:inline-flex;background:var(--card);border:1px solid var(--border);border-radius:7px;padding:3px;gap:3px}
.seg .btn{border:none;height:27px;font-size:11px}
.stream-tag{font:700 10px var(--mono);letter-spacing:.8px;display:inline-flex;align-items:center;gap:6px;margin-left:4px}
.tag-demo{color:var(--warning)}.tag-live{color:var(--vibration)}.tag-off{color:var(--muted)}
.spacer{flex:1}
.toolbar select{height:33px;font:600 11px var(--mono);padding:0 8px}

/* Banners */
.banner{padding:11px 14px;border-radius:7px;border:1px solid var(--border);background:var(--card);margin-bottom:16px;display:flex;align-items:center;gap:10px;font-size:12px}
.banner-ok{color:var(--healthy);border-color:rgba(52,211,153,.4)}
.banner-err{color:var(--warning);border-color:rgba(251,191,36,.4)}

/* Grid & Panels */
.grid-top{display:grid;grid-template-columns:1.2fr 1fr 1.15fr 1fr;gap:16px}
.panel{background:var(--card);border:1px solid var(--border);border-radius:10px;box-shadow:var(--shadow);overflow:hidden;display:flex;flex-direction:column}
.p-head{padding:15px 16px 0;display:flex;justify-content:space-between;align-items:center;gap:8px}
.p-head h3{font-size:13px;font-weight:700;display:flex;align-items:center;gap:7px}
.badge{font:600 9px var(--mono);padding:3px 6px;border-radius:4px;border:1px solid var(--border);color:var(--muted);background:var(--card2)}

/* Rotor Card */
.rotor-card{--rc:var(--healthy)}
.rc-warm{--rc:var(--temperature)}.rc-crit{--rc:var(--critical)}.rc-nom{--rc:var(--warning)}
.rotor-box{height:215px;display:flex;align-items:center;justify-content:center;position:relative;color:var(--rc)}
.rotor-box svg{width:196px;height:196px}
.r-badge{position:absolute;bottom:14px;font:700 9px var(--mono);padding:4px 9px;border-radius:4px;border:1px solid var(--rc);background:var(--card);display:inline-flex;align-items:center;gap:6px}
.p-foot{border-top:1px solid var(--border);padding:12px 16px;display:flex;justify-content:space-between;align-items:center;margin-top:auto}
.p-foot strong{font:700 14px var(--mono)}
.p-foot .cond-txt{font:700 11px var(--sans);color:var(--rc)}

/* Health Card */
.health-card{align-items:center;text-align:center}
.health-card .p-head{width:100%}
.gauge-wrap{width:190px;height:142px;position:relative;margin:10px 0 0}
.gauge-wrap svg{width:100%;height:100%}
.g-bg{fill:none;stroke:var(--border);stroke-width:10;stroke-linecap:round}
.g-fg{fill:none;stroke:currentColor;stroke-width:10;stroke-linecap:round;transition:stroke-dasharray .4s,stroke .4s}
.g-val{position:absolute;top:48px;width:100%;text-align:center}
.g-val strong{font:700 40px var(--mono);line-height:1;display:block}
.g-val span{font:10px var(--mono);color:var(--muted)}
.h-sub{font-size:11px;font-weight:600;margin-bottom:10px}
.h-note{font-size:10px;color:var(--muted);padding:10px 14px 14px;line-height:1.45}

/* Metric Cards */
.stack{display:grid;grid-template-rows:1fr 1fr;gap:16px}
.m-card{padding:15px 16px;justify-content:space-between}
.m-top{display:flex;justify-content:space-between;align-items:center}
.m-top h3{font-size:13px;font-weight:700}
.c-temp{--sc:var(--temperature)}.c-vib{--sc:var(--vibration)}.c-spd{--sc:var(--speed)}
.m-val{font:700 32px var(--mono);color:var(--sc);margin:10px 0 8px;display:flex;align-items:baseline;gap:6px}
.m-val small{font-size:12px;color:var(--muted);font-weight:500}
.m-val.warn-txt{color:var(--warning)}
.m-bot{display:flex;justify-content:space-between;align-items:center;font-size:11px;color:var(--muted)}
.m-bot strong{font:600 11px var(--mono);color:var(--fg)}
.m-tag{font:700 10px var(--mono);color:var(--sc)}

/* Speed Card */
.spd-card{text-align:center}
.spd-icon{width:44px;height:44px;margin:18px auto 4px;color:var(--speed)}
.spd-card .m-val{justify-content:center;font-size:34px}
.spd-state{font:700 10px var(--mono);color:var(--speed);display:inline-flex;align-items:center;gap:6px;margin-bottom:12px}

/* Charts Section */
.sec-bar{display:flex;justify-content:space-between;align-items:center;margin:22px 0 12px}
.sec-bar h2{font-size:14px;font-weight:700}
.sec-bar span{font:10px var(--mono);color:var(--muted)}
.grid-charts{display:grid;grid-template-columns:repeat(3,1fr);gap:16px}
.c-sub{padding:8px 16px 0;display:flex;justify-content:space-between;font:10px var(--mono);color:var(--muted)}
.c-box{height:175px;margin:4px 10px;position:relative}
.c-box svg{width:100%;height:100%;touch-action:pan-y}
.c-empty{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;font:11px var(--mono);color:var(--muted)}
.c-tip{position:absolute;pointer-events:none;background:var(--card);border:1px solid var(--border);border-radius:6px;padding:6px 9px;font:10px var(--mono);box-shadow:var(--shadow);z-index:5;white-space:nowrap}
.c-tip strong{color:var(--sc);display:block;font-size:11px}
.c-foot{border-top:1px solid var(--border);padding:10px 16px;display:flex;justify-content:space-between;font:10px var(--mono);color:var(--muted)}
.c-foot strong{color:var(--warning)}

/* Bottom Grid */
.grid-bot{display:grid;grid-template-columns:1.35fr 1fr;gap:16px;margin-top:18px}
.ev-head,.ev-row{display:grid;grid-template-columns:76px 1fr 78px;gap:10px;padding:9px 16px;align-items:center}
.ev-head{border-top:1px solid var(--border);border-bottom:1px solid var(--border);font:700 9px var(--mono);color:var(--muted);margin-top:12px}
.ev-list{height:200px;overflow-y:auto}
.ev-row{border-bottom:1px solid var(--border);font-size:11px}
.ev-row time{font:10px var(--mono);color:var(--muted)}
.ev-msg{display:flex;align-items:center;gap:7px}
.ev-sev{font:700 9px var(--mono);text-align:right}
.ev-healthy{color:var(--healthy)}.ev-warning{color:var(--warning)}.ev-critical{color:var(--critical)}.ev-info{color:var(--muted)}
.ev-empty{padding:24px 16px;color:var(--muted);font-size:12px}

/* Settings */
.set-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;padding:12px 16px 0}
.set-grid label,.set-row label{font-size:11px;color:var(--muted);display:flex;flex-direction:column;gap:5px}
.in-unit{position:relative;display:flex;align-items:center}
.in-unit input{width:100%;font:600 12px var(--mono);padding-right:36px}
.in-unit span{position:absolute;right:8px;font:600 10px var(--mono);color:var(--muted)}
.set-row{display:grid;grid-template-columns:1fr 1fr;gap:10px;padding:10px 16px 14px}
.set-row input{font:600 12px var(--mono);width:100%}
.conn-box{border-top:1px solid var(--border);padding:12px 16px}
.conn-top{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px;font-size:12px;font-weight:600}
.ip-row{display:flex;gap:8px;margin:5px 0 8px}
.ip-row input{flex:1;font:11px var(--mono)}
.ep-note{display:flex;justify-content:space-between;font:10px var(--mono);color:var(--muted)}
.ep-note code{color:var(--primary)}

/* Demo Presentation Controls (Bottom - Demo Mode Only) */
.demo-panel{margin-top:18px;border:1px solid rgba(45,212,191,.35)}
.demo-sliders{display:grid;grid-template-columns:repeat(3,1fr);gap:16px;padding:14px 16px}
.sl-box{background:var(--bg);border:1px solid var(--border);border-radius:8px;padding:10px 12px}
.sl-top{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px;font-size:12px;font-weight:600}
.sl-top strong{font:700 12px var(--mono)}
.sl-box input[type="range"]{width:100%;border:none;padding:0;cursor:pointer;height:6px}
.demo-presets{border-top:1px solid var(--border);padding:12px 16px;display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;background:var(--card2)}
.preset-btns{display:flex;gap:8px;flex-wrap:wrap}
.p-btn{height:34px;padding:0 14px;font-size:12px;font-weight:700;display:inline-flex;align-items:center;gap:7px;background:var(--card);border:1px solid var(--border);transition:.15s}
.p-ok{color:var(--healthy)}.p-ok.active,.p-ok:hover{background:rgba(52,211,153,.15);border-color:var(--healthy)}
.p-wn{color:var(--warning)}.p-wn.active,.p-wn:hover{background:rgba(251,191,36,.15);border-color:var(--warning)}
.p-cr{color:var(--critical)}.p-cr.active,.p-cr:hover{background:rgba(244,63,94,.16);border-color:var(--critical)}
.p-au{color:var(--primary)}.p-au.active,.p-au:hover{background:rgba(45,212,191,.15);border-color:var(--primary)}

.extra-bar{margin-top:14px;padding:11px 16px;background:var(--card);border:1px solid var(--border);border-radius:8px;display:flex;flex-wrap:wrap;gap:18px;font:11px var(--mono);color:var(--muted)}
.extra-bar strong{color:var(--fg)}
.footer{margin-top:20px;padding-top:14px;border-top:1px solid var(--border);display:flex;justify-content:space-between;flex-wrap:wrap;gap:8px;font:10px var(--mono);color:var(--muted)}

/* Modal */
.modal-bg{position:fixed;inset:0;background:var(--overlay);display:flex;align-items:center;justify-content:center;padding:16px;z-index:50}
.modal{background:var(--card);border:1px solid var(--border);border-radius:10px;max-width:540px;width:100%;padding:20px}
.modal-h{display:flex;justify-content:space-between;align-items:center;margin-bottom:12px}
.modal p{color:var(--muted);font-size:12px;margin-top:10px;line-height:1.6}
.modal pre{background:var(--bg);border:1px solid var(--border);border-radius:6px;padding:12px;font:11px var(--mono);color:var(--primary);margin-top:10px;overflow-x:auto}

@media(max-width:1100px){.grid-top{grid-template-columns:1fr 1fr}.grid-charts,.demo-sliders{grid-template-columns:1fr}.grid-bot{grid-template-columns:1fr}}
@media(max-width:640px){.wrap{padding-left:14px;padding-right:14px}.grid-top,.set-grid,.set-row{grid-template-columns:1fr}}
@media print{.toolbar,.settings-card,.demo-panel,.footer,.banner{display:none!important}.wrap{padding:0}.panel{box-shadow:none;break-inside:avoid}}
</style>
</head>
<body>

<main class="wrap">
  <div class="title-row">
    <div>
      <h1>Motor Overview <i class="dot" style="color:var(--primary)"></i></h1>
      <p class="sub">Continuous insight. Confident operation.</p>
    </div>
    <div class="sess">
      <span class="eyebrow">MONITORING SESSION</span>
      <span id="sessTime">--</span>
    </div>
  </div>

  <div class="toolbar">
    <div class="seg">
      <button class="btn" id="bDemo">Demo Mode</button>
      <button class="btn btn-active" id="bLive">Live ESP32</button>
    </div>
    <span class="stream-tag tag-off" id="streamTag"><i class="dot"></i><span id="streamTxt">OFFLINE</span></span>
    <div class="spacer"></div>
    <button class="btn" id="bReset">Reset</button>
    <button class="btn" id="bTheme" title="Switch Dark / Light Theme">Light Mode</button>
    <select id="uTemp" aria-label="Temperature unit"><option value="°C">°C</option><option value="°F">°F</option></select>
    <select id="uVib" aria-label="Vibration unit"><option value="g">g</option><option value="m/s²">m/s²</option></select>
    <select id="uSpd" aria-label="Speed unit"><option value="RPM">RPM</option><option value="Hz">Hz</option></select>
    <button class="btn" id="bCsv" disabled>CSV</button>
    <button class="btn btn-primary" id="bPdf">PDF Report</button>
  </div>

  <div id="noticeBox"></div>
  <div id="errBox"></div>

  <!-- Top 4 Overview Cards -->
  <section class="grid-top">
    <!-- 1. Rotor Telemetry -->
    <div class="panel rotor-card" id="rotorCard">
      <div class="p-head"><h3>Rotor Telemetry</h3><span class="badge">MOTOR 01</span></div>
      <div class="rotor-box">
        <svg viewBox="0 0 240 240" aria-label="Motor Rotor">
          <circle cx="120" cy="120" r="106" fill="none" stroke="var(--border)" stroke-width="1"/>
          <circle cx="120" cy="120" r="92" fill="none" stroke="currentColor" stroke-opacity=".25" stroke-dasharray="3 6"/>
          <g id="rotJit">
            <g id="rotSpin">
              <path d="M113 110 C88 86 76 56 92 40 C104 29 128 31 147 40 C156 45 151 60 141 76 L129 114 Z" fill="currentColor" fill-opacity=".28" stroke="currentColor" stroke-width="1.5"/>
              <path transform="rotate(90 120 120)" d="M113 110 C88 86 76 56 92 40 C104 29 128 31 147 40 C156 45 151 60 141 76 L129 114 Z" fill="currentColor" fill-opacity=".28" stroke="currentColor" stroke-width="1.5"/>
              <path transform="rotate(180 120 120)" d="M113 110 C88 86 76 56 92 40 C104 29 128 31 147 40 C156 45 151 60 141 76 L129 114 Z" fill="currentColor" fill-opacity=".28" stroke="currentColor" stroke-width="1.5"/>
              <path transform="rotate(270 120 120)" d="M113 110 C88 86 76 56 92 40 C104 29 128 31 147 40 C156 45 151 60 141 76 L129 114 Z" fill="currentColor" fill-opacity=".28" stroke="currentColor" stroke-width="1.5"/>
              <circle cx="120" cy="120" r="20" fill="var(--card)" stroke="currentColor" stroke-width="2"/>
              <circle cx="120" cy="120" r="6" fill="currentColor"/>
            </g>
          </g>
        </svg>
        <span class="r-badge"><i class="dot"></i><span id="rotCond">OFFLINE</span></span>
      </div>
      <div class="p-foot">
        <div><span class="eyebrow">ACTIVE RUNTIME</span><strong id="rtVal">00:00:00</strong></div>
        <div style="text-align:right"><span class="eyebrow">ROTOR CONDITION</span><span class="cond-txt" id="rotTxt">Unavailable</span></div>
      </div>
    </div>

    <!-- 2. Health Score -->
    <div class="panel health-card st-offline" id="healthCard">
      <div class="p-head"><h3>Health Score</h3><span class="badge">HEALTH %</span></div>
      <div class="gauge-wrap">
        <svg viewBox="0 0 200 150">
          <path class="g-bg" d="M 26 125 A 78 78 0 1 1 174 125"/>
          <path class="g-fg" id="gArc" d="M 26 125 A 78 78 0 1 1 174 125" pathLength="100" style="stroke-dasharray:0 100"/>
        </svg>
        <div class="g-val"><strong id="scoreVal">--%</strong><span>/ 100%</span></div>
      </div>
      <div class="h-sub">Composite Health Index</div>
      <span class="pill st-offline" id="hpPill"><i class="dot"></i><span>OFFLINE</span></span>
      <p class="h-note">Estimated monitoring score.<br>Not a certified motor-health diagnosis.</p>
    </div>

    <!-- 3. Temperature & Vibration Stack -->
    <div class="stack">
      <div class="panel m-card c-temp">
        <div class="m-top"><h3>Temperature</h3><span class="badge">DS18B20</span></div>
        <div class="m-val"><span id="tVal">--</span><small id="tUnit">°C</small></div>
        <div class="m-bot"><span>Avg <strong id="tAvg">--</strong></span><span class="m-tag" id="tTrend">STEADY</span></div>
      </div>
      <div class="panel m-card c-vib">
        <div class="m-top"><h3>Vibration RMS</h3><span class="badge">ADXL345</span></div>
        <div class="m-val" id="vValBox"><span id="vVal">--</span><small id="vUnit">g</small></div>
        <div class="m-bot"><span>Peak <strong id="vPeak">--</strong></span><span class="m-tag" id="vState">NO DATA</span></div>
      </div>
    </div>

    <!-- 4. Motor Speed -->
    <div class="panel spd-card c-spd">
      <div class="p-head"><h3>Motor Speed</h3><span class="badge">KY-035</span></div>
      <svg class="spd-icon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8">
        <path d="m12 14 4-4"/><path d="M3.34 19a10 10 0 1 1 17.32 0"/>
      </svg>
      <div class="m-val"><span id="sVal">--</span><small id="sUnit">RPM</small></div>
      <div><span class="spd-state"><i class="dot"></i><span id="sState">UNAVAILABLE</span></span></div>
      <div class="p-foot">
        <span class="eyebrow" style="margin:0">AVERAGE SPEED</span>
        <strong id="sAvg">--</strong>
      </div>
    </div>
  </section>

  <!-- Sensor Analytics Charts -->
  <div class="sec-bar">
    <h2>Sensor Analytics</h2>
    <span>300 ms refresh &middot; Rolling 120 samples</span>
  </div>
  <section class="grid-charts">
    <div class="panel c-temp">
      <div class="p-head"><h3>Temperature</h3><span class="badge" id="cu-temp">°C</span></div>
      <div class="c-sub"><span>REAL-TIME HISTORY</span><span id="cn-temp">0 / 120</span></div>
      <div class="c-box" id="cb-temp"></div>
      <div class="c-foot"><span>WARNING THRESHOLD</span><strong id="ct-temp">65 °C</strong></div>
    </div>
    <div class="panel c-vib">
      <div class="p-head"><h3>Vibration RMS</h3><span class="badge" id="cu-vib">g</span></div>
      <div class="c-sub"><span>REAL-TIME HISTORY</span><span id="cn-vib">0 / 120</span></div>
      <div class="c-box" id="cb-vib"></div>
      <div class="c-foot"><span>WARNING THRESHOLD</span><strong id="ct-vib">1.20 g</strong></div>
    </div>
    <div class="panel c-spd">
      <div class="p-head"><h3>Motor Speed</h3><span class="badge" id="cu-spd">RPM</span></div>
      <div class="c-sub"><span>REAL-TIME HISTORY</span><span id="cn-spd">0 / 120</span></div>
      <div class="c-box" id="cb-spd"></div>
      <div class="c-foot"><span>MIN. RUNNING SPEED</span><strong id="ct-spd">1200 RPM</strong></div>
    </div>
  </section>

  <!-- Bottom Event Log & Settings -->
  <section class="grid-bot">
    <div class="panel">
      <div class="p-head"><h3>Diagnostic Event Log</h3><span class="badge" id="evCount">0 EVENTS</span></div>
      <div class="ev-head"><span>TIME</span><span>EVENT DESCRIPTION</span><span style="text-align:right">SEVERITY</span></div>
      <div class="ev-list" id="evList"><p class="ev-empty">System nominal. No anomalies recorded.</p></div>
      <div class="p-foot" style="font:10px var(--mono);color:var(--muted)">
        <span id="evAnom">0 anomalies in this session</span>
        <span>NEWEST FIRST</span>
      </div>
    </div>

    <div class="panel settings-card">
      <div class="p-head"><h3>Monitoring Settings</h3><button class="btn" id="bGuide" style="height:26px;font-size:11px">API Guide</button></div>
      <div class="set-grid">
        <label>Temp warning
          <div class="in-unit"><input id="inTemp" type="number" step="1"><span id="lblTu">°C</span></div>
        </label>
        <label>Vibration warning
          <div class="in-unit"><input id="inVib" type="number" min="0" step="0.01"><span id="lblVu">g</span></div>
        </label>
        <label>Min running speed
          <div class="in-unit"><input id="inSpd" type="number" min="0" step="1"><span id="lblSu">RPM</span></div>
        </label>
      </div>
      <div class="set-row">
        <label><span id="lblCrit">Critical heat (°C)</span><input id="inCrit" type="number"></label>
        <label><span>Magnets / revolution</span><input id="inMag" type="number" min="1" step="1"></label>
      </div>
      <div class="conn-box">
        <div class="conn-top">
          <span>ESP32 Connection</span>
          <span id="connTxt" style="font:700 10px var(--mono);color:var(--primary)">Connecting...</span>
        </div>
        <span class="eyebrow">DEVICE ADDRESS (BLANK = CURRENT ESP32 HOST)</span>
        <div class="ip-row">
          <input id="inIp" placeholder="http://192.168.137.180">
          <button class="btn btn-primary" id="bSave">Save</button>
        </div>
        <div class="ep-note"><span>Endpoint: <code>GET /data</code></span><span>300 ms poll</span></div>
      </div>
    </div>
  </section>

  <!-- Demo Mode Presentation Controls (Bottom - Demo Mode Only) -->
  <section class="panel demo-panel" id="demoCtrl" hidden>
    <div class="p-head">
      <h3>Demo Presentation Controls</h3>
      <span class="badge" style="color:var(--warning);border-color:rgba(251,191,36,.4)">DEMO MODE ONLY</span>
    </div>
    <div class="demo-sliders">
      <div class="sl-box">
        <div class="sl-top"><span>Temperature</span><strong id="svTemp" style="color:var(--temperature)">42.0 °C</strong></div>
        <input id="slTemp" type="range" min="25" max="105" step="0.5" value="42" style="accent-color:var(--temperature)">
      </div>
      <div class="sl-box">
        <div class="sl-top"><span>Vibration RMS</span><strong id="svVib" style="color:var(--vibration)">0.35 g</strong></div>
        <input id="slVib" type="range" min="0.05" max="3.50" step="0.05" value="0.35" style="accent-color:var(--vibration)">
      </div>
      <div class="sl-box">
        <div class="sl-top"><span>Fan / Motor Speed</span><strong id="svSpd" style="color:var(--speed)">1500 RPM</strong></div>
        <input id="slSpd" type="range" min="0" max="2500" step="10" value="1500" style="accent-color:var(--speed)">
      </div>
    </div>
    <div class="demo-presets">
      <span class="eyebrow" style="margin:0">ONE-CLICK CONDITION TOGGLE</span>
      <div class="preset-btns">
        <button class="p-btn p-ok active" id="pHealthy"><i class="dot"></i>Healthy Mode</button>
        <button class="p-btn p-wn" id="pWarn"><i class="dot"></i>Warning Mode</button>
        <button class="p-btn p-cr" id="pCrit"><i class="dot"></i>Critical / Red Mode</button>
        <button class="p-btn p-au" id="pAuto"><i class="dot"></i>Auto Cycle</button>
      </div>
    </div>
  </section>

  <div class="extra-bar" id="extraBar" hidden></div>

  <footer class="footer">
    <span><strong>M//H</strong> MOTOR HEALTH MONITORING SYSTEM</span>
    <span id="ftStatus">ESP32-S3 Telemetry &middot; DS18B20 / ADXL345 / KY-035</span>
  </footer>
</main>

<div class="modal-bg" id="modal" hidden>
  <div class="modal" role="dialog" aria-modal="true">
    <div class="modal-h"><h3>ESP32 Connection Guide</h3><button class="btn" id="bClose">Close</button></div>
    <p>Leave the Device Address blank when opening this page directly from your ESP32-S3 IP address, or enter another ESP32 HTTP address on the same Wi-Fi network.</p>
    <pre>{"tempC":42.5,"vibMag":0.42,"rpm":1480,"health":100,"count":12,"present":false}</pre>
    <p>When <code>count</code> is sent by firmware, RPM is computed from pulse deltas and your <strong>Magnets / revolution</strong> setting.</p>
  </div>
</div>

<script>
(function () {
  'use strict';
  var $ = function (id) { return document.getElementById(id); };

  // Theme (Dark / Light)
  var rootEl = document.documentElement;
  try {
    var savedTheme = localStorage.getItem('mh-theme');
    if (savedTheme === 'light' || savedTheme === 'dark') rootEl.setAttribute('data-theme', savedTheme);
  } catch (e) {}
  function syncThemeBtn() {
    var isDark = rootEl.getAttribute('data-theme') !== 'light';
    $('bTheme').textContent = isDark ? 'Light Mode' : 'Dark Mode';
  }
  syncThemeBtn();
  $('bTheme').onclick = function () {
    var next = rootEl.getAttribute('data-theme') === 'light' ? 'dark' : 'light';
    rootEl.setAttribute('data-theme', next);
    try { localStorage.setItem('mh-theme', next); } catch (e) {}
    syncThemeBtn();
  };

  // State & Unit Conversions
  var DEF = { temp: 65, vib: 1.2, rpm: 1200, magnets: 1, crit: 80 };
  var S = {
    mode: location.protocol === 'file:' ? 'demo' : 'live',
    hist: [], latest: null,
    th: Object.assign({}, DEF),
    u: { temp: '°C', vib: 'g', spd: 'RPM' },
    events: [], ip: '', conn: 'Connecting', err: '',
    runtime: 0, started: Date.now()
  };
  try { S.ip = localStorage.getItem('motor-ip') || ''; } catch (e) {}

  // Demo Presentation State
  var DEMO_PRESETS = {
    healthy: { tempC: 42.0, vibMag: 0.35, rpm: 1500 },
    warning: { tempC: 69.0, vibMag: 1.45, rpm: 1080 },
    critical: { tempC: 86.0, vibMag: 2.65, rpm: 620 }
  };
  var sim = { preset: 'healthy', tempC: 42.0, vibMag: 0.35, rpm: 1500 };

  function syncDemoUI() {
    $('demoCtrl').hidden = S.mode !== 'demo';
    $('slTemp').value = sim.tempC;
    $('slVib').value = sim.vibMag;
    $('slSpd').value = sim.rpm;
    $('svTemp').textContent = conv(sim.tempC, 'temp').toFixed(1) + ' ' + S.u.temp;
    $('svVib').textContent = conv(sim.vibMag, 'vib').toFixed(2) + ' ' + S.u.vib;
    $('svSpd').textContent = conv(sim.rpm, 'spd').toFixed(S.u.spd === 'RPM' ? 0 : 1) + ' ' + S.u.spd;
    $('pHealthy').className = 'p-btn p-ok' + (sim.preset === 'healthy' ? ' active' : '');
    $('pWarn').className = 'p-btn p-wn' + (sim.preset === 'warning' ? ' active' : '');
    $('pCrit').className = 'p-btn p-cr' + (sim.preset === 'critical' ? ' active' : '');
    $('pAuto').className = 'p-btn p-au' + (sim.preset === 'auto' ? ' active' : '');
  }

  function conv(v, k) {
    if (k === 'temp') return S.u.temp === '°F' ? v * 9 / 5 + 32 : v;
    if (k === 'vib') return S.u.vib === 'g' ? v : v * 9.80665;
    return S.u.spd === 'RPM' ? v : v / 60;
  }
  function unconv(v, k) {
    if (k === 'temp') return S.u.temp === '°F' ? (v - 32) * 5 / 9 : v;
    if (k === 'vib') return S.u.vib === 'g' ? v : v / 9.80665;
    return S.u.spd === 'RPM' ? v : v * 60;
  }
  function calcHealth(r) {
    var pT = Math.min(40, Math.max(0, r.tempC - S.th.temp) * 3);
    var pV = Math.min(40, Math.max(0, r.vibMag - S.th.vib) * 30);
    var pR = Math.min(20, Math.max(0, S.th.rpm - r.rpm) / 20);
    return Math.max(0, Math.round(100 - pT - pV - pR));
  }
  function stateName(sc) { return sc >= 80 ? 'HEALTHY' : sc >= 50 ? 'WARNING' : 'CRITICAL'; }
  function hms(ms) {
    var s = Math.floor(ms / 1000);
    return [Math.floor(s / 3600), Math.floor(s / 60) % 60, s % 60].map(function (n) {
      return (n < 10 ? '0' : '') + n;
    }).join(':');
  }

  // Notifications & Event Log
  var noticeT = 0, evSeq = 0, activeWarns = [];
  function showNotice(msg) {
    $('noticeBox').innerHTML = '<div class="banner banner-ok"><span>' + msg + '</span></div>';
    clearTimeout(noticeT);
    noticeT = setTimeout(function () { $('noticeBox').innerHTML = ''; }, 4000);
  }
  function logEvent(text, sev) {
    sev = sev || 'info';
    S.events.unshift({ id: ++evSeq, time: Date.now(), text: text, sev: sev });
    if (S.events.length > 100) S.events.length = 100;
    renderEvents();
  }
  function renderEvents() {
    var box = $('evList');
    $('evCount').textContent = S.events.length + ' EVENTS';
    var anom = S.events.filter(function (e) { return e.sev === 'warning' || e.sev === 'critical'; }).length;
    $('evAnom').textContent = anom + ' anomalies in this session';
    if (!S.events.length) {
      box.innerHTML = '<p class="ev-empty">System nominal. No anomalies recorded.</p>';
      return;
    }
    box.innerHTML = S.events.map(function (e) {
      var lbl = e.sev === 'healthy' ? 'NORMAL' : e.sev.toUpperCase();
      return '<div class="ev-row ev-' + e.sev + '"><time>' + new Date(e.time).toLocaleTimeString('en-GB') +
        '</time><span class="ev-msg"><i class="dot"></i>' + e.text + '</span><span class="ev-sev">' + lbl + '</span></div>';
    }).join('');
  }
  function checkDiagnostics(r) {
    var w = [];
    if (r.tempC > S.th.temp) w.push('Temperature warning detected');
    if (r.vibMag > S.th.vib) w.push('Vibration warning detected');
    if (r.rpm < S.th.rpm) w.push('RPM below minimum threshold');
    if (stateName(calcHealth(r)) === 'CRITICAL') w.push('Critical health detected');
    w.forEach(function (msg) {
      if (activeWarns.indexOf(msg) < 0) logEvent(msg, msg.indexOf('Critical') === 0 ? 'critical' : 'warning');
    });
    if (!w.length && activeWarns.length) logEvent('System returned to normal', 'healthy');
    activeWarns = w;
  }

  // Interactive SVG Charts
  function makeChart(key, field, thKey, colorVar) {
    var box = $('cb-' + key);
    var hoverIdx = -1;
    box.innerHTML = '<svg></svg><div class="c-empty">Awaiting sensor data</div><div class="c-tip" hidden></div>';
    var svg = box.children[0], empty = box.children[1], tip = box.children[2];
    var pts = [], vals = [];

    svg.addEventListener('pointermove', function (e) {
      if (!pts.length) return;
      var rect = svg.getBoundingClientRect();
      var mx = e.clientX - rect.left;
      var best = 0, dist = 1e9;
      for (var i = 0; i < pts.length; i++) {
        var d = Math.abs(pts[i][0] - mx);
        if (d < dist) { dist = d; best = i; }
      }
      hoverIdx = best;
      draw();
    });
    svg.addEventListener('pointerleave', function () { hoverIdx = -1; tip.hidden = true; draw(); });

    function draw() {
      var uStr = S.u[key];
      var thVal = conv(S.th[thKey], key);
      $('cu-' + key).textContent = uStr;
      $('cn-' + key).textContent = S.hist.length + ' / 120';
      $('ct-' + key).textContent = thVal.toFixed(key === 'vib' ? 2 : 0) + ' ' + uStr;

      if (!S.hist.length) {
        empty.hidden = false; svg.style.display = 'none'; tip.hidden = true; pts = [];
        return;
      }
      empty.hidden = true; svg.style.display = 'block';
      var W = Math.max(120, box.clientWidth), H = Math.max(100, box.clientHeight);
      svg.setAttribute('viewBox', '0 0 ' + W + ' ' + H);

      vals = S.hist.map(function (d) { return conv(d[field], key); });
      var minV = Math.min.apply(null, vals.concat([thVal])) * 0.85;
      var maxV = Math.max.apply(null, vals.concat([thVal])) * 1.08;
      if (maxV - minV < 0.01) maxV = minV + 1;

      var PL = 42, PR = W - 10, PT = 12, PB = H - 24;
      var t0 = S.hist[0].time, t1 = S.hist[S.hist.length - 1].time;
      var X = function (t) { return t1 === t0 ? PL : PL + (t - t0) / (t1 - t0) * (PR - PL); };
      var Y = function (v) { return PB - (v - minV) / (maxV - minV) * (PB - PT); };

      var out = '';
      for (var g = 0; g <= 4; g++) {
        var gv = minV + (maxV - minV) * g / 4;
        var gy = Y(gv).toFixed(1);
        out += '<line x1="' + PL + '" x2="' + PR + '" y1="' + gy + '" y2="' + gy + '" stroke="var(--border)" stroke-dasharray="3 4"/>';
        out += '<text x="' + (PL - 6) + '" y="' + gy + '" dy=".32em" text-anchor="end" fill="var(--muted)" font-size="9" font-family="var(--mono)">' + gv.toFixed(key === 'vib' ? 1 : 0) + '</text>';
      }
      var thY = Y(thVal).toFixed(1);
      out += '<line x1="' + PL + '" x2="' + PR + '" y1="' + thY + '" y2="' + thY + '" stroke="var(--warning)" stroke-width="1.2" stroke-dasharray="5 4"/>';

      pts = S.hist.map(function (d, i) { return [X(d.time), Y(vals[i])]; });
      var poly = pts.map(function (p) { return p[0].toFixed(1) + ',' + p[1].toFixed(1); }).join(' ');
      var area = PL.toFixed(1) + ',' + PB + ' ' + poly + ' ' + pts[pts.length - 1][0].toFixed(1) + ',' + PB;

      out += '<polygon points="' + area + '" fill="var(' + colorVar + ')" fill-opacity="0.14"/>';
      out += '<polyline fill="none" stroke="var(' + colorVar + ')" stroke-width="2" stroke-linejoin="round" points="' + poly + '"/>';

      var lastP = pts[pts.length - 1];
      out += '<circle cx="' + lastP[0].toFixed(1) + '" cy="' + lastP[1].toFixed(1) + '" r="3.5" fill="var(' + colorVar + ')"/>';

      var tStart = new Date(t0).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
      var tEnd = new Date(t1).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
      out += '<text x="' + PL + '" y="' + (H - 6) + '" fill="var(--muted)" font-size="9" font-family="var(--mono)">' + tStart + '</text>';
      out += '<text x="' + PR + '" y="' + (H - 6) + '" text-anchor="end" fill="var(--muted)" font-size="9" font-family="var(--mono)">' + tEnd + '</text>';

      if (hoverIdx >= 0 && hoverIdx < pts.length) {
        var hp = pts[hoverIdx];
        out += '<line x1="' + hp[0].toFixed(1) + '" x2="' + hp[0].toFixed(1) + '" y1="' + PT + '" y2="' + PB + '" stroke="var(--muted)" stroke-dasharray="3 3"/>';
        out += '<circle cx="' + hp[0].toFixed(1) + '" cy="' + hp[1].toFixed(1) + '" r="5" fill="var(--card)" stroke="var(' + colorVar + ')" stroke-width="2"/>';
        tip.hidden = false;
        tip.innerHTML = '<span>' + new Date(S.hist[hoverIdx].time).toLocaleTimeString() + '</span><strong>' + vals[hoverIdx].toFixed(2) + ' ' + uStr + '</strong>';
        var left = hp[0] + 10;
        if (left + 110 > W) left = Math.max(4, hp[0] - 115);
        tip.style.left = left + 'px';
        tip.style.top = Math.max(4, hp[1] - 24) + 'px';
      }
      svg.innerHTML = out;
    }
    return { draw: draw };
  }

  var charts = {
    temp: makeChart('temp', 'tempC', 'temp', '--temperature'),
    vib: makeChart('vib', 'vibMag', 'vib', '--vibration'),
    spd: makeChart('spd', 'rpm', 'rpm', '--speed')
  };
  window.addEventListener('resize', function () { charts.temp.draw(); charts.vib.draw(); charts.spd.draw(); });

  // Main UI Render
  function avgOf(field) {
    if (!S.hist.length) return 0;
    var s = 0;
    for (var i = 0; i < S.hist.length; i++) s += S.hist[i][field];
    return s / S.hist.length;
  }

  function render() {
    var L = S.latest;
    var sc = L ? calcHealth(L) : null;
    var st = sc === null ? 'OFFLINE' : stateName(sc);
    var stCls = 'st-' + st.toLowerCase();

    $('hpPill').className = 'pill ' + stCls;
    $('hpPill').lastChild.textContent = st;
    $('healthCard').className = 'panel health-card ' + stCls;

    $('bDemo').className = 'btn' + (S.mode === 'demo' ? ' btn-active' : '');
    $('bLive').className = 'btn' + (S.mode === 'live' ? ' btn-active' : '');
    syncDemoUI();

    var tag = $('streamTag');
    if (S.mode === 'demo') { tag.className = 'stream-tag tag-demo'; $('streamTxt').textContent = 'DEMO DATA'; }
    else if (S.conn === 'Connected') { tag.className = 'stream-tag tag-live'; $('streamTxt').textContent = 'LIVE DATA'; }
    else { tag.className = 'stream-tag tag-off'; $('streamTxt').textContent = 'OFFLINE'; }

    $('bCsv').disabled = !S.hist.length;
    var sd = new Date(S.started);
    $('sessTime').textContent = sd.toLocaleDateString() + ' / ' + sd.toLocaleTimeString();

    $('errBox').innerHTML = (S.err && S.mode === 'live')
      ? '<div class="banner banner-err"><strong>ESP32 Offline:</strong>&nbsp;' + S.err + ' (retrying automatically)</div>'
      : '';

    // Rotor
    var cond = 'OFFLINE', rCls = 'panel rotor-card';
    if (L) {
      if (L.tempC >= S.th.crit) { cond = 'CRITICAL HEAT'; rCls += ' rc-crit'; }
      else if (L.tempC > S.th.temp) { cond = 'WARMING'; rCls += ' rc-warm'; }
      else if (L.tempC > S.th.temp * 0.8) { cond = 'NOMINAL'; rCls += ' rc-nom'; }
      else { cond = 'OPTIMAL'; }
    }
    $('rotorCard').className = rCls;
    $('rotCond').textContent = cond;
    $('rtVal').textContent = hms(S.runtime);
    $('rotTxt').textContent = !L ? 'Unavailable' : (L.rpm === 0 ? 'Stopped' : (L.tempC > S.th.temp || L.vibMag > S.th.vib) ? 'Elevated stress' : 'Stable operation');

    // Health %
    $('gArc').style.strokeDasharray = (sc === null ? 0 : sc) + ' 100';
    $('scoreVal').textContent = sc === null ? '--%' : (sc + '%');

    // Temperature
    $('tVal').textContent = L ? conv(L.tempC, 'temp').toFixed(1) : '--';
    $('tUnit').textContent = S.u.temp;
    $('tAvg').textContent = S.hist.length ? conv(avgOf('tempC'), 'temp').toFixed(1) + ' ' + S.u.temp : '--';
    if (S.hist.length > 5) {
      var recentAvg = S.hist.slice(-5).reduce(function (a, b) { return a + b.tempC; }, 0) / 5;
      var diff = recentAvg - avgOf('tempC');
      $('tTrend').textContent = diff > 0.25 ? 'RISING' : diff < -0.25 ? 'COOLING' : 'STEADY';
    } else $('tTrend').textContent = 'STEADY';

    // Vibration
    var vWarn = L && L.vibMag > S.th.vib;
    $('vValBox').className = 'm-val' + (vWarn ? ' warn-txt' : '');
    $('vVal').textContent = L ? conv(L.vibMag, 'vib').toFixed(2) : '--';
    $('vUnit').textContent = S.u.vib;
    var peakV = S.hist.length ? Math.max.apply(null, S.hist.map(function (d) { return d.vibMag; })) : 0;
    $('vPeak').textContent = S.hist.length ? conv(peakV, 'vib').toFixed(2) + ' ' + S.u.vib : '--';
    $('vState').textContent = !L ? 'NO DATA' : (vWarn ? 'ELEVATED' : 'LOW VIBRATION');

    // Speed
    var sDigits = S.u.spd === 'RPM' ? 0 : 1;
    $('sVal').textContent = L ? conv(L.rpm, 'spd').toFixed(sDigits) : '--';
    $('sUnit').textContent = S.u.spd;
    $('sState').textContent = !L ? 'UNAVAILABLE' : (L.rpm === 0 ? 'STOPPED' : L.rpm < S.th.rpm ? 'LOW SPEED' : 'RUNNING STABLE');
    $('sAvg').textContent = S.hist.length ? conv(avgOf('rpm'), 'spd').toFixed(sDigits) + ' ' + S.u.spd : '--';

    // Connection & Extra Details
    $('connTxt').textContent = S.conn;
    $('ftStatus').textContent = (S.mode === 'demo' ? 'Simulation Active' : 'ESP32-S3 Telemetry') + ' · DS18B20 / ADXL345 / KY-035';

    var ex = $('extraBar');
    if (L && (L.x !== undefined || L.count !== undefined || L.present !== undefined)) {
      var parts = ['<span>ADDITIONAL TELEMETRY:</span>'];
      if (L.x !== undefined) parts.push('<span>X: <strong>' + L.x.toFixed(2) + ' m/s²</strong></span>');
      if (L.y !== undefined) parts.push('<span>Y: <strong>' + L.y.toFixed(2) + ' m/s²</strong></span>');
      if (L.z !== undefined) parts.push('<span>Z: <strong>' + L.z.toFixed(2) + ' m/s²</strong></span>');
      if (L.count !== undefined) parts.push('<span>Magnetic Passes: <strong>' + L.count + '</strong></span>');
      if (L.present !== undefined) parts.push('<span>Hall Magnet: <strong>' + (L.present ? 'Detected' : 'Not Detected') + '</strong></span>');
      ex.innerHTML = parts.join('');
      ex.hidden = false;
    } else ex.hidden = true;

    charts.temp.draw(); charts.vib.draw(); charts.spd.draw();
  }

  // Polling Loop (Demo & Live ESP32)
  var loopGen = 0, demoStep = 0, stopFn = null, nudgeFn = null;
  function startStream() {
    if (stopFn) stopFn();
    var myGen = ++loopGen, timer = 0, ctrl = null, connected = false, lastT = 0, wasRun = false, prevCnt = null;
    S.hist = []; S.latest = null; S.err = ''; S.runtime = 0; S.started = Date.now(); activeWarns = [];
    render();

    function pushSample(r) {
      if (myGen !== loopGen) return;
      if (lastT && wasRun && r.rpm > 0) S.runtime += Math.min(r.time - lastT, 1000);
      lastT = r.time; wasRun = r.rpm > 0;
      S.latest = r;
      S.hist.push(r);
      if (S.hist.length > 120) S.hist.shift();
      if (!connected) logEvent(S.mode === 'demo' ? 'Demo telemetry stream started' : 'ESP32 connected · sensor data received', 'healthy');
      connected = true;
      S.conn = S.mode === 'demo' ? 'Demo Stream' : 'Connected';
      S.err = '';
      checkDiagnostics(r);
      render();
    }

    async function tick() {
      var tStart = Date.now();
      if (S.mode === 'demo') {
        var n = demoStep++;
        if (sim.preset === 'auto') {
          var cyc = n % 240;
          var spike = (cyc > 160 && cyc < 220) ? Math.sin((cyc - 160) / 60 * Math.PI) : 0;
          sim.tempC = +(43.5 + Math.sin(n / 17) * 2.1 + spike * 39).toFixed(1);
          sim.vibMag = +(0.38 + Math.sin(n / 8) * 0.08 + spike * 2.3).toFixed(2);
          sim.rpm = Math.max(0, Math.round(1485 + Math.sin(n / 10) * 24 - spike * 770));
          pushSample({ time: Date.now(), tempC: sim.tempC, vibMag: sim.vibMag, rpm: sim.rpm });
        } else {
          var tVal = sim.tempC + Math.sin(n / 7) * 0.35;
          var vVal = Math.max(0, sim.vibMag + Math.sin(n / 4) * 0.02);
          var rVal = sim.rpm > 0 ? Math.max(0, Math.round(sim.rpm + Math.sin(n / 5) * 8)) : 0;
          pushSample({ time: Date.now(), tempC: tVal, vibMag: vVal, rpm: rVal });
        }
      } else {
        ctrl = new AbortController();
        var to = setTimeout(function () { ctrl.abort(); }, 1500);
        try {
          var base = S.ip.replace(/\/$/, '');
          var res = await fetch(base + '/data?t=' + Date.now(), { cache: 'no-store', signal: ctrl.signal });
          if (!res.ok) throw Error('HTTP ' + res.status);
          var d = await res.json();
          if (typeof d.tempC !== 'number' || typeof d.vibMag !== 'number' || typeof d.rpm !== 'number') throw Error('Invalid sensor JSON');
          var sample = { time: Date.now(), tempC: d.tempC, vibMag: d.vibMag, rpm: d.rpm };
          if (typeof d.x === 'number') sample.x = d.x;
          if (typeof d.y === 'number') sample.y = d.y;
          if (typeof d.z === 'number') sample.z = d.z;
          if (typeof d.count === 'number') {
            sample.count = d.count;
            if (prevCnt && d.count >= prevCnt.v && sample.time > prevCnt.t) {
              sample.rpm = Math.round((d.count - prevCnt.v) * 60000 / ((sample.time - prevCnt.t) * S.th.magnets));
            }
            prevCnt = { v: d.count, t: sample.time };
          }
          if (typeof d.present === 'boolean') sample.present = d.present;
          pushSample(sample);
        } catch (err) {
          if (myGen === loopGen) {
            if (connected) logEvent('ESP32 disconnected · telemetry unavailable', 'warning');
            else if (lastT === 0) { logEvent('Connection failed · retrying ESP32', 'warning'); lastT = Date.now(); }
            connected = false; wasRun = false; prevCnt = null; S.latest = null; S.conn = 'Offline';
            S.err = (err && err.name !== 'AbortError') ? err.message : 'Request timed out';
            render();
          }
        } finally { clearTimeout(to); }
      }
      if (myGen === loopGen) timer = setTimeout(tick, Math.max(0, 300 - (Date.now() - tStart)));
    }
    tick();
    stopFn = function () { clearTimeout(timer); if (ctrl) ctrl.abort(); };
    nudgeFn = function () { if (S.mode === 'demo') { clearTimeout(timer); tick(); } };
  }

  // Demo Sliders & One-Click Preset Handlers
  function setDemoPreset(name) {
    sim.preset = name;
    if (DEMO_PRESETS[name]) {
      sim.tempC = DEMO_PRESETS[name].tempC;
      sim.vibMag = DEMO_PRESETS[name].vibMag;
      sim.rpm = DEMO_PRESETS[name].rpm;
    }
    syncDemoUI();
    if (nudgeFn) nudgeFn();
  }
  $('pHealthy').onclick = function () { setDemoPreset('healthy'); };
  $('pWarn').onclick = function () { setDemoPreset('warning'); };
  $('pCrit').onclick = function () { setDemoPreset('critical'); };
  $('pAuto').onclick = function () { setDemoPreset('auto'); };

  $('slTemp').oninput = function () { sim.preset = 'custom'; sim.tempC = Number(this.value); syncDemoUI(); if (nudgeFn) nudgeFn(); };
  $('slVib').oninput = function () { sim.preset = 'custom'; sim.vibMag = Number(this.value); syncDemoUI(); if (nudgeFn) nudgeFn(); };
  $('slSpd').oninput = function () { sim.preset = 'custom'; sim.rpm = Number(this.value); syncDemoUI(); if (nudgeFn) nudgeFn(); };

  // Rotor Smooth Animation
  (function () {
    var ang = 0, last = 0, spin = $('rotSpin'), jit = $('rotJit');
    function anim(ts) {
      var dt = last ? Math.min(50, ts - last) : 0; last = ts;
      if (S.latest) {
        ang = (ang + S.latest.rpm * 6 * dt / 1000) % 360;
        var a = Math.min(7, S.latest.vibMag * 2);
        jit.setAttribute('transform', 'translate(' + (Math.sin(ts / 42) * a).toFixed(2) + ' ' + (Math.cos(ts / 57) * a).toFixed(2) + ')');
      } else jit.setAttribute('transform', 'translate(0 0)');
      spin.setAttribute('transform', 'rotate(' + ang.toFixed(1) + ' 120 120)');
      requestAnimationFrame(anim);
    }
    requestAnimationFrame(anim);
  })();

  // Settings & Inputs
  function syncSettings() {
    $('inTemp').value = Number(conv(S.th.temp, 'temp').toFixed(1));
    $('inVib').value = Number(conv(S.th.vib, 'vib').toFixed(2));
    $('inSpd').value = Number(conv(S.th.rpm, 'spd').toFixed(1));
    $('inCrit').value = Number(conv(S.th.crit, 'temp').toFixed(1));
    $('inMag').value = S.th.magnets;
    $('lblTu').textContent = S.u.temp;
    $('lblVu').textContent = S.u.vib;
    $('lblSu').textContent = S.u.spd;
    $('lblCrit').textContent = 'Critical heat (' + S.u.temp + ')';
  }
  syncSettings();

  $('inTemp').oninput = function () { var v = unconv(Number(this.value), 'temp'); if (isFinite(v) && v >= -55 && v <= 125) { S.th.temp = v; render(); } };
  $('inVib').oninput = function () { var v = unconv(Number(this.value), 'vib'); if (isFinite(v) && v >= 0) { S.th.vib = v; render(); } };
  $('inSpd').oninput = function () { var v = unconv(Number(this.value), 'spd'); if (isFinite(v) && v >= 0) { S.th.rpm = v; render(); } };
  $('inCrit').oninput = function () { var v = unconv(Number(this.value), 'temp'); if (isFinite(v) && v >= -55 && v <= 125) { S.th.crit = v; render(); } };
  $('inMag').oninput = function () { var n = parseInt(this.value, 10); if (n >= 1) S.th.magnets = n; };

  $('uTemp').onchange = function () { S.u.temp = this.value; syncSettings(); render(); };
  $('uVib').onchange = function () { S.u.vib = this.value; syncSettings(); render(); };
  $('uSpd').onchange = function () { S.u.spd = this.value; syncSettings(); render(); };

  $('bDemo').onclick = function () { if (S.mode !== 'demo') { S.mode = 'demo'; startStream(); } };
  $('bLive').onclick = function () { if (S.mode !== 'live') { S.mode = 'live'; startStream(); } };
  $('bReset').onclick = function () {
    S.events = []; demoStep = 0;
    sim.preset = 'healthy'; sim.tempC = 42.0; sim.vibMag = 0.35; sim.rpm = 1500;
    renderEvents(); startStream();
    logEvent('Monitoring session reset');
    showNotice('Monitoring session reset. Settings preserved.');
  };

  $('inIp').value = S.ip;
  $('bSave').onclick = function () {
    var raw = $('inIp').value.trim();
    if (raw && raw.indexOf('://') < 0) raw = 'http://' + raw;
    S.ip = raw; $('inIp').value = raw;
    try { localStorage.setItem('motor-ip', raw); } catch (e) {}
    startStream();
    logEvent('ESP32 device address saved');
    showNotice('ESP32 device address saved.');
  };

  $('bGuide').onclick = function () { $('modal').hidden = false; };
  $('bClose').onclick = function () { $('modal').hidden = true; };
  $('modal').onclick = function (e) { if (e.target === this) this.hidden = true; };

  // CSV & PDF Export
  function saveFile(blob, name) {
    var url = URL.createObjectURL(blob), a = document.createElement('a');
    a.href = url; a.download = name; document.body.appendChild(a); a.click(); a.remove();
    setTimeout(function () { URL.revokeObjectURL(url); }, 1000);
  }
  $('bCsv').onclick = function () {
    var rows = ['Timestamp,Temperature,Vibration RMS,Motor Speed,Health %,Temp Unit,Vib Unit,Speed Unit'];
    S.hist.forEach(function (d) {
      rows.push([new Date(d.time).toISOString(), conv(d.tempC, 'temp').toFixed(2), conv(d.vibMag, 'vib').toFixed(3), conv(d.rpm, 'spd').toFixed(1), calcHealth(d) + '%', S.u.temp, S.u.vib, S.u.spd].join(','));
    });
    saveFile(new Blob([rows.join('\n')], { type: 'text/csv;charset=utf-8' }), 'motor-data.csv');
    showNotice('CSV exported (' + S.hist.length + ' samples).');
  };

  function ascii(s) {
    return String(s).replace(/°/g, ' deg ').replace(/²/g, '^2').replace(/[—–]/g, '-').replace(/·/g, '|').replace(/[^\x20-\x7e]/g, '?').replace(/[\\()]/g, '\\$&');
  }
  $('bPdf').onclick = function () {
    var MM = 72 / 25.4, PH = 297, pages = [], cur = [];
    function rect(x, y, w, h, rgb) { cur.push(rgb + ' rg ' + (x * MM).toFixed(2) + ' ' + ((PH - y - h) * MM).toFixed(2) + ' ' + (w * MM).toFixed(2) + ' ' + (h * MM).toFixed(2) + ' re f'); }
    function txt(s, x, y, pt, rgb, f) { cur.push('BT /' + (f || 'F1') + ' ' + pt + ' Tf ' + rgb + ' rg ' + (x * MM).toFixed(2) + ' ' + ((PH - y) * MM).toFixed(2) + ' Td (' + ascii(s) + ') Tj ET'); }
    function line(pts, rgb, w, dash) {
      var s = rgb + ' RG ' + (w * MM).toFixed(2) + ' w ' + (dash ? '[' + dash + '] 0 d ' : '[] 0 d ');
      pts.forEach(function (p, i) { s += (p[0] * MM).toFixed(2) + ' ' + ((PH - p[1]) * MM).toFixed(2) + (i ? ' l ' : ' m '); });
      cur.push(s + 'S');
    }

    // Page 1: Summary & Table
    pages.push(cur);
    rect(0, 0, 210, 36, '0.07 0.10 0.15');
    txt('M//H  Motor Health Monitoring Report', 15, 19, 20, '0.93 0.95 0.98');
    txt(new Date().toLocaleString() + '  |  Source: ' + (S.mode === 'demo' ? 'DEMO DATA' : 'LIVE ESP32'), 15, 29, 9, '0.80 0.85 0.90');

    var L = S.latest, DARK = '0.14 0.17 0.22';
    txt('System Status: ' + (L ? stateName(calcHealth(L)) : 'OFFLINE') + '    Health Score: ' + (L ? calcHealth(L) + '%' : 'N/A') + ' / 100%', 15, 48, 11, DARK);
    txt('Active Motor Runtime: ' + hms(S.runtime) + '    Samples: ' + S.hist.length + '    Session Duration: ' + hms(Date.now() - S.started), 15, 56, 10, DARK);
    txt('Note: Estimated monitoring score; not a certified motor-health diagnosis.', 15, 63, 8, '0.40 0.45 0.52');

    var y = 76;
    txt('Sensor (Unit)', 15, y, 9, DARK);
    ['Latest', 'Min', 'Average', 'Max', 'Threshold'].forEach(function (h, i) { txt(h, 68 + i * 26, y, 9, DARK); });
    var defs = [
      { label: 'Temperature', k: 'temp', f: 'tempC', th: S.th.temp },
      { label: 'Vibration RMS', k: 'vib', f: 'vibMag', th: S.th.vib },
      { label: 'Motor Speed', k: 'spd', f: 'rpm', th: S.th.rpm }
    ];
    defs.forEach(function (d) {
      y += 9;
      var vs = S.hist.map(function (r) { return conv(r[d.f], d.k); });
      var curV = L ? conv(L[d.f], d.k).toFixed(2) : 'N/A';
      var row = vs.length
        ? [curV, Math.min.apply(null, vs).toFixed(2), (vs.reduce(function (a, b) { return a + b; }, 0) / vs.length).toFixed(2), Math.max.apply(null, vs).toFixed(2), conv(d.th, d.k).toFixed(2)]
        : [curV, 'N/A', 'N/A', 'N/A', conv(d.th, d.k).toFixed(2)];
      txt(d.label + ' (' + S.u[d.k] + ')', 15, y, 9, DARK);
      row.forEach(function (c, i) { txt(c, 68 + i * 26, y, 9, DARK); });
    });

    y += 16;
    txt('Recent Diagnostic Events', 15, y, 11, DARK);
    if (!S.events.length) { y += 8; txt('No anomalies recorded in this session.', 15, y, 9, '0.40 0.45 0.52'); }
    S.events.slice(0, 12).forEach(function (e) {
      y += 7;
      txt(new Date(e.time).toLocaleTimeString() + '  [' + e.sev.toUpperCase() + ']  ' + e.text, 15, y, 8, DARK);
    });

    // Page 2: Vector History Charts
    cur = []; pages.push(cur);
    txt('Sensor History Charts', 15, 18, 16, DARK);
    var cols = ['0.86 0.38 0.23', '0.01 0.62 0.74', '0.57 0.33 0.84'];
    defs.forEach(function (d, idx) {
      var top = 32 + idx * 82, left = 30, right = 195, bot = top + 56;
      txt(d.label + ' (' + S.u[d.k] + ')', 15, top - 3, 10, DARK);
      var arr = S.hist.map(function (r) { return conv(r[d.f], d.k); });
      if (!arr.length) { txt('No collected samples', 30, top + 15, 9, '0.45 0.50 0.55'); return; }
      var th = conv(d.th, d.k);
      var lo = Math.min.apply(null, arr.concat([th])) * 0.9;
      var hi = Math.max.apply(null, arr.concat([th])) * 1.05;
      if (hi - lo < 0.01) hi = lo + 1;
      var mapY = function (v) { return bot - (v - lo) / (hi - lo) * (bot - top); };
      for (var g = 0; g <= 3; g++) {
        var gv = lo + (hi - lo) * g / 3, gy = mapY(gv);
        line([[left, gy], [right, gy]], '0.85 0.88 0.91', 0.2);
        txt(gv.toFixed(1), 15, gy + 1, 7, '0.40 0.45 0.52', 'F2');
      }
      line([[left, mapY(th)], [right, mapY(th)]], '0.75 0.50 0.10', 0.3, '3 2');
      var poly = arr.map(function (v, i) {
        return [left + i / Math.max(1, arr.length - 1) * (right - left), mapY(v)];
      });
      line(poly, cols[idx], 0.6);
    });

    // Assemble PDF
    var pdf = '%PDF-1.4\n', off = [];
    function addObj(id, body) { off[id] = pdf.length; pdf += id + ' 0 obj\n' + body + '\nendobj\n'; }
    var kids = pages.map(function (_, i) { return (5 + i * 2) + ' 0 R'; }).join(' ');
    addObj(1, '<< /Type /Catalog /Pages 2 0 R >>');
    addObj(2, '<< /Type /Pages /Kids [' + kids + '] /Count ' + pages.length + ' >>');
    addObj(3, '<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>');
    addObj(4, '<< /Type /Font /Subtype /Type1 /BaseFont /Courier >>');
    pages.forEach(function (ops, i) {
      var st = ops.join('\n');
      addObj(5 + i * 2, '<< /Type /Page /Parent 2 0 R /MediaBox [0 0 595.28 841.89] /Resources << /Font << /F1 3 0 R /F2 4 0 R >> >> /Contents ' + (6 + i * 2) + ' 0 R >>');
      addObj(6 + i * 2, '<< /Length ' + st.length + ' >>\nstream\n' + st + '\nendstream');
    });
    var xref = pdf.length, total = 5 + pages.length * 2;
    pdf += 'xref\n0 ' + total + '\n0000000000 65535 f \n';
    for (var i = 1; i < total; i++) pdf += ('0000000000' + off[i]).slice(-10) + ' 00000 n \n';
    pdf += 'trailer\n<< /Size ' + total + ' /Root 1 0 R >>\nstartxref\n' + xref + '\n%%EOF';

    saveFile(new Blob([pdf], { type: 'application/pdf' }), 'motor-report-' + new Date().toISOString().slice(0, 19).replace(/[T:]/g, '-') + '.pdf');
    showNotice('PDF report downloaded.');
  };

  startStream();
})();
</script>
</body>
</html>
)rawliteral";

// DIRECT I2C ADXL345 FUNCTIONS
void writeADXL(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(adxlAddress);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool initADXL345(uint8_t address) {
  Wire.beginTransmission(address);
  Wire.write(0x00); // DEVID register
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(address, (uint8_t)1);
  if (!Wire.available() || Wire.read() != 0xE5) return false;

  adxlAddress = address;
  writeADXL(0x31, 0x0B); 
  writeADXL(0x2D, 0x08); 
  return true;
}

void readADXL345(float &x_ms2, float &y_ms2, float &z_ms2, float &vib_g) {
  Wire.beginTransmission(adxlAddress);
  Wire.write(0x32); // DATAX0
  Wire.endTransmission(false);
  Wire.requestFrom(adxlAddress, (uint8_t)6);
  if (Wire.available() < 6) return;

  int16_t rawX = (int16_t)(Wire.read() | (Wire.read() << 8));
  int16_t rawY = (int16_t)(Wire.read() | (Wire.read() << 8));
  int16_t rawZ = (int16_t)(Wire.read() | (Wire.read() << 8));

  float gx = rawX * 0.0039f;
  float gy = rawY * 0.0039f;
  float gz = rawZ * 0.0039f;

  x_ms2 = gx * 9.80665f;
  y_ms2 = gy * 9.80665f;
  z_ms2 = gz * 9.80665f;

  float totalG = sqrtf(gx * gx + gy * gy + gz * gz);
  vib_g = fabsf(totalG - 1.0f);
}

// SETUP
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- BOOTING MOTOR MONITOR ---");

  // 1. Hall Sensor
  pinMode(hallPin, INPUT_PULLUP);

  // 2. DS18B20 Temperature
  sensors.begin();
  sensors.setWaitForConversion(false);
  if (sensors.getDeviceCount() > 0) {
    tempReady = true;
    sensors.requestTemperatures();
    lastTempRequest = millis();
    Serial.println("DS18B20: Detected");
  } else {
    Serial.println("DS18B20: NOT FOUND (Check 4.7k pull-up resistor)");
  }

  // 3. ADXL345 Accelerometer
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  if (initADXL345(0x53) || initADXL345(0x1D)) {
    adxlReady = true;
    Serial.println("ADXL345: Detected");
  } else {
    Serial.println("ADXL345: NOT FOUND");
  }

  // 4. WiFi Connect
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi: ");
  Serial.print(ssid);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi Connected!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());

  // 5. Web Routes
  server.on("/", HTTP_GET, []() {
    size_t totalLen = strlen_P(index_html);
    server.sendHeader("Cache-Control", "no-store");
    server.setContentLength(totalLen);
    server.send(200, "text/html; charset=utf-8", "");

    const size_t chunkSize = 1024;
    char buf[chunkSize + 1];
    for (size_t offset = 0; offset < totalLen; offset += chunkSize) {
      size_t len = totalLen - offset;
      if (len > chunkSize) len = chunkSize;
      memcpy_P(buf, index_html + offset, len);
      buf[len] = '\0';
      server.sendContent(buf);
      yield();
    }
  });

  server.on("/data", HTTP_OPTIONS, []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
    server.sendHeader("Access-Control-Allow-Headers", "*");
    server.send(204);
  });

  server.on("/data", HTTP_GET, []() {
    if (adxlReady) {
      readADXL345(vibX, vibY, vibZ, vibMag);
    }
    int healthPct = calcHealthPercent(currentTempC, vibMag, currentRPM);

    String json = "{\"rpm\":" + String(currentRPM);
    json += ",\"tempC\":" + String(currentTempC, 2);
    json += ",\"vibMag\":" + String(vibMag, 3);
    json += ",\"health\":" + String(healthPct);
    json += ",\"count\":" + String(magnetCount);
    json += ",\"present\":" + String(magnetPresent ? "true" : "false");
    if (adxlReady) {
      json += ",\"x\":" + String(vibX, 3);
      json += ",\"y\":" + String(vibY, 3);
      json += ",\"z\":" + String(vibZ, 3);
    }
    json += "}";

    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
  });

  server.begin();

  Serial.println("\nTEMP(C) | VIB(g)  | RPM   | HEALTH(%)");
  Serial.println("-------------------------------------");
}

// MAIN LOOP
void loop() {
  server.handleClient();

  // 1. Hall Sensor RPM Counter
  int currentState = digitalRead(hallPin);
  if (currentState == LOW) {
    if (!magnetPresent) {
      magnetCount++;
      magnetPresent = true;
    }
  } else {
    magnetPresent = false;
  }

  if (millis() - lastRpmTime >= 1000) {
    currentRPM = (magnetCount - lastMagnetCount) * 60;
    lastMagnetCount = magnetCount;
    lastRpmTime = millis();
  }

  // 2. Non-Blocking DS18B20 Temperature Read
  if (tempReady && (millis() - lastTempRequest >= 1000)) {
    currentTempC = sensors.getTempCByIndex(0);
    sensors.requestTemperatures();
    lastTempRequest = millis();
  }

  // 3. ADXL345 Vibration Read (every 100 ms)
  if (adxlReady && (millis() - lastVibTime >= 100)) {
    readADXL345(vibX, vibY, vibZ, vibMag);
    lastVibTime = millis();
  }

  // 4. Serial Monitor Table Output
  if (millis() - lastSerialTime >= 1000) {
    int healthPct = calcHealthPercent(currentTempC, vibMag, currentRPM);
    Serial.printf("%7.2f | %7.3f | %5d | %8d%%\n", currentTempC, vibMag, currentRPM, healthPct);
    lastSerialTime = millis();
  }

  // 5. WiFi Auto-Reconnect
  if (WiFi.status() != WL_CONNECTED && (millis() - lastWiFiRetry >= 10000)) {
    WiFi.disconnect();
    WiFi.begin(ssid, password);
    lastWiFiRetry = millis();
  }
}