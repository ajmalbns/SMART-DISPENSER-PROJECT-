#include "FS.h"
#include "LittleFS.h"
#include <ArduinoJson.h>
#include <LiquidCrystal_I2C.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <uRTCLib.h>
#include <vector>

// ============================================================
//  CONFIGURATION & PINS
// ============================================================
const char *AP_SSID = "Fellow_Med_Dispenser";
const char *AP_PASS = "12345678";

const int MOTOR_PINS[2][2] = {{13, 26}, {14, 27}};
const int IR_SENSOR_PIN = 34;
const int NUM_MOTORS = 2;   // (Number of boxes)
const int MAX_PATIENTS = 5; // change to 20 when ready

// ── Ultrasonic Tray Sensor (HC-SR04) ──
const int TRIG_PIN = 32;
const int ECHO_PIN = 33;
float TRAY_ABSENT_CM = 6.0; // distance > 6 cm (now runtime-adjustable from web
                            // UI) → tray removed | ≤ 6 cm → tray inside
const unsigned long TRAY_CONFIRM_MS =
    400; // debounce: must hold state for this long

// ── Rover TT Motor L298N (ESP32-controlled for testing) ──
const int ROV_ENA = 4;          // PWM — Left motor speed
const int ROV_IN1 = 5;          // Left motor direction A
const int ROV_IN2 = 18;         // Left motor direction B
const int ROV_ENB = 19;         // PWM — Right motor speed
const int ROV_IN3 = 25;         // Right motor direction A
const int ROV_IN4 = 23;         // Right motor direction B
const int ROV_TEST_SPEED = 180; // default PWM for rover test

int motorPwmValues[NUM_MOTORS] = {150, 150};

const unsigned long SCHEDULE_CHECK_MS = 10000;
const int INTER_CYCLE_DELAY = 800;
const unsigned long MOTOR_TIMEOUT_MS = 10000;
const unsigned long DISPENSE_JIGGLE_AT_MS = 5000;
const unsigned long DISPENSE_TOTAL_MS = 10000;
const int SEMI_MIN_PWM = 90;
const int ROV_SEMI_SPEED = 120;

// ============================================================
//  GLOBALS
// ============================================================
uRTCLib rtc(0x68);
WebServer server(80);
LiquidCrystal_I2C lcd(0x27, 16, 2); // LCD I2C — SDA: GPIO 21, SCL: GPIO 22

bool motorRunning = false;
bool manualTestActive = false;
enum MotorDir { DIR_FWD, DIR_REV };
enum DispenserRunMode {
  DISP_IDLE,
  DISP_AUTO,
  DISP_MANUAL_DISPENSE,
  DISP_MANUAL_SEMI,
  DISP_MANUAL_TEST
};
MotorDir currentMotorDir = DIR_FWD;
DispenserRunMode dispenserRunMode = DISP_IDLE;
int currentMotor = -1;
int currentMotorPwm = 0;
unsigned long motorStartMs = 0;
unsigned long dispenseCycleStartMs = 0;
bool dispenseJiggleDone = false;
int pillsInCurrentTask = 0;
int totalPillsInTask = 0; // total ordered — logged once when all pills done
int unjamRetries = 0;     // tracks jerking attempts on stuck pills
String systemStatus = "Idle";
String activePatientId = "-1"; // which patient triggered last dispense

struct DispenseTask {
  int container;
  int motorSpeed;
  int pillCount;
  String patientId;
};
std::vector<DispenseTask> dispenseQueue;

String lastCheckedMinute = "";
String lastRoverCheckedMinute = "";
bool roverArrived = true;
bool dispenserOnlyMode = false;
bool irKillSwitch = false;
bool ultrasonicKillSwitch = false;
unsigned long lastScheduleCheck = 0;
bool roverMotorRunning = false;
String roverMotorTarget = "";
String roverMotorDirection = "";
int roverMotorSpeed = 0;
unsigned long roverMotorStartMs = 0;

// ── Tray State Machine ──
enum TrayState {
  TRAY_IDLE,
  WAITING_TRAY_REMOVAL,
  TRAY_REMOVED,
  TRAY_RETURNED,
  TRAY_RETURN_TERMINATED
};
TrayState trayState = TRAY_IDLE;
unsigned long trayStateMs = 0; // when we entered current state
String trayPatientId = "-1";
int trayBoxNum = 0;
int trayPillCount = 0;
float lastTrayDistance = 0.0;

// ============================================================
//  FORWARD DECLARATIONS
// ============================================================
void stopMotor();
void startMotor(int c, int pwm, MotorDir dir, DispenserRunMode mode);
void saveSettingsToFS();
void loadSettings();
void checkSchedules();
void checkTray();
void logDispense(String patientId, int boxNum, int pillCount,
                 const String &pillName);
String getPatientName(String patientId);
String getBoxLabel(int boxNum);
float measureDistance();
void periodicLCDReinit();
bool isIRBlockedRaw();
bool isIRBlockedActive();
bool isTrayPresentFromDistance(float dist);
int getSemiPwm(int basePwm);
void startRoverMotorTest(const String &target, const String &dir, int speed);
void stopRoverMotorTest();
void syncIgnoredTrayState();

// ============================================================
//  WEB UI — FULLY OFFLINE, ZERO CDN
// ============================================================
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>FellowMed Pro</title>
<style>
/* ═══════════════════════════════════════════
   RESET & TOKENS
═══════════════════════════════════════════ */
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent;}
:root{
  --bg:#0a0b0f;
  --surface:#13141a;
  --card:#1a1b23;
  --border:rgba(255,255,255,0.07);
  --border-h:rgba(255,255,255,0.14);
  --text:#e6e8f0;
  --muted:#4e5266;
  --accent:#7c6aff;
  --accent-g:rgba(124,106,255,0.15);
  --green:#00e5a0;
  --blue:#00bfff;
  --amber:#ffcc00;
  --red:#ff4060;
  --c1:#00c6ff;--c2:#ff4d6d;--c3:#ffd60a;--c4:#06d6a0;
  --fd:'Courier New',Courier,monospace;
  --fb:system-ui,-apple-system,'Segoe UI',sans-serif;
  --r:14px;
}
html,body{width:100%;min-height:100vh;background:var(--bg);color:var(--text);font-family:var(--fb);overflow-x:hidden;}

/* ═══════════════════════════════════════════
   LAYOUT SHELL
═══════════════════════════════════════════ */
#shell{display:flex;flex-direction:column;min-height:100vh;max-width:600px;margin:0 auto;}

/* ── TOP NAV ── */
#topnav{
  display:flex;align-items:center;justify-content:space-between;
  padding:14px 18px;flex-shrink:0;
  border-bottom:1px solid var(--border);
  background:rgba(10,11,15,0.95);
  position:sticky;top:0;z-index:50;
  backdrop-filter:blur(10px);
}
.nav-logo{font-family:var(--fd);font-size:.82rem;font-weight:700;letter-spacing:.2em;color:var(--text);}
.nav-logo em{color:var(--accent);font-style:normal;}
#nav-clock{font-family:var(--fd);font-size:.75rem;font-weight:700;letter-spacing:.1em;color:var(--accent);}

/* ── TAB BAR ── */
#tabbar{
  display:flex;border-bottom:1px solid var(--border);flex-shrink:0;
  background:rgba(10,11,15,0.95);backdrop-filter:blur(10px);
}
.tab{
  flex:1;padding:11px 4px;
  font-family:var(--fd);font-size:.58rem;font-weight:700;letter-spacing:.12em;
  text-transform:uppercase;color:var(--muted);
  background:none;border:none;cursor:pointer;
  border-bottom:2px solid transparent;transition:color .2s,border-color .2s;
  display:flex;flex-direction:column;align-items:center;gap:3px;
}
.tab svg{width:16px;height:16px;stroke:currentColor;fill:none;stroke-width:2;stroke-linecap:round;stroke-linejoin:round;}
.tab.active{color:var(--accent);border-bottom-color:var(--accent);}

/* ── PAGES ── */
.page{display:none;flex:1;padding:18px;animation:pgIn .25s ease;}
.page.active{display:block;}
@keyframes pgIn{from{opacity:0;transform:translateY(10px)}to{opacity:1;transform:translateY(0)}}

/* ═══════════════════════════════════════════
   SHARED COMPONENTS
═══════════════════════════════════════════ */
.section-title{
  font-family:var(--fd);font-size:.65rem;font-weight:700;
  letter-spacing:.2em;text-transform:uppercase;
  color:var(--muted);margin-bottom:14px;
}
.card{
  background:var(--card);border:1px solid var(--border);
  border-radius:var(--r);padding:16px;margin-bottom:12px;
  position:relative;overflow:hidden;
  animation:cardIn .3s ease both;
}
@keyframes cardIn{from{opacity:0;transform:translateY(12px)}to{opacity:1;transform:translateY(0)}}
.card-accent::before{
  content:'';position:absolute;left:0;top:0;bottom:0;width:3px;
  border-radius:var(--r) 0 0 var(--r);background:var(--acc,var(--accent));
}
.row{display:flex;align-items:center;gap:10px;}
.row-between{display:flex;align-items:center;justify-content:space-between;gap:10px;}

/* buttons */
.btn{
  padding:10px 16px;border:none;border-radius:10px;cursor:pointer;
  font-family:var(--fb);font-size:.75rem;font-weight:600;
  letter-spacing:.04em;transition:transform .15s,box-shadow .15s,opacity .15s;
}
.btn:active{transform:scale(.96);}
.btn-primary{background:var(--accent);color:#fff;box-shadow:0 4px 16px rgba(124,106,255,.35);}
.btn-primary:hover{box-shadow:0 6px 22px rgba(124,106,255,.5);transform:translateY(-1px);}
.btn-ghost{background:rgba(255,255,255,.05);border:1px solid var(--border);color:var(--text);}
.btn-ghost:hover{border-color:var(--accent);color:var(--accent);}
.btn-danger{background:rgba(255,64,96,.12);border:1px solid rgba(255,64,96,.25);color:var(--red);}
.btn-danger:hover{background:rgba(255,64,96,.2);}
.btn-green{background:var(--green);color:#000;box-shadow:0 4px 14px rgba(0,229,160,.3);}
.btn-sm{padding:7px 12px;font-size:.68rem;}
.btn-icon{width:32px;height:32px;padding:0;display:flex;align-items:center;justify-content:center;border-radius:8px;font-size:1rem;}

/* inputs */
.field{margin-bottom:12px;}
.field label{display:block;font-size:.6rem;font-weight:700;letter-spacing:.12em;text-transform:uppercase;color:var(--muted);margin-bottom:5px;}
.field input,.field select,.field textarea{
  width:100%;padding:10px 12px;
  background:rgba(255,255,255,.04);border:1px solid var(--border);
  border-radius:10px;color:var(--text);font-family:var(--fb);font-size:.85rem;
  outline:none;transition:border-color .2s;
}
.field input:focus,.field select:focus,.field textarea:focus{border-color:var(--accent);}
.field select option{background:var(--surface);}
.field textarea{resize:vertical;min-height:60px;}

/* status dot */
.sdot{width:8px;height:8px;border-radius:50%;background:var(--green);flex-shrink:0;animation:pulse 2s ease-out infinite;}
.sdot.busy{background:var(--amber);animation:pulse-b .9s ease-out infinite;}
.sdot.err{background:var(--red);animation:none;}
@keyframes pulse{0%{box-shadow:0 0 0 0 rgba(0,229,160,.6)}70%{box-shadow:0 0 0 7px rgba(0,229,160,0)}100%{box-shadow:0 0 0 0 rgba(0,229,160,0)}}
@keyframes pulse-b{0%{box-shadow:0 0 0 0 rgba(255,204,0,.7)}70%{box-shadow:0 0 0 9px rgba(255,204,0,0)}100%{box-shadow:0 0 0 0 rgba(255,204,0,0)}}

/* badge */
.badge{display:inline-block;padding:2px 8px;border-radius:20px;font-size:.6rem;font-weight:700;letter-spacing:.06em;}

/* overlay + panel */
#overlay{position:fixed;inset:0;z-index:200;background:rgba(0,0,0,.72);backdrop-filter:blur(6px);display:none;}
.panel{
  position:fixed;left:50%;top:50%;z-index:201;
  transform:translate(-50%,-50%) scale(.9);
  background:var(--surface);border:1px solid var(--border-h);
  border-radius:18px;padding:22px 20px;
  width:94%;max-width:360px;
  display:none;opacity:0;
  transition:transform .28s cubic-bezier(.34,1.56,.64,1),opacity .22s;
  max-height:90vh;overflow-y:auto;
}
.panel.open{transform:translate(-50%,-50%) scale(1);opacity:1;}
.panel-title{font-family:var(--fd);font-size:.78rem;font-weight:700;letter-spacing:.18em;text-transform:uppercase;margin-bottom:18px;padding-bottom:12px;border-bottom:1px solid var(--border);}
.panel-footer{display:flex;gap:8px;margin-top:16px;padding-top:14px;border-top:1px solid var(--border);}
.panel-footer .btn{flex:1;}

/* ═══════════════════════════════════════════
   PAGE 1 — PATIENTS
═══════════════════════════════════════════ */
.patient-grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:16px;}
.patient-card{
  background:var(--card);border:1px solid var(--border);border-radius:var(--r);
  padding:14px 12px;cursor:pointer;transition:border-color .2s,transform .15s;
  position:relative;overflow:hidden;min-height:90px;
  display:flex;flex-direction:column;justify-content:space-between;
}
.patient-card:hover{border-color:var(--border-h);transform:translateY(-2px);}
.patient-card.filled{border-color:rgba(124,106,255,.3);}
.patient-card.filled::before{content:'';position:absolute;top:0;left:0;right:0;height:3px;background:var(--accent);}
.patient-card.empty{border-style:dashed;justify-content:center;align-items:center;}
.patient-card.empty:hover{border-color:var(--accent);}
.pc-plus{font-size:1.6rem;color:var(--muted);line-height:1;}
.pc-plus-lbl{font-size:.62rem;color:var(--muted);margin-top:4px;letter-spacing:.08em;}
.pc-name{font-family:var(--fd);font-size:.8rem;font-weight:700;letter-spacing:.05em;color:var(--text);margin-bottom:4px;}
.pc-detail{font-size:.65rem;color:var(--muted);}
.pc-edit{
  position:absolute;top:8px;right:8px;
  background:rgba(255,255,255,.06);border:1px solid var(--border);
  border-radius:6px;width:24px;height:24px;
  display:flex;align-items:center;justify-content:center;
  font-size:.7rem;cursor:pointer;color:var(--muted);
  transition:all .2s;
}
.pc-edit:hover{border-color:var(--accent);color:var(--accent);}
.pc-boxes-hint{font-size:.58rem;color:var(--accent);margin-top:6px;letter-spacing:.06em;}

/* ═══════════════════════════════════════════
   PAGE 2 — BOX TESTING
═══════════════════════════════════════════ */
.box-colors{--c1:#00c6ff;--c2:#ff4d6d;--c3:#ffd60a;--c4:#06d6a0;}
.ir-status{
  display:flex;align-items:center;gap:8px;padding:10px 14px;
  background:var(--card);border:1px solid var(--border);border-radius:10px;
  margin-bottom:16px;
}
.ir-label{font-family:var(--fd);font-size:.62rem;letter-spacing:.1em;text-transform:uppercase;color:var(--muted);}
.ir-val{font-family:var(--fd);font-size:.72rem;font-weight:700;color:var(--green);margin-left:auto;}

.box-card{
  background:var(--card);border:1px solid var(--border);
  border-radius:var(--r);padding:16px;margin-bottom:12px;
  border-left:3px solid var(--acc);position:relative;overflow:hidden;
}
.box-card::after{
  content:'';position:absolute;top:-24px;right:-24px;
  width:80px;height:80px;border-radius:50%;
  background:radial-gradient(circle,var(--acc) 0%,transparent 70%);
  opacity:.1;pointer-events:none;
}
.box-header{display:flex;align-items:center;justify-content:space-between;margin-bottom:12px;}
.box-name{font-family:var(--fd);font-size:.78rem;font-weight:700;letter-spacing:.1em;color:var(--acc);}
.box-btns{display:grid;grid-template-columns:1fr 1fr;gap:8px;}
.bx-btn{
  padding:10px;border:none;border-radius:9px;cursor:pointer;
  font-family:var(--fd);font-size:.62rem;font-weight:700;letter-spacing:.1em;
  text-transform:uppercase;transition:transform .15s,box-shadow .15s;
}
.bx-btn:active{transform:scale(.96);}
.bx-disp{background:var(--acc);color:#000;box-shadow:0 3px 12px rgba(0,0,0,.3);}
.bx-semi{background:rgba(255,255,255,.06);border:1px solid var(--border);color:var(--text);}
.bx-semi:hover{border-color:var(--acc);}

/* ═══════════════════════════════════════════
   BOX CONFIG (shared between p1 and p2)
═══════════════════════════════════════════ */
.sched-row{
  display:flex;align-items:center;gap:8px;padding:8px 0;
  border-bottom:1px solid var(--border);font-size:.75rem;
}
.sched-row:last-child{border-bottom:none;}
.sr-time{font-family:var(--fd);font-weight:700;font-size:.72rem;flex:1;}
.sr-pill{padding:2px 8px;border-radius:20px;font-size:.6rem;font-weight:700;background:var(--accent-g);color:var(--accent);border:1px solid rgba(124,106,255,.3);}
.sr-del{background:none;border:none;color:var(--muted);cursor:pointer;font-size:1rem;padding:0 4px;border-radius:4px;}
.sr-del:hover{color:var(--red);}
.day-chip{padding:5px 9px;border-radius:8px;border:1px solid var(--border);background:rgba(255,255,255,.04);color:var(--muted);font-size:.62rem;font-weight:700;cursor:pointer;transition:all .15s;font-family:var(--fb);}
.day-chip.sel{background:var(--accent);color:#fff;border-color:var(--accent);}
.clear-hist-row{display:flex;gap:8px;margin-bottom:12px;}

/* ═══════════════════════════════════════════
   PATIENT PHOTO UPLOAD
═══════════════════════════════════════════ */
.photo-upload-wrap{
  display:flex;align-items:center;gap:14px;margin-bottom:14px;
}
.photo-circle{
  width:72px;height:72px;border-radius:50%;
  border:2px dashed var(--border-h);
  background:rgba(255,255,255,.04);
  display:flex;flex-direction:column;align-items:center;justify-content:center;
  cursor:pointer;overflow:hidden;flex-shrink:0;position:relative;
  transition:border-color .2s;
}
.photo-circle:hover{border-color:var(--accent);}
.photo-circle img{width:100%;height:100%;object-fit:cover;border-radius:50%;display:none;}
.photo-circle.has-photo img{display:block;}
.photo-circle.has-photo .photo-placeholder{display:none;}
.photo-placeholder{display:flex;flex-direction:column;align-items:center;gap:3px;}
.photo-placeholder svg{width:20px;height:20px;stroke:var(--muted);fill:none;stroke-width:1.5;}
.photo-placeholder span{font-size:.55rem;color:var(--muted);letter-spacing:.06em;}
.photo-info{flex:1;}
.photo-info .pi-name{font-family:var(--fd);font-size:.72rem;font-weight:700;letter-spacing:.08em;margin-bottom:3px;}
.photo-info .pi-hint{font-size:.6rem;color:var(--muted);line-height:1.5;}

/* ═══════════════════════════════════════════
   BOX TICK SELECTOR
═══════════════════════════════════════════ */
.box-tick-grid{
  display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:6px;
}
.box-tick{
  display:flex;align-items:center;gap:8px;
  padding:10px 12px;border-radius:10px;
  border:1px solid var(--border);background:rgba(255,255,255,.03);
  cursor:pointer;transition:all .18s;user-select:none;
}
.box-tick:hover{border-color:var(--border-h);}
.box-tick.checked{background:rgba(124,106,255,.1);border-color:rgba(124,106,255,.45);}
.box-tick-dot{width:10px;height:10px;border-radius:50%;flex-shrink:0;}
.box-tick-label{font-family:var(--fd);font-size:.68rem;font-weight:700;letter-spacing:.06em;flex:1;}
.svg-check-container { cursor: pointer; display: flex; align-items: center; justify-content: center; }
.svg-check { overflow: visible; width: 1.5em; height: 1.5em; }
.svg-check .path {
  fill: none; stroke: var(--col, var(--accent)); stroke-width: 6; stroke-linecap: round; stroke-linejoin: round;
  transition: stroke-dasharray 0.5s ease, stroke-dashoffset 0.5s ease;
  stroke-dasharray: 241 9999999; stroke-dashoffset: 0;
}
.box-tick.checked .svg-check .path {
  stroke-dasharray: 70.5096664428711 9999999;
  stroke-dashoffset: -262.2723388671875;
}
.box-tick-med{
  font-size:.6rem;color:var(--muted);margin-top:2px;
}
.med-name-input{
  width:100%;padding:6px 8px;margin-top:4px;
  background:rgba(255,255,255,.06);border:1px solid var(--border);
  border-radius:7px;color:var(--text);font-family:var(--fb);font-size:.75rem;
  outline:none;transition:border-color .2s;display:none;
}
.med-name-input:focus{border-color:var(--accent);}
.box-tick.checked .med-name-input{display:block;}

/* ═══════════════════════════════════════════
   FILE / PRESCRIPTION UPLOAD
═══════════════════════════════════════════ */
.file-drop-zone{
  border:1.5px dashed var(--border-h);border-radius:12px;
  padding:14px;cursor:pointer;transition:border-color .2s,background .2s;
  text-align:center;margin-top:6px;
}
.file-drop-zone:hover,.file-drop-zone.drag-over{
  border-color:var(--accent);background:rgba(124,106,255,.06);
}
.fdz-icon{font-size:1.4rem;line-height:1;margin-bottom:4px;}
.fdz-label{font-size:.68rem;color:var(--muted);line-height:1.5;}
.fdz-label strong{color:var(--accent);}
.file-list{margin-top:8px;display:flex;flex-direction:column;gap:5px;}
.file-chip{
  display:flex;align-items:center;gap:8px;
  padding:7px 10px;border-radius:8px;
  background:rgba(255,255,255,.04);border:1px solid var(--border);
  font-size:.68rem;
}
.fc-icon{font-size:.85rem;flex-shrink:0;}
.fc-name{flex:1;color:var(--text);overflow:hidden;text-overflow:ellipsis;white-space:nowrap;}
.fc-size{color:var(--muted);flex-shrink:0;}
.fc-del{background:none;border:none;color:var(--muted);cursor:pointer;font-size:.9rem;padding:0 2px;flex-shrink:0;}
.fc-del:hover{color:var(--red);}

/* patient card photo avatar */
.pc-avatar{
  width:38px;height:38px;border-radius:50%;object-fit:cover;
  border:1.5px solid var(--border-h);flex-shrink:0;
}
.pc-avatar-placeholder{
  width:38px;height:38px;border-radius:50%;
  background:rgba(124,106,255,.15);border:1.5px solid rgba(124,106,255,.3);
  display:flex;align-items:center;justify-content:center;
  font-family:var(--fd);font-size:.7rem;font-weight:700;color:var(--accent);
  flex-shrink:0;
}

.clear-hist-row .btn{flex:1;}

/* ═══════════════════════════════════════════
   ANIMATED DELETE BUTTON
═══════════════════════════════════════════ */
.ui-del-btn {
  width: 44px; height: 44px; border-radius: 50%;
  background-color: rgba(255,64,96,.12); border: 1px solid rgba(255,64,96,.25);
  font-family: var(--fb); font-weight: 700;
  display: flex; align-items: center; justify-content: center;
  cursor: pointer; transition-duration: .3s;
  overflow: hidden; position: relative;
}
.ui-del-btn .svgIcon { width: 14px; transition-duration: .3s; }
.ui-del-btn .svgIcon path { fill: var(--red); }
.ui-del-btn:hover {
  width: 140px; border-radius: 50px;
  background-color: var(--red); border-color: var(--red);
}
.ui-del-btn:hover .svgIcon {
  width: 44px; transform: translateY(60%);
}
.ui-del-btn:hover .svgIcon path { fill: #fff; }
.ui-del-btn::before {
  position: absolute; top: -20px; content: attr(data-text);
  color: white; transition-duration: .3s; font-size: 2px; white-space: nowrap;
}
.ui-del-btn:hover::before {
  font-size: 13px; opacity: 1; transform: translateY(30px);
}
.ui-del-btn.yellow-btn {
  background-color: rgba(255,204,0,.12);
  border-color: rgba(255,204,0,.25);
}
.ui-del-btn.yellow-btn .svgIcon path {
  fill: var(--amber);
}
.ui-del-btn.yellow-btn:hover {
  background-color: var(--amber);
  border-color: var(--amber);
}
.ui-del-btn.yellow-btn:hover .svgIcon path {
  fill: #000;
}
.ui-del-btn.yellow-btn::before {
  color: #000;
  font-weight: 800;
}

/* ═══════════════════════════════════════════
   PAGE 3 — LOGS
═══════════════════════════════════════════ */
.log-filter{display:flex;gap:8px;margin-bottom:16px;overflow-x:auto;padding-bottom:4px;}
.lf-btn{
  padding:6px 14px;border-radius:20px;border:1px solid var(--border);
  background:none;color:var(--muted);font-size:.68rem;font-weight:600;
  cursor:pointer;white-space:nowrap;transition:all .2s;font-family:var(--fb);
}
.lf-btn.active{background:var(--accent);color:#fff;border-color:var(--accent);}
.log-table{width:100%;border-collapse:collapse;font-size:.75rem;}
.log-table th{
  font-family:var(--fd);font-size:.55rem;letter-spacing:.14em;text-transform:uppercase;
  color:var(--muted);padding:8px 6px;border-bottom:1px solid var(--border);text-align:left;font-weight:700;
}
.log-table td{padding:9px 6px;border-bottom:1px solid rgba(255,255,255,.04);vertical-align:middle;}
.log-table tr:last-child td{border-bottom:none;}
.log-table tr:hover td{background:rgba(255,255,255,.02);}
.lt-time{font-family:var(--fd);font-size:.68rem;}
.lt-pill{font-weight:600;}
.lt-box{display:inline-block;padding:2px 8px;border-radius:20px;font-size:.6rem;font-weight:700;}
.empty-state{text-align:center;padding:40px 20px;color:var(--muted);font-size:.8rem;}
.empty-state svg{width:40px;height:40px;stroke:var(--muted);fill:none;stroke-width:1.5;margin-bottom:12px;display:block;margin:0 auto 12px;}

.pdf-btn{
  display:flex;align-items:center;gap:8px;
  padding:11px 16px;background:var(--green);color:#000;
  border:none;border-radius:10px;cursor:pointer;
  font-weight:700;font-size:.75rem;margin-bottom:16px;width:100%;
  justify-content:center;box-shadow:0 4px 14px rgba(0,229,160,.3);
  transition:transform .15s;font-family:var(--fb);
}
.pdf-btn:hover{transform:translateY(-1px);}
.pdf-btn svg{width:16px;height:16px;stroke:currentColor;fill:none;stroke-width:2.5;}

/* ═══════════════════════════════════════════
   STATUS BAR
═══════════════════════════════════════════ */
#statusbar{
  display:flex;align-items:center;gap:8px;
  padding:9px 18px;border-top:1px solid var(--border);
  background:rgba(10,11,15,.95);flex-shrink:0;
  font-family:var(--fd);font-size:.6rem;font-weight:700;
  letter-spacing:.1em;text-transform:uppercase;color:var(--muted);
}
#sys-status{flex:1;}

/* ═══════════════════════════════════════════
   PRINT STYLES (for PDF)
═══════════════════════════════════════════ */
@media print{
  @page{margin:12mm;}
  body > *:not(#print-area){display:none!important;}
  body{
    margin:0!important;
    padding:0!important;
    background:#fff!important;
    color:#000!important;
    font-family:Arial,sans-serif!important;
    overflow:visible!important;
  }
  #print-area{
    display:block!important;
    position:static!important;
    padding:20px;
    margin:0;
  }
  .print-header{border-bottom:2px solid #333;padding-bottom:12px;margin-bottom:16px;}
  .print-title{font-size:20px;font-weight:700;letter-spacing:.1em;}
  .print-sub{font-size:12px;color:#555;margin-top:4px;}
  .print-patient{background:#f5f5f5;padding:12px;border-radius:6px;margin-bottom:16px;font-size:12px;}
  .print-patient strong{display:block;font-size:14px;margin-bottom:4px;}
  .print-table{width:100%;border-collapse:collapse;font-size:12px;}
  .print-table th{background:#333;color:#fff;padding:8px 10px;text-align:left;}
  .print-table td{padding:7px 10px;border-bottom:1px solid #ddd;}
  .print-table tr:nth-child(even) td{background:#f9f9f9;}
  .print-footer{margin-top:16px;font-size:10px;color:#888;border-top:1px solid #ccc;padding-top:8px;}
}
#print-area{display:none;}

/* ═══════════════════════════════════════════
   KILL SWITCHES & MODE TOGGLES
═══════════════════════════════════════════ */
.switch-wrap{
  display:flex;flex-direction:column;align-items:center;gap:10px;
}
.switch-status{
  font-family:var(--fd);font-size:.58rem;font-weight:700;letter-spacing:.14em;
  text-transform:uppercase;color:var(--muted);text-align:center;
}
.kill-switch-grid{
  display:grid;grid-template-columns:1fr 1fr;gap:14px;margin-top:14px;
}
.kill-switch-card{
  background:rgba(255,255,255,.03);
  border:1px solid var(--border);
  border-radius:14px;
  padding:16px 10px 14px;
  display:flex;flex-direction:column;align-items:center;gap:10px;
}
.kill-switch-title{
  font-family:var(--fd);font-size:.6rem;font-weight:700;letter-spacing:.14em;
  text-transform:uppercase;color:var(--text);text-align:center;
}
.kill-switch-note{
  font-size:.62rem;color:var(--muted);line-height:1.5;text-align:center;
}
.switch {
  display: block;
  background-color: black;
  width: 150px;
  height: 195px;
  box-shadow: 0 0 10px 2px rgba(0, 0, 0, 0.2), 0 0 1px 2px black, inset 0 2px 2px -2px white, inset 0 0 2px 15px #47434c, inset 0 0 2px 22px black;
  border-radius: 5px;
  padding: 20px;
  perspective: 700px;
  transform:scale(.46);
  transform-origin:center top;
}
.switch input {
  display: none;
}
.switch input:checked + .button {
  transform: translateZ(20px) rotateX(25deg);
  box-shadow: 0 -10px 20px #ff1818;
}
.switch input:checked + .button .light {
  animation: flicker 0.2s infinite 0.3s;
}
.switch input:checked + .button .shine {
  opacity: 1;
}
.switch input:checked + .button .shadow {
  opacity: 0;
}
.switch .button {
  display: block;
  transition: all 0.3s cubic-bezier(1, 0, 1, 1);
  transform-origin: center center -20px;
  transform: translateZ(20px) rotateX(-25deg);
  transform-style: preserve-3d;
  background-color: #9b0621;
  height: 100%;
  position: relative;
  cursor: pointer;
  background: linear-gradient(#980000 0%, #6f0000 30%, #6f0000 70%, #980000 100%);
  background-repeat: no-repeat;
}
.switch .button::before {
  content: "";
  background: linear-gradient(rgba(255, 255, 255, 0.8) 10%, rgba(255, 255, 255, 0.3) 30%, #650000 75%, #320000) 50% 50%/97% 97%, #b10000;
  background-repeat: no-repeat;
  width: 100%;
  height: 50px;
  transform-origin: top;
  transform: rotateX(-90deg);
  position: absolute;
  top: 0;
}
.switch .button::after {
  content: "";
  background-image: linear-gradient(#650000, #320000);
  width: 100%;
  height: 50px;
  transform-origin: top;
  transform: translateY(50px) rotateX(-90deg);
  position: absolute;
  bottom: 0;
  box-shadow: 0 50px 8px 0px black, 0 80px 20px 0px rgba(0, 0, 0, 0.5);
}
.switch .light {
  opacity: 0;
  animation: light-off 1s;
  position: absolute;
  width: 100%;
  height: 100%;
  background-image: radial-gradient(#ffc97e, #ff1818 40%, transparent 70%);
}
.switch .dots {
  position: absolute;
  width: 100%;
  height: 100%;
  background-image: radial-gradient(transparent 30%, rgba(101, 0, 0, 0.7) 70%);
  background-size: 10px 10px;
}
.switch .characters {
  position: absolute;
  width: 100%;
  height: 100%;
  background: linear-gradient(white, white) 50% 20%/5% 20%, radial-gradient(circle, transparent 50%, white 52%, white 70%, transparent 72%) 50% 80%/33% 25%;
  background-repeat: no-repeat;
}
.switch .shine {
  transition: all 0.3s cubic-bezier(1, 0, 1, 1);
  opacity: 0.3;
  position: absolute;
  width: 100%;
  height: 100%;
  background: linear-gradient(white, transparent 3%) 50% 50%/97% 97%, linear-gradient(rgba(255, 255, 255, 0.5), transparent 50%, transparent 80%, rgba(255, 255, 255, 0.5)) 50% 50%/97% 97%;
  background-repeat: no-repeat;
}
.switch .shadow {
  transition: all 0.3s cubic-bezier(1, 0, 1, 1);
  opacity: 1;
  position: absolute;
  width: 100%;
  height: 100%;
  background: linear-gradient(transparent 70%, rgba(0, 0, 0, 0.8));
  background-repeat: no-repeat;
}
@keyframes flicker {
  0% { opacity: 1; }
  80% { opacity: 0.8; }
  100% { opacity: 1; }
}
@keyframes light-off {
  0% { opacity: 1; }
  80% { opacity: 0; }
}
.switch-button {
  display:flex;
  align-items:center;
  justify-content:center;
  margin:auto;
  height:55px;
}
.switch-button .switch-outer {
  height:100%;
  background:#252532;
  width:115px;
  border-radius:165px;
  box-shadow:inset 0px 5px 10px 0px #16151c, 0px 3px 6px -2px #403f4e;
  border:1px solid #32303e;
  padding:6px;
  box-sizing:border-box;
  cursor:pointer;
  -webkit-tap-highlight-color:transparent;
}
.switch-button .switch-outer input[type="checkbox"] {
  opacity:0;
  appearance:none;
  position:absolute;
}
.switch-button .switch-outer .button-toggle {
  height:42px;
  width:42px;
  background:linear-gradient(#3b3a4e, #272733);
  border-radius:100%;
  box-shadow:inset 0px 5px 4px 0px #424151, 0px 4px 15px 0px #0f0e17;
  position:relative;
  z-index:2;
  transition:left 0.3s ease-in;
  left:0;
}
.switch-button .switch-outer input[type="checkbox"]:checked + .button .button-toggle {
  left:58%;
}
.switch-button .switch-outer input[type="checkbox"]:checked + .button .button-indicator {
  animation:indicator 1s forwards;
}
.switch-button .switch-outer .button {
  width:100%;
  height:100%;
  display:flex;
  position:relative;
  justify-content:space-between;
}
.switch-button .switch-outer .button-indicator {
  height:25px;
  width:25px;
  top:50%;
  transform:translateY(-50%);
  border-radius:50%;
  border:3px solid #ef565f;
  box-sizing:border-box;
  right:10px;
  position:relative;
}
@keyframes indicator {
  30% { opacity: 0; }
  0% { opacity: 1; }
  100% {
    opacity: 1;
    border: 3px solid #60d480;
    left: -68%;
  }
}

/* ═══════════════════════════════════════════
   SETTINGS BUTTONS
═══════════════════════════════════════════ */
.admin-stop-btn { width: 100%; max-width: 256px; height: 50px; cursor: pointer; display: flex; align-items: center; background: #e62222; border: none; border-radius: 5px; box-shadow: 1px 1px 3px rgba(0,0,0,0.15); transition: 200ms; margin: 20px auto; overflow: hidden; position: relative; }
.admin-stop-btn .text { transform: translateX(35px); color: white; font-weight: bold; transition: 200ms; font-family: var(--fb); }
.admin-stop-btn .icon { position: absolute; border-left: 1px solid #c41b1b; right: 0; top: 0; bottom: 0; width: 50px; display: flex; align-items: center; justify-content: center; transition: 200ms; }
.admin-stop-btn svg { width: 15px; fill: #eee; transition: 200ms; }
.admin-stop-btn:hover { background: #ff3636; }
.admin-stop-btn:hover .text { color: transparent; }
.admin-stop-btn:hover .icon { width: 100%; border-left: none; }
.admin-stop-btn:active .icon svg { transform: scale(0.8); }

.glow-see-more { position: relative; background: #262626; height: 50px; width: 100%; max-width: 256px; border: 1px solid #404040; text-align: left; padding: 12px; color: #f9fafb; font-size: 1rem; font-weight: bold; border-radius: 0.5rem; overflow: hidden; text-decoration: underline; text-underline-offset: 2px; transform-origin: left; transition-duration: 500ms; cursor: pointer; margin: 0 auto; display: block; }
.glow-see-more::before { content: ''; position: absolute; width: 48px; height: 48px; right: 4px; top: -4px; z-index: 10; background: #8b5cf6; border-radius: 50%; filter: blur(16px); transition-duration: 500ms; }
.glow-see-more::after { content: ''; position: absolute; width: 80px; height: 80px; right: 32px; top: 12px; z-index: 10; background: #fda4af; border-radius: 50%; filter: blur(16px); transition-duration: 500ms; }
.glow-see-more:hover { border-color: #fda4af; text-decoration-thickness: 2px; text-underline-offset: 4px; color: #fda4af; }
.glow-see-more:hover::before { right: 48px; bottom: -32px; filter: blur(8px); box-shadow: 20px 20px 20px 30px #a21caf; }
.glow-see-more:hover::after { right: -32px; }

/* ═══════════════════════════════════════════
   HAMBURGER & SIDE MENU
═══════════════════════════════════════════ */
.burger {
  cursor: pointer; margin-right: 14px; z-index: 300; display: flex; align-items: center;
}
.burger svg {
  height: 2.2em;
  transition: transform 600ms cubic-bezier(0.4, 0, 0.2, 1);
}
.burger .line {
  fill: none; stroke: var(--text); stroke-linecap: round; stroke-linejoin: round; stroke-width: 3;
  transition: stroke-dasharray 600ms cubic-bezier(0.4, 0, 0.2, 1),
              stroke-dashoffset 600ms cubic-bezier(0.4, 0, 0.2, 1);
}
.burger .line-top-bottom {
  stroke-dasharray: 12 63;
}
.burger.open svg {
  transform: rotate(-45deg);
}
.burger.open svg .line-top-bottom {
  stroke-dasharray: 20 300;
  stroke-dashoffset: -32.42;
}
.side-menu {
  position: fixed; top: 0; left: -260px; width: 260px; height: 100vh;
  background: rgba(10,11,15,0.95); backdrop-filter: blur(12px); z-index: 299;
  border-right: 1px solid var(--border); transition: left 0.35s cubic-bezier(0.4, 0, 0.2, 1);
  padding: 80px 20px 20px;
}
.side-menu.open { left: 0; }
.sm-link {
  display: block; width: 100%; text-align: left; padding: 14px 16px; margin-bottom: 8px;
  background: transparent; border: none; color: var(--text); font-family: var(--fd);
  font-size: 0.9rem; font-weight: 700; letter-spacing: 0.1em; cursor: pointer;
  border-radius: 12px; transition: background 0.2s, color 0.2s;
}
.sm-link:hover { background: rgba(124,106,255,0.1); color: var(--accent); }

/* ═══════════════════════════════════════════
   3D PILL (HELP PANEL)
═══════════════════════════════════════════ */
#helpPanel {
  position: fixed; inset: 0; background: rgba(5,6,8,0.98); z-index: 500;
  display: none; align-items: center; justify-content: center; flex-direction: column;
  perspective: 900px;
}
.torch-container input { position: absolute; opacity: 0; cursor: pointer; height: 0; width: 0; }
.torch-container { display: flex; flex-direction: column; align-items: center; position: relative; cursor: pointer; user-select: none; }
.simple-text { position: absolute; bottom: -40px; width: 120px; text-align: center; color: white; font-size: 11pt; font-weight: 800; font-family: monospace; letter-spacing: 0em; }
.torch { display: flex; justify-content: center; height: 150px; }
.head, .stick { position: absolute; width: 30px; transform-style: preserve-3d; transform: rotateX(-30deg) rotateY(45deg); }
.stick { position: relative; height: 120px; }
.face { position: absolute; transform-style: preserve-3d; width: 30px; height: 30px; display: grid; grid-template-columns: 50% 50%; grid-template-rows: 50% 50%; background-color: #000000; }
.top { transform: rotateX(90deg) translateZ(15px); }
.left { transform: rotateY(-90deg) translateZ(15px); }
.right { transform: rotateY(0deg) translateZ(15px); }
.top div, .left div, .right div { width: 102%; height: 102%; }
.top div:nth-child(1), .left div:nth-child(3), .right div:nth-child(3) { background-color: #ffff9760; }
.top div:nth-child(2), .left div:nth-child(1), .right div:nth-child(1) { background-color: #ffd80060; }
.top div:nth-child(3), .left div:nth-child(4), .right div:nth-child(4) { background-color: #ffffff60; }
.top div:nth-child(4), .left div:nth-child(2), .right div:nth-child(2) { background-color: #ff8f0060; }
.side { position: absolute; width: 30px; height: 120px; display: grid; grid-template-columns: 50% 50%; grid-template-rows: repeat(8, 12.5%); cursor: pointer; translate: 0 12px; }
.side-left { transform: rotateY(-90deg) translateZ(15px) translateY(8px); }
.side-right { transform: rotateY(0deg) translateZ(15px) translateY(8px); }
.side-left div, .side-right div { width: 103%; height: 103%; }
.side div:nth-child(1) { background-color: #443622; }
.side div:nth-child(2) { background-color: #2e2517; }
.side div:nth-child(3), .side div:nth-child(5) { background-color: #4b3b23; }
.side div:nth-child(4), .side div:nth-child(10) { background-color: #251e12; }
.side div:nth-child(6) { background-color: #292115; }
.side div:nth-child(7) { background-color: #4b3c26; }
.side div:nth-child(8) { background-color: #292115; }
.side div:nth-child(9) { background-color: #4b3a21; }
.side div:nth-child(11), .side div:nth-child(15) { background-color: #3d311d; }
.side div:nth-child(12) { background-color: #2c2315; }
.side div:nth-child(13) { background-color: #493a22; }
.side div:nth-child(14) { background-color: #2b2114; }
.side div:nth-child(16) { background-color: #271e10; }
.torch-container input:checked ~ .torch .face { filter: drop-shadow(0px 0px 2px rgb(255, 255, 255)) drop-shadow(0px 0px 10px rgba(255, 237, 156, 0.7)) drop-shadow(0px 0px 25px rgba(255, 227, 101, 0.4)); }
.torch-container input:checked ~ .torch .top div:nth-child(1), .torch-container input:checked ~ .torch .left div:nth-child(3), .torch-container input:checked ~ .torch .right div:nth-child(3) { background-color: #ffff97; }
.torch-container input:checked ~ .torch .top div:nth-child(2), .torch-container input:checked ~ .torch .left div:nth-child(1), .torch-container input:checked ~ .torch .right div:nth-child(1) { background-color: #ffd800; }
.torch-container input:checked ~ .torch .top div:nth-child(3), .torch-container input:checked ~ .torch .left div:nth-child(4), .torch-container input:checked ~ .torch .right div:nth-child(4) { background-color: #ffffff; }
.torch-container input:checked ~ .torch .top div:nth-child(4), .torch-container input:checked ~ .torch .left div:nth-child(2), .torch-container input:checked ~ .torch .right div:nth-child(2) { background-color: #ff8f00; }
.torch-container input:checked ~ .torch .side div:nth-child(1) { background-color: #7c623e; }
.torch-container input:checked ~ .torch .side div:nth-child(2) { background-color: #4c3d26; }
.torch-container input:checked ~ .torch .side div:nth-child(3), .torch-container input:checked ~ .torch .side div:nth-child(5) { background-color: #937344; }
.torch-container input:checked ~ .torch .side div:nth-child(4), .torch-container input:checked ~ .torch .side div:nth-child(10) { background-color: #3c2f1c; }
.torch-container input:checked ~ .torch .side div:nth-child(6) { background-color: #423522; }
.torch-container input:checked ~ .torch .side div:nth-child(7) { background-color: #9f7f50; }
.torch-container input:checked ~ .torch .side div:nth-child(8) { background-color: #403320; }
.torch-container input:checked ~ .torch .side div:nth-child(9) { background-color: #977748; }
.torch-container input:checked ~ .torch .side div:nth-child(11), .torch-container input:checked ~ .torch .side div:nth-child(15) { background-color: #675231; }
.torch-container input:checked ~ .torch .side div:nth-child(12) { background-color: #3d301d; }
.torch-container input:checked ~ .torch .side div:nth-child(13) { background-color: #987849; }
.torch-container input:checked ~ .torch .side div:nth-child(14) { background-color: #3b2e1b; }
.torch-container input:checked ~ .torch .side div:nth-child(16) { background-color: #372a17; }
.modal-close {
  position: absolute; top: 20px; right: 24px; background: none; border: none;
  color: #888; font-size: 2.2rem; font-weight: 300; cursor: pointer; z-index: 501;
  transition: color 0.2s; padding: 10px; line-height: 1;
}
.modal-close:hover { color: #fff; }

/* ═══════════════════════════════════════════
   ABOUT PANEL
═══════════════════════════════════════════ */
#aboutPanel {
  position: fixed;
  inset: 0;
  background: rgba(5,6,8,0.98);
  z-index: 500;
  display: none;
  color: var(--text);
}
.about-content {
  height: 100%;
  display: flex;
  flex-direction: column;
  padding: 78px 20px 24px;
}
.about-head {
  font-family: var(--fd);
  font-size: .72rem;
  letter-spacing: .18em;
  text-transform: uppercase;
  color: var(--accent);
  margin-bottom: 14px;
}
.about-tabs {
  display: flex;
  gap: 10px;
  margin-bottom: 18px;
}
.about-tab {
  flex: 1;
  padding: 11px 10px;
  border-radius: 10px;
  border: 1px solid var(--border);
  background: rgba(255,255,255,.04);
  color: var(--muted);
  font-family: var(--fd);
  font-size: .62rem;
  font-weight: 700;
  letter-spacing: .12em;
  text-transform: uppercase;
  cursor: pointer;
}
.about-tab.active {
  border-color: var(--accent);
  background: rgba(124,106,255,.14);
  color: var(--accent);
}
.about-scroll {
  flex: 1;
  overflow-y: auto;
  padding-right: 4px;
}
.about-page {
  display: none;
  background: var(--card);
  border: 1px solid var(--border);
  border-radius: 16px;
  padding: 18px 16px;
}
.about-page.active {
  display: block;
}
.about-copy h3 {
  font-family: var(--fd);
  font-size: .68rem;
  letter-spacing: .14em;
  text-transform: uppercase;
  color: var(--accent);
  margin: 0 0 10px;
}
.about-copy p,
.about-copy li {
  font-size: .76rem;
  line-height: 1.8;
  color: var(--text);
}
.about-copy p + h3,
.about-copy ul + h3 {
  margin-top: 18px;
}
.about-list {
  margin: 0;
  padding-left: 18px;
}
.about-list li + li {
  margin-top: 10px;
}
/* ═══════════════════════════════════════════
   STARTUP LOADER OVERLAY
═══════════════════════════════════════════ */
#startupLoader {
  position: fixed; inset: 0; background: var(--bg);
  z-index: 9999; display: flex; align-items: center; justify-content: center;
  transition: opacity 0.5s ease;
}
@keyframes square-animation {
 0% { left: 0; top: 0; }
 10.5% { left: 0; top: 0; }
 12.5% { left: 32px; top: 0; }
 23% { left: 32px; top: 0; }
 25% { left: 64px; top: 0; }
 35.5% { left: 64px; top: 0; }
 37.5% { left: 64px; top: 32px; }
 48% { left: 64px; top: 32px; }
 50% { left: 32px; top: 32px; }
 60.5% { left: 32px; top: 32px; }
 62.5% { left: 32px; top: 64px; }
 73% { left: 32px; top: 64px; }
 75% { left: 0; top: 64px; }
 85.5% { left: 0; top: 64px; }
 87.5% { left: 0; top: 32px; }
 98% { left: 0; top: 32px; }
 100% { left: 0; top: 0; }
}
.loader { position: relative; width: 96px; height: 96px; transform: rotate(45deg); }
.loader-square {
  position: absolute; top: 0; left: 0; width: 28px; height: 28px; margin: 2px;
  background: var(--accent);
  animation: square-animation 10s ease-in-out infinite both;
}
.loader-square:nth-of-type(0) { animation-delay: 0s; }
.loader-square:nth-of-type(1) { animation-delay: -1.4285714286s; }
.loader-square:nth-of-type(2) { animation-delay: -2.8571428571s; }
.loader-square:nth-of-type(3) { animation-delay: -4.2857142857s; }
.loader-square:nth-of-type(4) { animation-delay: -5.7142857143s; }
.loader-square:nth-of-type(5) { animation-delay: -7.1428571429s; }
.loader-square:nth-of-type(6) { animation-delay: -8.5714285714s; }
.loader-square:nth-of-type(7) { animation-delay: -10s; }

/* ═══════════════════════════════════════════
   LIGHT THEME OVERRIDES
═══════════════════════════════════════════ */
body.light-theme {
  --bg: #f5f7fa;
  --surface: #ffffff;
  --card: #ffffff;
  --border: rgba(0,0,0,0.1);
  --border-h: rgba(0,0,0,0.2);
  --text: #1a1b1e;
  --muted: #666;
  --panel-bg: rgba(255, 255, 255, 0.95);
}
body.light-theme #topnav, 
body.light-theme #tabbar, 
body.light-theme .side-menu, 
body.light-theme #statusbar {
  background: var(--panel-bg);
}

/* ═══════════════════════════════════════════
   THEME SWITCH (Uiverse)
═══════════════════════════════════════════ */
.theme-switch {
  --toggle-size: 8px; /* scale down perfectly for sidebar */
  --container-width: 5.625em;
  --container-height: 2.5em;
  --container-radius: 6.25em;
  --container-light-bg: #3D7EAE;
  --container-night-bg: #1D1F2C;
  --circle-container-diameter: 3.375em;
  --sun-moon-diameter: 2.125em;
  --sun-bg: #ECCA2F;
  --moon-bg: #C4C9D1;
  --spot-color: #959DB1;
  --circle-container-offset: calc((var(--circle-container-diameter) - var(--container-height)) / 2 * -1);
  --stars-color: #fff;
  --clouds-color: #F3FDFF;
  --back-clouds-color: #AACADF;
  --transition: .5s cubic-bezier(0, -0.02, 0.4, 1.25);
  --circle-transition: .3s cubic-bezier(0, -0.02, 0.35, 1.17);
}
.theme-switch, .theme-switch *, .theme-switch *::before, .theme-switch *::after {
  -webkit-box-sizing: border-box; box-sizing: border-box;
  margin: 0; padding: 0; font-size: var(--toggle-size);
}
.theme-switch__container {
  width: var(--container-width); height: var(--container-height);
  background-color: var(--container-light-bg); border-radius: var(--container-radius);
  overflow: hidden; cursor: pointer;
  -webkit-box-shadow: 0em -0.062em 0.062em rgba(0, 0, 0, 0.25), 0em 0.062em 0.125em rgba(255, 255, 255, 0.94);
  box-shadow: 0em -0.062em 0.062em rgba(0, 0, 0, 0.25), 0em 0.062em 0.125em rgba(255, 255, 255, 0.94);
  -webkit-transition: var(--transition); transition: var(--transition); position: relative;
}
.theme-switch__container::before {
  content: ""; position: absolute; z-index: 1; inset: 0;
  -webkit-box-shadow: 0em 0.05em 0.187em rgba(0, 0, 0, 0.25) inset;
  box-shadow: 0em 0.05em 0.187em rgba(0, 0, 0, 0.25) inset; border-radius: var(--container-radius);
}
.theme-switch__checkbox { display: none; }
.theme-switch__circle-container {
  width: var(--circle-container-diameter); height: var(--circle-container-diameter); background-color: rgba(255, 255, 255, 0.1);
  position: absolute; left: var(--circle-container-offset); top: var(--circle-container-offset); border-radius: var(--container-radius);
  -webkit-box-shadow: inset 0 0 0 3.375em rgba(255, 255, 255, 0.1), 0 0 0 0.625em rgba(255, 255, 255, 0.1), 0 0 0 1.25em rgba(255, 255, 255, 0.1);
  box-shadow: inset 0 0 0 3.375em rgba(255, 255, 255, 0.1), 0 0 0 0.625em rgba(255, 255, 255, 0.1), 0 0 0 1.25em rgba(255, 255, 255, 0.1);
  display: flex; transition: var(--circle-transition); pointer-events: none;
}
.theme-switch__sun-moon-container {
  pointer-events: auto; position: relative; z-index: 2; width: var(--sun-moon-diameter); height: var(--sun-moon-diameter);
  margin: auto; border-radius: var(--container-radius); background-color: var(--sun-bg);
  -webkit-box-shadow: 0.062em 0.062em 0.062em 0em rgba(254, 255, 239, 0.61) inset, 0em -0.062em 0.062em 0em #a1872a inset;
  box-shadow: 0.062em 0.062em 0.062em 0em rgba(254, 255, 239, 0.61) inset, 0em -0.062em 0.062em 0em #a1872a inset;
  filter: drop-shadow(0.062em 0.125em 0.125em rgba(0, 0, 0, 0.25)) drop-shadow(0em 0.062em 0.125em rgba(0, 0, 0, 0.25));
  overflow: hidden; transition: var(--transition);
}
.theme-switch__moon {
  transform: translateX(100%); width: 100%; height: 100%; background-color: var(--moon-bg); border-radius: inherit;
  box-shadow: 0.062em 0.062em 0.062em 0em rgba(254, 255, 239, 0.61) inset, 0em -0.062em 0.062em 0em #969696 inset;
  transition: var(--transition); position: relative;
}
.theme-switch__spot {
  position: absolute; top: 0.75em; left: 0.312em; width: 0.75em; height: 0.75em; border-radius: var(--container-radius);
  background-color: var(--spot-color); box-shadow: 0em 0.0312em 0.062em rgba(0, 0, 0, 0.25) inset;
}
.theme-switch__spot:nth-of-type(2) { width: 0.375em; height: 0.375em; top: 0.937em; left: 1.375em; }
.theme-switch__spot:nth-last-of-type(3) { width: 0.25em; height: 0.25em; top: 0.312em; left: 0.812em; }
.theme-switch__clouds {
  width: 1.25em; height: 1.25em; background-color: var(--clouds-color); border-radius: var(--container-radius);
  position: absolute; bottom: -0.625em; left: 0.312em;
  box-shadow: 0.937em 0.312em var(--clouds-color), -0.312em -0.312em var(--back-clouds-color), 1.437em 0.375em var(--clouds-color), 0.5em -0.125em var(--back-clouds-color), 2.187em 0 var(--clouds-color), 1.25em -0.062em var(--back-clouds-color), 2.937em 0.312em var(--clouds-color), 2em -0.312em var(--back-clouds-color), 3.625em -0.062em var(--clouds-color), 2.625em 0em var(--back-clouds-color), 4.5em -0.312em var(--clouds-color), 3.375em -0.437em var(--back-clouds-color), 4.625em -1.75em 0 0.437em var(--clouds-color), 4em -0.625em var(--back-clouds-color), 4.125em -2.125em 0 0.437em var(--back-clouds-color);
  transition: 0.5s cubic-bezier(0, -0.02, 0.4, 1.25);
}
.theme-switch__stars-container {
  position: absolute; color: var(--stars-color); top: -100%; left: 0.312em; width: 2.75em; height: auto; transition: var(--transition);
}
.theme-switch__checkbox:checked + .theme-switch__container { background-color: var(--container-night-bg); }
.theme-switch__checkbox:checked + .theme-switch__container .theme-switch__circle-container { left: calc(100% - var(--circle-container-offset) - var(--circle-container-diameter)); }
.theme-switch__checkbox:checked + .theme-switch__container .theme-switch__circle-container:hover { left: calc(100% - var(--circle-container-offset) - var(--circle-container-diameter) - 0.187em) }
.theme-switch__circle-container:hover { left: calc(var(--circle-container-offset) + 0.187em); }
.theme-switch__checkbox:checked + .theme-switch__container .theme-switch__moon { transform: translate(0); }
.theme-switch__checkbox:checked + .theme-switch__container .theme-switch__clouds { bottom: -4.062em; }
.theme-switch__checkbox:checked + .theme-switch__container .theme-switch__stars-container { top: 50%; transform: translateY(-50%); }
</style>
</head>
<body>

<!-- STARTUP LOADER -->
<div id="startupLoader">
  <div class="loader">
    <div class="loader-square"></div>
    <div class="loader-square"></div>
    <div class="loader-square"></div>
    <div class="loader-square"></div>
    <div class="loader-square"></div>
    <div class="loader-square"></div>
    <div class="loader-square"></div>
  </div>
</div>

<!-- PRINT TARGET -->
<div id="print-area"></div>

<!-- HELP PANEL (DOCUMENTATION) -->
<div id="helpPanel" style="display:none;position:fixed;inset:0;z-index:500;background:rgba(5,6,8,0.97);backdrop-filter:blur(8px);flex-direction:column;align-items:stretch;overflow:hidden;">
  <div style="display:flex;align-items:center;justify-content:space-between;padding:18px 20px 10px;flex-shrink:0;border-bottom:1px solid rgba(255,255,255,.07);">
    <div style="font-family:var(--fd);font-size:.65rem;letter-spacing:.2em;text-transform:uppercase;color:var(--accent);">FELLOWMED PRO - SYSTEM REFERENCE</div>
    <button class="modal-close" onclick="closeHelp()" style="position:relative;top:auto;right:auto;font-size:1.6rem;padding:4px 10px;">x</button>
  </div>
  <div style="display:flex;gap:0;border-bottom:1px solid rgba(255,255,255,.07);flex-shrink:0;">
    <button id="htab-fn"  onclick="hTab('fn')"  style="flex:1;padding:12px 4px;background:rgba(124,106,255,.15);border:none;border-bottom:2px solid var(--accent);color:var(--accent);font-family:var(--fd);font-size:.62rem;font-weight:700;letter-spacing:.12em;cursor:pointer;">FUNCTIONS</button>
    <button id="htab-pin" onclick="hTab('pin')" style="flex:1;padding:12px 4px;background:transparent;border:none;border-bottom:2px solid transparent;color:var(--muted);font-family:var(--fd);font-size:.62rem;font-weight:700;letter-spacing:.12em;cursor:pointer;">PIN DIAGRAM</button>
    <button id="htab-dl"  onclick="hTab('dl')"  style="flex:1;padding:12px 4px;background:transparent;border:none;border-bottom:2px solid transparent;color:var(--muted);font-family:var(--fd);font-size:.62rem;font-weight:700;letter-spacing:.12em;cursor:pointer;">DOWNLOAD</button>
  </div>
  <div id="helpBody" style="overflow-y:auto;flex:1;padding:16px 18px 30px;">

    <div id="htab-fn-content">
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.18em;text-transform:uppercase;color:var(--accent);margin:0 0 10px;">PATIENTS TAB</div>
      <div style="display:flex;flex-direction:column;gap:8px;margin-bottom:20px;">
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #00c6ff;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Add / Edit Patient</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Tap a patient card to open their profile. Fill in Name, Age, Gender, Height, Weight and tick which boxes they use. Attach prescriptions (JPG/PNG/PDF le 2MB). Save writes to ESP32 flash.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #ff4d6d;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Assign Boxes</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Tick the coloured boxes in the patient form. Each box maps to a physical dispenser + medication name. Un-ticking hides the box from their view.</div></div>
      </div>
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.18em;text-transform:uppercase;color:var(--accent);margin:0 0 10px;">BOX CONFIG TAB</div>
      <div style="display:flex;flex-direction:column;gap:8px;margin-bottom:20px;">
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid var(--accent);"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Dispenser Only Mode</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Dispenser Only Mode ignores rover handshakes completely. Schedules and manual dispense actions run directly on the dispenser, and the rover is not asked to move or confirm arrival.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid var(--accent);"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">+ Add Time Slot</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Sets the time and pill count for a patient box. Repeat: Daily, Weekly (pick days), or specific Date. Saved to LittleFS schedules.json.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid var(--accent);"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Dispense Now / Semi Mode</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Dispense Now starts an immediate live dispense and can be pressed again to stop it. Automatic dispensing now runs in a 10 second window with a jiggle recovery at 5 seconds if no pill is detected. Semi Mode runs a gentler forward rotation and stops when the IR sees a pill or when you press the button again.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid var(--accent);"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Rover Mode</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">When Dispenser Only Mode is off, the rover mode stays active. The rover receives a MOVE command before the dose time, the dispenser waits for ARRIVED, and only then begins the dispense sequence.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid var(--accent);"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Motor Speed (50-255)</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">PWM duty cycle for the dispenser motor. 150 is safe default. Apply Config saves to settings.json on ESP32 flash.</div></div>
      </div>
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.18em;text-transform:uppercase;color:var(--accent);margin:0 0 10px;">BOX TEST TAB</div>
      <div style="display:flex;flex-direction:column;gap:8px;margin-bottom:20px;">
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #6250e4;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">IR Sensor / Tray Sensor</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">IR detects a pill passing through the exit chute. The ultrasonic tray sensor confirms whether the tray is seated. If either kill switch is enabled, that sensor is shown but ignored by the live logic.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #6250e4;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">TEST ALL MOTORS (FWD 2 sec)</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Spins all dispenser motors forward at configured PWM for exactly 2 seconds. Use before first live dispense to verify H-bridge wiring.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #6250e4;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">CL / AL / Semi Per Box</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">CL and AL are toggle tests for clockwise and anticlockwise motion. Press the same test again to stop it, or let it auto-stop after 10 seconds. Semi adds a low-force forward test for smoother checking and stops on IR or on a second press.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #f59e0b;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Rover Motors - Left / Right / Both</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Each rover motor test button is now a toggle. Press once to run, press again to stop, and if you leave it running it auto-stops in 10 seconds. Semi runs the same motor path at lower speed for gentler testing.</div></div>
      </div>
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.18em;text-transform:uppercase;color:var(--accent);margin:0 0 10px;">LOGS TAB</div>
      <div style="display:flex;flex-direction:column;gap:8px;margin-bottom:20px;">
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid var(--green);"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Checkbox Selection and Delete</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Tick rows to select. Delete Selected removes only those rows. Clear All wipes entire history. Both permanent.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid var(--green);"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Download PDF / Excel</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">If checkboxes ticked, only selected rows export. If none selected, current filter exports. PDF opens print dialog; Excel downloads a .csv.</div></div>
      </div>
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.18em;text-transform:uppercase;color:var(--accent);margin:0 0 10px;">EMERGENCY STOP</div>
      <div style="background:rgba(230,34,34,.1);border-radius:10px;padding:12px 14px;border-left:3px solid #e62222;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Emergency Stop (Side Menu)</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Immediately halts all motors (including rover TT motors), clears dispense queue, resets rover interlock (roverArrived=true). In Rover Mode also sends &lt;STOP&gt; to the Uno for instant braking. If tray missing shows Put tray back on LCD until returned.</div></div>
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.18em;text-transform:uppercase;color:var(--accent);margin:14px 0 10px;">SYSTEM TAB</div>
      <div style="display:flex;flex-direction:column;gap:8px;margin-bottom:14px;">
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #00e5a0;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">IR Pill Sensor Status</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Live BLOCKED / CLEAR state for the IR sensor (GPIO 34). When a pill passes through the chute the dot turns red and reads BLOCKED. Polls every 2 sec only while System tab is open.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #00e5a0;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Tray Present Status</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Shows PRESENT (green) or REMOVED (red) based on the HC-SR04 reading vs the configured threshold. If tray is absent, no pill will drop even if a dispense is due.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #00e5a0;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Ultrasonic Live Reading</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Real-time cm reading from HC-SR04 with a colour bar — green when tray is inside the threshold, red when outside. Use this to physically position the sensor correctly above the tray slot.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #00e5a0;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Tray Detection Threshold — Apply Threshold</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Sets the cut-off distance (1–30 cm). Reading below = tray seated. Reading above = tray removed. Default 6 cm. Apply Threshold saves immediately to ESP32 flash and survives power cycles.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid #ff4d6d;"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Kill Switch Logic</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">IR kill ON means pill detection is ignored, ultrasonic kill ON means tray sensing is ignored, and turning both ON makes the dispenser run blind to both sensors. With ultrasonic kill enabled the tray workflow is skipped, and with IR kill enabled only timeout or manual stop can end a manual run.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid var(--accent);"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Dark Mode Toggle</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Switches dark / light theme. Mirrored with the sidebar toggle. Light-background palettes (Arctic Frost, Clinical Cyan, Slate Modern) auto-enable light mode when selected.</div></div>
        <div style="background:rgba(255,255,255,.04);border-radius:10px;padding:12px 14px;border-left:3px solid var(--accent);"><div style="font-family:var(--fb);font-size:.78rem;font-weight:700;margin-bottom:4px;">Colour Palette Selector (10 themes)</div><div style="font-size:.68rem;color:var(--muted);line-height:1.6;">Tap any swatch to instantly change the accent and background tone. Selection is saved in the browser and restored on next visit. Palettes: Deep Space Med, Clinical Cyan, Vitality Mint, Serene Lavender, Safety Amber, Midnight Teal, Arctic Frost, Compassion Rose, Golden Health, Slate Modern.</div></div>
      </div>
    </div>

    <div id="htab-pin-content" style="display:none;">
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.18em;text-transform:uppercase;color:var(--accent);margin:0 0 12px;">ESP32 PIN MAP</div>
      <div style="margin-bottom:16px;">
        <div style="font-size:.7rem;font-weight:700;margin-bottom:8px;">Dispenser Motors (H-Bridge)</div>
        <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;">
          <div style="background:rgba(0,198,255,.07);border:1px solid rgba(0,198,255,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#00c6ff;">GPIO 13</div><div style="font-size:.62rem;color:var(--muted);">Box 1 - Motor IN-A</div></div>
          <div style="background:rgba(0,198,255,.07);border:1px solid rgba(0,198,255,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#00c6ff;">GPIO 26</div><div style="font-size:.62rem;color:var(--muted);">Box 1 - Motor IN-B</div></div>
          <div style="background:rgba(0,198,255,.07);border:1px solid rgba(0,198,255,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#00c6ff;">GPIO 14</div><div style="font-size:.62rem;color:var(--muted);">Box 2 - Motor IN-A</div></div>
          <div style="background:rgba(0,198,255,.07);border:1px solid rgba(0,198,255,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#00c6ff;">GPIO 27</div><div style="font-size:.62rem;color:var(--muted);">Box 2 - Motor IN-B</div></div>
        </div>
      </div>
      <div style="margin-bottom:16px;">
        <div style="font-size:.7rem;font-weight:700;margin-bottom:8px;">Sensors</div>
        <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;">
          <div style="background:rgba(255,77,109,.07);border:1px solid rgba(255,77,109,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#ff4d6d;">GPIO 34</div><div style="font-size:.62rem;color:var(--muted);">IR Pill Sensor (INPUT)</div></div>
          <div style="background:rgba(255,77,109,.07);border:1px solid rgba(255,77,109,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#ff4d6d;">GPIO 32</div><div style="font-size:.62rem;color:var(--muted);">Ultrasonic TRIG</div></div>
          <div style="background:rgba(255,77,109,.07);border:1px solid rgba(255,77,109,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#ff4d6d;">GPIO 33</div><div style="font-size:.62rem;color:var(--muted);">Ultrasonic ECHO</div></div>
          <div style="background:rgba(255,77,109,.07);border:1px solid rgba(255,77,109,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#ff4d6d;">GPIO 21/22</div><div style="font-size:.62rem;color:var(--muted);">I2C SDA/SCL (LCD)</div></div>
        </div>
      </div>
      <div style="margin-bottom:16px;">
        <div style="font-size:.7rem;font-weight:700;margin-bottom:8px;">Rover Motor Test (L298N via ESP32)</div>
        <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;">
          <div style="background:rgba(245,158,11,.07);border:1px solid rgba(245,158,11,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#f59e0b;">GPIO 4</div><div style="font-size:.62rem;color:var(--muted);">Left ENA (PWM)</div></div>
          <div style="background:rgba(245,158,11,.07);border:1px solid rgba(245,158,11,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#f59e0b;">GPIO 5</div><div style="font-size:.62rem;color:var(--muted);">Left IN1</div></div>
          <div style="background:rgba(245,158,11,.07);border:1px solid rgba(245,158,11,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#f59e0b;">GPIO 18</div><div style="font-size:.62rem;color:var(--muted);">Left IN2</div></div>
          <div style="background:rgba(245,158,11,.07);border:1px solid rgba(245,158,11,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#f59e0b;">GPIO 19</div><div style="font-size:.62rem;color:var(--muted);">Right ENB (PWM)</div></div>
          <div style="background:rgba(245,158,11,.07);border:1px solid rgba(245,158,11,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#f59e0b;">GPIO 25</div><div style="font-size:.62rem;color:var(--muted);">Right IN3</div></div>
          <div style="background:rgba(245,158,11,.07);border:1px solid rgba(245,158,11,.25);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#f59e0b;">GPIO 23</div><div style="font-size:.62rem;color:var(--muted);">Right IN4</div></div>
        </div>
      </div>
      <div style="margin-bottom:16px;">
        <div style="font-size:.7rem;font-weight:700;margin-bottom:8px;">UART Rover Handshake (Serial2)</div>
        <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:10px;">
          <div style="background:rgba(98,80,228,.1);border:1px solid rgba(98,80,228,.3);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#a78bfa;">GPIO 16</div><div style="font-size:.62rem;color:var(--muted);">Serial2 RX - from Uno TX(13)</div></div>
          <div style="background:rgba(98,80,228,.1);border:1px solid rgba(98,80,228,.3);border-radius:8px;padding:8px 10px;"><div style="font-family:var(--fd);font-size:.65rem;color:#a78bfa;">GPIO 17</div><div style="font-size:.62rem;color:var(--muted);">Serial2 TX - to Uno RX(11)</div></div>
        </div>
        <div style="padding:10px 12px;background:rgba(255,255,255,.03);border-radius:8px;font-size:.63rem;color:var(--muted);line-height:1.8;">
          ESP32 to Uno: &lt;MOVE:Name&gt; - 15s before dispense |
          Uno to ESP32: &lt;ARRIVED&gt; - rover at room |
          ESP32 to Uno: &lt;DONE&gt; - patient done, rover leaves |
          GND must be shared between ESP32 and Uno!
        </div>
      </div>
      <div>
        <div style="font-size:.7rem;font-weight:700;margin-bottom:8px;">Arduino Uno (Rover_Base.ino)</div>
        <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;">
          <div style="background:rgba(255,255,255,.03);border:1px solid rgba(255,255,255,.08);border-radius:8px;padding:7px 10px;"><div style="font-family:var(--fd);font-size:.63rem;color:#94a3b8;">Pin 11</div><div style="font-size:.6rem;color:var(--muted);">SoftSerial RX (from ESP TX17)</div></div>
          <div style="background:rgba(255,255,255,.03);border:1px solid rgba(255,255,255,.08);border-radius:8px;padding:7px 10px;"><div style="font-family:var(--fd);font-size:.63rem;color:#94a3b8;">Pin 13</div><div style="font-size:.6rem;color:var(--muted);">SoftSerial TX (to ESP RX16)</div></div>
          <div style="background:rgba(255,255,255,.03);border:1px solid rgba(255,255,255,.08);border-radius:8px;padding:7px 10px;"><div style="font-family:var(--fd);font-size:.63rem;color:#94a3b8;">A0</div><div style="font-size:.6rem;color:var(--muted);">Left IR Line Sensor</div></div>
          <div style="background:rgba(255,255,255,.03);border:1px solid rgba(255,255,255,.08);border-radius:8px;padding:7px 10px;"><div style="font-family:var(--fd);font-size:.63rem;color:#94a3b8;">A1</div><div style="font-size:.6rem;color:var(--muted);">Right IR Line Sensor</div></div>
          <div style="background:rgba(255,255,255,.03);border:1px solid rgba(255,255,255,.08);border-radius:8px;padding:7px 10px;"><div style="font-family:var(--fd);font-size:.63rem;color:#94a3b8;">Pin 2/3</div><div style="font-size:.6rem;color:var(--muted);">Ultrasonic TRIG/ECHO</div></div>
          <div style="background:rgba(255,255,255,.03);border:1px solid rgba(255,255,255,.08);border-radius:8px;padding:7px 10px;"><div style="font-family:var(--fd);font-size:.63rem;color:#94a3b8;">5,6,7,8,9,10</div><div style="font-size:.6rem;color:var(--muted);">ENA,IN1-4,ENB L298N</div></div>
        </div>
      </div>
    </div>

    <div id="htab-dl-content" style="display:none;">
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.18em;text-transform:uppercase;color:var(--accent);margin:0 0 14px;">FIRMWARE FILES</div>
      <div style="display:flex;flex-direction:column;gap:12px;">
        <div style="background:rgba(255,255,255,.04);border-radius:12px;padding:16px;border:1px solid rgba(255,255,255,.08);">
          <div style="display:flex;align-items:center;gap:10px;margin-bottom:8px;">
            <div style="width:36px;height:36px;border-radius:8px;background:rgba(0,198,255,.15);display:flex;align-items:center;justify-content:center;font-size:1.2rem;">&#128138;</div>
            <div><div style="font-family:var(--fb);font-size:.82rem;font-weight:700;">FellowMed PRO V20 (rover)</div><div style="font-size:.62rem;color:var(--muted);">ESP32 - Main Dispenser Firmware</div></div>
          </div>
          <div style="font-size:.65rem;color:var(--muted);line-height:1.6;margin-bottom:12px;">Includes scheduling, rover handshake, tray state machine, web UI, motor control, LittleFS, and all API routes.</div>
          <button onclick="downloadFirmware()" style="width:100%;padding:11px;background:var(--accent);color:#fff;border:none;border-radius:8px;font-family:var(--fb);font-size:.78rem;font-weight:700;cursor:pointer;">Download FellowMed PRO V20.ino</button>
        </div>
        <div style="background:rgba(255,255,255,.04);border-radius:12px;padding:16px;border:1px solid rgba(255,255,255,.08);">
          <div style="display:flex;align-items:center;gap:10px;margin-bottom:8px;">
            <div style="width:36px;height:36px;border-radius:8px;background:rgba(245,158,11,.15);display:flex;align-items:center;justify-content:center;font-size:1.2rem;">&#128663;</div>
            <div><div style="font-family:var(--fb);font-size:.82rem;font-weight:700;">Rover_Base.ino</div><div style="font-size:.62rem;color:var(--muted);">Arduino Uno - Line Following Rover</div></div>
          </div>
          <div style="font-size:.65rem;color:var(--muted);line-height:1.6;margin-bottom:12px;">Includes UART handshake, L298N motor control, IR line following, ultrasonic obstacle avoidance, ARRIVED/DONE protocol.</div>
          <button onclick="downloadRoverCode()" style="width:100%;padding:11px;background:#f59e0b;color:#000;border:none;border-radius:8px;font-family:var(--fb);font-size:.78rem;font-weight:700;cursor:pointer;">Download Rover_Base.ino</button>
        </div>
        <div style="padding:12px 14px;background:rgba(245,158,11,.07);border-radius:10px;border-left:3px solid #f59e0b;font-size:.65rem;color:var(--muted);line-height:1.8;">
          Flash Instructions: 1) Open Arduino IDE, select board and port. 2) Install libs: ArduinoJson, LiquidCrystal_I2C, uRTCLib for ESP32. SoftwareSerial stays built in for Uno. 3) Upload the ESP32 sketch first, then Rover_Base to the Uno. 4) Upload any required LittleFS assets used by your current build.
        </div>
      </div>
    </div>

  </div>
</div>

<!-- ABOUT PANEL -->
<div id="aboutPanel">
  <button class="modal-close" onclick="closeAbout()" style="z-index:20;">×</button>
  <div class="about-content">
    <div class="about-head">FellowMed Pro</div>
    <div class="about-tabs">
      <button class="about-tab active" id="aboutTab-project" onclick="aboutTab('project')">Project</button>
      <button class="about-tab" id="aboutTab-future" onclick="aboutTab('future')">Future Scope</button>
    </div>
    <div class="about-scroll">
      <div class="about-page active about-copy" id="aboutPage-project">
        <h3>Project Overview</h3>
        <p>FellowMed Pro is an autonomous, smart medical appliance designed to automate and monitor the delivery of medication. This project integrates a centralized dispensing unit with a mobile robotic base to provide a complete end-to-end healthcare solution.</p>

        <h3>Why This Project Is Done</h3>
        <ul class="about-list">
          <li>Reducing medical errors by automating pill timing and pill count with the RTC-driven schedule.</li>
          <li>Improving mechanical reliability with intelligent unjamming logic that can recover from stuck pills.</li>
          <li>Adding a safety watchdog through tray monitoring so the machine can react when the tray is missing or returned.</li>
          <li>Providing data accountability through flash-based dispense history with downloadable PDF and Excel reports.</li>
        </ul>

        <h3>Who It Is For</h3>
        <p>The system is designed for hospital patients, elderly or homebound users who need reliable medication schedules, and healthcare providers or caregivers who need to manage multiple patient profiles and monitor compliance from a web dashboard.</p>

        <h3>How the System Works</h3>
        <ul class="about-list">
          <li>The ESP32 dispenser serves the dashboard, stores patient schedules, manages the schedule logic, logs dispense history, and starts the delivery sequence.</li>
          <li>The rover base handles movement with line-following and obstacle-aware travel, then sends bedside arrival confirmation before pill release in rover mode.</li>
        </ul>

        <h3>Key Technical Features</h3>
        <ul class="about-list">
          <li>Dispenser Only Mode for tabletop use without the rover base.</li>
          <li>Offline operation with LittleFS, so the system can work without internet access.</li>
          <li>UART communication between the dispenser and rover controllers.</li>
          <li>LCD and motor-noise hardening to improve hardware stability.</li>
          <li>Smart jam recovery, sensor monitoring, and dispense reporting.</li>
        </ul>
      </div>

      <div class="about-page about-copy" id="aboutPage-future">
        <h3>Future Scope</h3>
        <ul class="about-list">
          <li>Language options including Malayalam, Hindi, Tamil, and Telugu.</li>
          <li>An instruction box for patients so caregivers can attach custom guidance and reminders.</li>
          <li>A camera for facial recognition and GPS for precise location awareness.</li>
          <li>A speaker to communicate with the patient or anyone standing in front of the system.</li>
          <li>LIDAR for richer navigation and environment sensing.</li>
        </ul>
      </div>
    </div>
  </div>
</div>

<div id="shell">

  <!-- TOP NAV -->
  <div id="topnav">
    <div style="display:flex;align-items:center;">
      <div class="burger" id="burgerBtn" onclick="toggleMenu()">
        <svg viewBox="0 0 32 32">
          <path class="line line-top-bottom" d="M27 10 13 10C10.8 10 9 8.2 9 6 9 3.5 10.8 2 13 2 15.2 2 17 3.8 17 6L17 26C17 28.2 18.8 30 21 30 23.2 30 25 28.2 25 26 25 23.8 23.2 22 21 22L7 22"></path>
          <path class="line" d="M7 16 27 16"></path>
        </svg>
      </div>
      <div class="nav-logo">&#10022; FELLOW<em>MED</em></div>
    </div>
    <span id="nav-clock">00:00:00</span>
  </div>

  <!-- SIDE MENU & OVERLAY -->
  <div id="menuOverlay" style="position:fixed;inset:0;background:rgba(0,0,0,0.6);z-index:298;display:none;opacity:0;transition:opacity .3s;" onclick="toggleMenu()"></div>
  <div class="side-menu" id="sideMenu">
    <button class="sm-link" onclick="openHelp()">HELP</button>
    <button class="sm-link" onclick="openAbout()">ABOUT</button>
    
    <div style="margin-top:24px; padding-top:20px; border-top:1px solid var(--border);">
      <div style="font-family:var(--fd); font-size:0.6rem; color:var(--muted); margin-bottom:12px; letter-spacing:0.12em; font-weight:700;">SETTINGS</div>
      <div style="display:flex; align-items:center; justify-content:space-between; padding: 0 4px;">
        <span style="font-family:var(--fb); font-size:0.85rem; font-weight:700; color:var(--text); letter-spacing:0.05em;">Dark Theme</span>
        <label class="theme-switch">
          <!-- Checked by default for starting in dark mode -->
          <input type="checkbox" class="theme-switch__checkbox" checked="checked" onchange="toggleLightMode()">
          <div class="theme-switch__container">
            <div class="theme-switch__clouds"></div>
            <div class="theme-switch__stars-container">
              <svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 144 55" fill="none"><path fill-rule="evenodd" clip-rule="evenodd" d="M135.831 3.00688C135.055 3.85027 134.111 4.29946 133 4.35447C134.111 4.40947 135.055 4.85867 135.831 5.71123C136.607 6.55462 136.996 7.56303 136.996 8.72727C136.996 7.95722 137.172 7.25134 137.525 6.59129C137.886 5.93124 138.372 5.39954 138.98 5.00535C139.598 4.60199 140.268 4.39114 141 4.35447C139.88 4.2903 138.936 3.85027 138.16 3.00688C137.384 2.16348 136.996 1.16425 136.996 0C136.996 1.16425 136.607 2.16348 135.831 3.00688ZM31 23.3545C32.1114 23.2995 33.0551 22.8503 33.8313 22.0069C34.6075 21.1635 34.9956 20.1642 34.9956 19C34.9956 20.1642 35.3837 21.1635 36.1599 22.0069C36.9361 22.8503 37.8798 23.2903 39 23.3545C38.2679 23.3911 37.5976 23.602 36.9802 24.0053C36.3716 24.3995 35.8864 24.9312 35.5248 25.5913C35.172 26.2513 34.9956 26.9572 34.9956 27.7273C34.9956 26.563 34.6075 25.5546 33.8313 24.7112C33.0551 23.8587 32.1114 23.4095 31 23.3545ZM0 36.3545C1.11136 36.2995 2.05513 35.8503 2.83131 35.0069C3.6075 34.1635 3.99559 33.1642 3.99559 32C3.99559 33.1642 4.38368 34.1635 5.15987 35.0069C5.93605 35.8503 6.87982 36.2903 8 36.3545C7.26792 36.3911 6.59757 36.602 5.98015 37.0053C5.37155 37.3995 4.88644 37.9312 4.52481 38.5913C4.172 39.2513 3.99559 39.9572 3.99559 40.7273C3.99559 39.563 3.6075 38.5546 2.83131 37.7112C2.05513 36.8587 1.11136 36.4095 0 36.3545ZM56.8313 24.0069C56.0551 24.8503 55.1114 25.2995 54 25.3545C55.1114 25.4095 56.0551 25.8587 56.8313 26.7112C57.6075 27.5546 57.9956 28.563 57.9956 29.7273C57.9956 28.9572 58.172 28.2513 58.5248 27.5913C58.8864 26.9312 59.3716 26.3995 59.9802 26.0053C60.5976 25.602 61.2679 25.3911 62 25.3545C60.8798 25.2903 59.9361 24.8503 59.1599 24.0069C58.3837 23.1635 57.9956 22.1642 57.9956 21C57.9956 22.1642 57.6075 23.1635 56.8313 24.0069ZM81 25.3545C82.1114 25.2995 83.0551 24.8503 83.8313 24.0069C84.6075 23.1635 84.9956 22.1642 84.9956 21C84.9956 22.1642 85.3837 23.1635 86.1599 24.0069C86.9361 24.8503 87.8798 25.2903 89 25.3545C88.2679 25.3911 87.5976 25.602 86.9802 26.0053C86.3716 26.3995 85.8864 26.9312 85.5248 27.5913C85.172 28.2513 84.9956 28.9572 84.9956 29.7273C84.9956 28.563 84.6075 27.5546 83.8313 26.7112C83.0551 25.8587 82.1114 25.4095 81 25.3545ZM136 36.3545C137.111 36.2995 138.055 35.8503 138.831 35.0069C139.607 34.1635 139.996 33.1642 139.996 32C139.996 33.1642 140.384 34.1635 141.16 35.0069C141.936 35.8503 142.88 36.2903 144 36.3545C143.268 36.3911 142.598 36.602 141.98 37.0053C141.372 37.3995 140.886 37.9312 140.525 38.5913C140.172 39.2513 139.996 39.9572 139.996 40.7273C139.996 39.563 139.607 38.5546 138.831 37.7112C138.055 36.8587 137.111 36.4095 136 36.3545ZM101.831 49.0069C101.055 49.8503 100.111 50.2995 99 50.3545C100.111 50.4095 101.055 50.8587 101.831 51.7112C102.607 52.5546 102.996 53.563 102.996 54.7273C102.996 53.9572 103.172 53.2513 103.525 52.5913C103.886 51.9312 104.372 51.3995 104.98 51.0053C105.598 50.602 106.268 50.3911 107 50.3545C105.88 50.2903 104.936 49.8503 104.16 49.0069C103.384 48.1635 102.996 47.1642 102.996 46C102.996 47.1642 102.607 48.1635 101.831 49.0069Z" fill="currentColor"></path></svg>
            </div>
            <div class="theme-switch__circle-container">
              <div class="theme-switch__sun-moon-container">
                <div class="theme-switch__moon">
                  <div class="theme-switch__spot"></div>
                  <div class="theme-switch__spot"></div>
                  <div class="theme-switch__spot"></div>
                </div>
              </div>
            </div>
          </div>
        </label>
      </div>
      
      <div style="margin-top:20px; text-align:center;">
        <button class="admin-stop-btn" onclick="stopSystem()">
          <span class="text">EMERGENCY STOP</span>
          <span class="icon"><svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" viewBox="0 0 24 24"><path d="M24 20.188l-8.315-8.209 8.2-8.282-3.697-3.697-8.212 8.318-8.31-8.203-3.666 3.666 8.321 8.24-8.206 8.313 3.666 3.666 8.237-8.318 8.285 8.203z"></path></svg></span>
        </button>
        <button class="glow-see-more">
          <span style="position:relative; z-index:20;">See more</span>
        </button>
      </div>
    </div>
  </div>

  <!-- TAB BAR -->
  <div id="tabbar">
    <button class="tab active" onclick="showPage('p1',this)">
      <svg viewBox="0 0 24 24"><path d="M17 21v-2a4 4 0 0 0-4-4H5a4 4 0 0 0-4 4v2"/><circle cx="9" cy="7" r="4"/><path d="M23 21v-2a4 4 0 0 0-3-3.87"/><path d="M16 3.13a4 4 0 0 1 0 7.75"/></svg>
      PATIENTS
    </button>
    <button class="tab" onclick="showPage('p_boxcfg',this)">
      <svg viewBox="0 0 24 24"><rect x="3" y="3" width="7" height="7"/><rect x="14" y="3" width="7" height="7"/><rect x="3" y="14" width="7" height="7"/><rect x="14" y="14" width="7" height="7"/></svg>
      BOX CFG
    </button>
    <button class="tab" onclick="showPage('p2',this)">
      <svg viewBox="0 0 24 24"><rect x="2" y="3" width="20" height="14" rx="2"/><path d="M8 21h8M12 17v4"/></svg>
      BOX TEST
    </button>
    <button class="tab" onclick="showPage('p3',this)">
      <svg viewBox="0 0 24 24"><path d="M14 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V8z"/><polyline points="14 2 14 8 20 8"/><line x1="16" y1="13" x2="8" y2="13"/><line x1="16" y1="17" x2="8" y2="17"/><polyline points="10 9 9 9 8 9"/></svg>
      LOGS
    </button>
    <button class="tab" onclick="showPage('p_sys',this)">
      <svg viewBox="0 0 24 24"><circle cx="12" cy="12" r="3"/><path d="M19.07 4.93a10 10 0 0 1 0 14.14"/><path d="M4.93 4.93a10 10 0 0 0 0 14.14"/><path d="M12 2v2M12 20v2M2 12h2M20 12h2"/></svg>
      SYSTEM
    </button>
  </div>

  <!-- ═══ PAGE 1: PATIENTS ═══ -->
  <div class="page active" id="p1">
    <div class="section-title">Patient Profiles</div>
    <div class="patient-grid" id="patientGrid"></div>
  </div>

  <!-- ═══ PAGE BOX CFG: GLOBAL BOX NAMES ═══ -->
  <div class="page" id="p_boxcfg">
    <div class="section-title">Global Box Names</div>
    <div class="card" style="margin-bottom:16px;">
      <div style="font-size:.7rem;color:var(--muted);margin-bottom:14px;line-height:1.6;">Name each physical box here. These names appear everywhere — in patient assignment, history, and PDF reports.</div>
      <div id="boxCfgFields"></div>
      <button class="btn btn-primary btn-sm" style="width:100%;margin-top:4px;" onclick="saveBoxNames()">Save Box Names</button>
    </div>
  </div>

  <!-- ═══ PAGE 2: BOX TESTING ═══ -->
  <div class="page" id="p2">
    <div class="section-title">Hardware Testing</div>
    <div style="display:flex;gap:16px;">
      <div class="ir-status" style="flex:1;margin-bottom:0;">
        <div class="sdot" id="irDot"></div>
        <span class="ir-label">IR Sensor</span>
        <span class="ir-val" id="irVal">CLEAR</span>
      </div>
      <div class="ir-status" style="flex:1;margin-bottom:0;">
        <div class="sdot" id="trayDot"></div>
        <span class="ir-label">Tray Sensor</span>
        <span class="ir-val" id="trayVal">-- cm</span>
      </div>
    </div>
    <div style="margin-top:16px;">
      <button class="btn btn-primary" style="width:100%;font-weight:bold;background:#6250e4;font-size:0.8rem;padding:12px;" onclick="testAllMotors(this)">TEST ALL MOTORS (FWD - 2 SEC)</button>
    </div>
    <div id="boxGrid" style="margin-top:16px;"></div>

    <!-- ═══ ROVER MOTOR TEST ═══ -->
    <div class="section-title" style="margin-top:20px;margin-bottom:12px;">Rover Motors (L298N)</div>
    <div style="display:grid;grid-template-columns:1fr 1fr;gap:12px;" id="roverGrid">
      <!-- Left Motor -->
      <div class="box-card" style="--acc:#f59e0b;">
        <div class="box-header">
          <span class="box-name">Left Motor</span>
          <span style="font-size:.6rem;color:var(--muted);">ENA</span>
        </div>
        <div class="box-btns">
          <button class="bx-btn bx-disp" style="--acc:#f59e0b" onclick="roverMotor('L','FWD')">TEST</button>
          <button class="bx-btn bx-semi" onclick="roverMotor('L','SEMI')">SEMI</button>
          <button class="bx-btn bx-semi" style="grid-column:1/-1;" onclick="roverMotor('L','REV')">REVERSE</button>
        </div>
      </div>
      <!-- Right Motor -->
      <div class="box-card" style="--acc:#10b981;">
        <div class="box-header">
          <span class="box-name">Right Motor</span>
          <span style="font-size:.6rem;color:var(--muted);">ENB</span>
        </div>
        <div class="box-btns">
          <button class="bx-btn bx-disp" style="--acc:#10b981" onclick="roverMotor('R','FWD')">TEST</button>
          <button class="bx-btn bx-semi" onclick="roverMotor('R','SEMI')">SEMI</button>
          <button class="bx-btn bx-semi" style="grid-column:1/-1;" onclick="roverMotor('R','REV')">REVERSE</button>
        </div>
      </div>
      <!-- Both Motors Together -->
      <div class="box-card" style="--acc:#6250e4;grid-column:1/-1;">
        <div class="box-header">
          <span class="box-name">Both Motors</span>
          <span style="font-size:.6rem;color:var(--muted);">Combined</span>
        </div>
        <div style="display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;padding:0 8px 8px;">
          <button class="bx-btn bx-disp" style="--acc:#6250e4" onclick="roverMotor('BOTH','FWD')">TEST</button>
          <button class="bx-btn bx-semi" onclick="roverMotor('BOTH','SEMI')">SEMI</button>
          <button class="bx-btn bx-semi" onclick="roverMotor('BOTH','REV')">REVERSE</button>
        </div>
      </div>
    </div>
  </div>

  <!-- ═══ PAGE 3: LOGS ═══ -->
  <div class="page" id="p3">
    <div style="display:flex;gap:10px;margin-bottom:16px;">
      <button class="pdf-btn" onclick="downloadPDF()" style="margin-bottom:0;flex:1;">
        <svg viewBox="0 0 24 24"><path d="M21 15v4a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2v-4"/><polyline points="7 10 12 15 17 10"/><line x1="12" y1="15" x2="12" y2="3"/></svg>
        Download PDF
      </button>
      <button class="pdf-btn" onclick="downloadExcel()" style="margin-bottom:0;flex:1;background:var(--accent);color:#fff;box-shadow:0 4px 14px rgba(124,106,255,.3);">
        <svg viewBox="0 0 24 24"><path d="M14 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V8z"/><polyline points="14 2 14 8 20 8"/><line x1="16" y1="13" x2="8" y2="13"/><line x1="16" y1="17" x2="8" y2="17"/><polyline points="10 9 9 9 8 9"/></svg>
        Download Excel
      </button>
    </div>
    <div style="display:flex;align-items:center;justify-content:space-between;margin-bottom:14px;">
      <div class="section-title" style="margin-bottom:0;">Dispense History</div>
      <button class="btn btn-ghost btn-sm" id="refreshLogsBtn" onclick="manualRefreshLogs()" style="display:flex;align-items:center;gap:6px;font-size:.68rem;">
        <svg viewBox="0 0 24 24" style="width:13px;height:13px;stroke:currentColor;fill:none;stroke-width:2.5;stroke-linecap:round;stroke-linejoin:round;"><polyline points="23 4 23 10 17 10"/><polyline points="1 20 1 14 7 14"/><path d="M3.51 9a9 9 0 0 1 14.85-3.36L23 10M1 14l4.64 4.36A9 9 0 0 0 20.49 15"/></svg>
        Refresh
      </button>
    </div>
    <div class="log-filter" id="logFilter"></div>
    <div class="clear-hist-row" style="justify-content: flex-end; gap: 12px;">
      <button class="ui-del-btn yellow-btn" data-text="Delete Selected" onclick="clearSelectedHistory()">
        <svg viewBox="0 0 448 512" class="svgIcon"><path d="M135.2 17.7L128 32H32C14.3 32 0 46.3 0 64S14.3 96 32 96H416c17.7 0 32-14.3 32-32s-14.3-32-32-32H320l-7.2-14.3C307.4 6.8 296.3 0 284.2 0H163.8c-12.1 0-23.2 6.8-28.6 17.7zM416 128H32L53.2 467c1.6 25.3 22.6 45 47.9 45H346.9c25.3 0 46.3-19.7 47.9-45L416 128z"></path></svg>
      </button>
      <button class="ui-del-btn" data-text="Clear All" onclick="clearAllHistory()">
        <svg viewBox="0 0 448 512" class="svgIcon"><path d="M135.2 17.7L128 32H32C14.3 32 0 46.3 0 64S14.3 96 32 96H416c17.7 0 32-14.3 32-32s-14.3-32-32-32H320l-7.2-14.3C307.4 6.8 296.3 0 284.2 0H163.8c-12.1 0-23.2 6.8-28.6 17.7zM416 128H32L53.2 467c1.6 25.3 22.6 45 47.9 45H346.9c25.3 0 46.3-19.7 47.9-45L416 128z"></path></svg>
      </button>
    </div>
    <div id="logBody"></div>
  </div>


  <!-- ═══ PAGE SYSTEM ═══ -->
  <div class="page" id="p_sys">
    <div class="section-title">System Monitor</div>

    <!-- ── Sensor Status Cards ── -->
    <div style="display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-bottom:16px;">
      <div style="background:var(--card);border:1px solid var(--border);border-radius:14px;padding:14px 12px;text-align:center;">
        <div style="font-family:var(--fd);font-size:.55rem;letter-spacing:.15em;text-transform:uppercase;color:var(--muted);margin-bottom:10px;">IR Pill Sensor</div>
        <div id="sys-irDot" class="sdot" style="margin:0 auto 8px;"></div>
        <div id="sys-irVal" style="font-family:var(--fb);font-size:.85rem;font-weight:700;color:var(--green);">CLEAR</div>
      </div>
      <div style="background:var(--card);border:1px solid var(--border);border-radius:14px;padding:14px 12px;text-align:center;">
        <div style="font-family:var(--fd);font-size:.55rem;letter-spacing:.15em;text-transform:uppercase;color:var(--muted);margin-bottom:10px;">Tray Present</div>
        <div id="sys-trayDot" class="sdot" style="margin:0 auto 8px;"></div>
        <div id="sys-trayStatus" style="font-family:var(--fb);font-size:.85rem;font-weight:700;color:var(--green);">PRESENT</div>
      </div>
    </div>

    <!-- ── Ultrasonic Live Distance ── -->
    <div style="background:var(--card);border:1px solid var(--border);border-radius:14px;padding:16px;margin-bottom:16px;">
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.15em;text-transform:uppercase;color:var(--muted);margin-bottom:12px;">Ultrasonic Live Reading</div>
      <div style="display:flex;align-items:flex-end;gap:6px;margin-bottom:6px;">
        <div id="sys-distNum" style="font-family:var(--fd);font-size:2.6rem;font-weight:800;color:var(--accent);line-height:1;">--</div>
        <div style="font-family:var(--fd);font-size:1rem;color:var(--muted);margin-bottom:6px;">cm</div>
      </div>
      <div id="sys-distBar" style="height:6px;border-radius:4px;background:var(--border);overflow:hidden;margin-bottom:8px;">
        <div id="sys-distFill" style="height:100%;width:0%;background:var(--accent);transition:width .4s;border-radius:4px;"></div>
      </div>
      <div id="sys-distLabel" style="font-size:.65rem;color:var(--muted);">Measuring...</div>
    </div>

    <!-- ── Tray Threshold Settings ── -->
    <div style="background:var(--card);border:1px solid var(--border);border-radius:14px;padding:16px;margin-bottom:16px;">
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.15em;text-transform:uppercase;color:var(--muted);margin-bottom:12px;">Tray Detection Threshold</div>
      <div style="font-size:.68rem;color:var(--muted);margin-bottom:12px;line-height:1.6;">If the ultrasonic reads <b>below</b> this value, the tray is considered <b style="color:var(--green);">PRESENT</b>. Above it = <b style="color:var(--red);">REMOVED</b>.</div>
      <div style="display:flex;align-items:center;gap:10px;margin-bottom:8px;">
        <div style="flex:1;"><label style="font-size:.65rem;font-weight:700;margin-bottom:4px;display:block;">Tray-In Distance (cm)</label>
          <input type="number" id="sys-trayIn" value="6" min="1" max="30" step="0.5"
            style="width:100%;padding:9px 12px;background:rgba(255,255,255,.04);border:1px solid var(--border);border-radius:10px;color:var(--text);font-family:var(--fb);font-size:.85rem;outline:none;">
        </div>
      </div>
      <button onclick="saveTrayThreshold()" style="width:100%;padding:11px;background:var(--accent);color:#fff;border:none;border-radius:10px;font-family:var(--fb);font-size:.78rem;font-weight:700;cursor:pointer;transition:opacity .2s;" onmouseover="this.style.opacity='.85'" onmouseout="this.style.opacity='1'">Apply Threshold</button>
    </div>

    <div style="background:var(--card);border:1px solid var(--border);border-radius:14px;padding:16px;margin-bottom:16px;">
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.15em;text-transform:uppercase;color:var(--muted);margin-bottom:10px;">Sensor Kill Switches</div>
      <div style="font-size:.68rem;color:var(--muted);line-height:1.7;">When a kill switch is on, that sensor is ignored by the dispensing logic. If both are on, the machine will ignore both pill-detection and tray-detection feedback.</div>
      <div class="kill-switch-grid">
        <div class="kill-switch-card">
          <div class="kill-switch-title">IR Sensor Kill</div>
          <label class="switch">
            <input id="killIrSwitch" type="checkbox" onchange="toggleKillSwitch('ir', this.checked)">
            <div class="button">
              <div class="light"></div>
              <div class="dots"></div>
              <div class="characters"></div>
              <div class="shine"></div>
              <div class="shadow"></div>
            </div>
          </label>
          <div class="switch-status" id="killIrStatus">IR ACTIVE</div>
          <div class="kill-switch-note">IR blocked/clear input is ignored while this switch is on.</div>
        </div>
        <div class="kill-switch-card">
          <div class="kill-switch-title">Ultrasonic Kill</div>
          <label class="switch">
            <input id="killUltraSwitch" type="checkbox" onchange="toggleKillSwitch('ultra', this.checked)">
            <div class="button">
              <div class="light"></div>
              <div class="dots"></div>
              <div class="characters"></div>
              <div class="shine"></div>
              <div class="shadow"></div>
            </div>
          </label>
          <div class="switch-status" id="killUltraStatus">TRAY ACTIVE</div>
          <div class="kill-switch-note">Tray distance, tray removal, and tray return checks are skipped.</div>
        </div>
      </div>
    </div>

    <!-- ── Appearance ── -->
    <div style="background:var(--card);border:1px solid var(--border);border-radius:14px;padding:16px;margin-bottom:16px;">
      <div style="font-family:var(--fd);font-size:.6rem;letter-spacing:.15em;text-transform:uppercase;color:var(--muted);margin-bottom:14px;">Appearance</div>
      <div style="display:flex;align-items:center;justify-content:space-between;margin-bottom:16px;">
        <div>
          <div style="font-family:var(--fb);font-size:.85rem;font-weight:700;margin-bottom:2px;">Dark Mode</div>
          <div style="font-size:.62rem;color:var(--muted);">Toggle light / dark theme</div>
        </div>
        <label class="theme-switch">
          <input type="checkbox" id="sys-darkToggle" class="theme-switch__checkbox" checked onchange="syncDarkToggle(this.checked)">
          <div class="theme-switch__container">
            <div class="theme-switch__clouds"></div>
            <div class="theme-switch__stars-container"><svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 144 55" fill="none"><path fill-rule="evenodd" clip-rule="evenodd" d="M135.831 3.00688C135.055 3.85027 134.111 4.29946 133 4.35447C134.111 4.40947 135.055 4.85867 135.831 5.71123C136.607 6.55462 136.996 7.56303 136.996 8.72727C136.996 7.95722 137.172 7.25134 137.525 6.59129C137.886 5.93124 138.372 5.39954 138.98 5.00535C139.598 4.60199 140.268 4.39114 141 4.35447C139.88 4.2903 138.936 3.85027 138.16 3.00688C137.384 2.16348 136.996 1.16425 136.996 0C136.996 1.16425 136.607 2.16348 135.831 3.00688Z" fill="currentColor"></path></svg></div>
            <div class="theme-switch__circle-container"><div class="theme-switch__sun-moon-container"><div class="theme-switch__moon"><div class="theme-switch__spot"></div><div class="theme-switch__spot"></div><div class="theme-switch__spot"></div></div></div></div>
          </div>
        </label>
      </div>

      <!-- ── Colour Palette Grid ── -->
      <div style="font-family:var(--fd);font-size:.58rem;letter-spacing:.12em;text-transform:uppercase;color:var(--muted);margin-bottom:10px;">Colour Palette</div>
      <div id="paletteGrid" style="display:grid;grid-template-columns:repeat(5,1fr);gap:8px;"></div>
    </div>
  </div>
  <!-- STATUS BAR -->
  <div id="statusbar">
    <div class="sdot" id="sysDot"></div>
    <span id="sys-status">SYSTEM IDLE</span>
  </div>
</div>

<!-- OVERLAY -->
<div id="overlay" onclick="closePanel()"></div>

<!-- ═══════════════════════════════════════
     PANEL: ADD / EDIT PATIENT
═══════════════════════════════════════ -->
<div class="panel" id="patientPanel">
  <div style="display:flex;align-items:flex-start;justify-content:space-between;margin-bottom:12px;">
    <div class="panel-title" id="patPanelTitle" style="margin-bottom:0;">NEW PATIENT</div>
    <button class="btn btn-ghost btn-sm" onclick="fillRandomPatient()" style="font-size:0.6rem;padding:6px 12px;display:flex;align-items:center;gap:4px;">
      <svg viewBox="0 0 24 24" style="width:12px;height:12px;stroke:currentColor;fill:none;stroke-width:2;"><rect x="3" y="3" width="18" height="18" rx="2" ry="2"/><circle cx="8.5" cy="8.5" r="1.5"/><circle cx="15.5" cy="8.5" r="1.5"/><circle cx="15.5" cy="15.5" r="1.5"/><circle cx="8.5" cy="15.5" r="1.5"/><circle cx="12" cy="12" r="1.5"/></svg>
      RANDOM
    </button>
  </div>

  <!-- Photo + Name row -->
  <div class="photo-upload-wrap">
    <div class="photo-circle" id="photoCircle" onclick="document.getElementById('pt-photo-input').click()">
      <img id="pt-photo-preview" src="" alt="">
      <div class="photo-placeholder">
        <svg viewBox="0 0 24 24"><circle cx="12" cy="8" r="4"/><path d="M4 20c0-4 3.6-7 8-7s8 3 8 7"/></svg>
        <span>PHOTO</span>
      </div>
    </div>
    <input type="file" id="pt-photo-input" accept="image/*" style="display:none" onchange="handlePhotoUpload(this)">
    <div class="photo-info">
      <div class="pi-name" id="pt-photo-name">No photo</div>
      <div class="pi-hint">Tap circle to upload patient photo.<br>JPG / PNG supported.</div>
    </div>
  </div>

  <!-- Name -->
  <div class="field"><label>Full Name</label><input type="text" id="pt-name" placeholder="e.g. John Doe" maxlength="30" oninput="updatePhotoName()"></div>

  <!-- Age + Gender -->
  <div style="display:grid;grid-template-columns:1fr 1fr;gap:10px;">
    <div class="field"><label>Age</label><input type="number" id="pt-age" placeholder="Years" min="1" max="120"></div>
    <div class="field"><label>Gender</label>
      <select id="pt-gender">
        <option value="">Select</option>
        <option value="Male">Male</option>
        <option value="Female">Female</option>
        <option value="Other">Other</option>
      </select>
    </div>
  </div>

  <!-- Height + Weight -->
  <div style="display:grid;grid-template-columns:1fr 1fr;gap:10px;">
    <div class="field"><label>Height (cm)</label><input type="number" id="pt-height" placeholder="cm" min="50" max="250"></div>
    <div class="field"><label>Weight (kg)</label><input type="number" id="pt-weight" placeholder="kg" min="1" max="300"></div>
  </div>

  <!-- Diagnosis -->
  <div class="field"><label>Diagnosis / Notes</label><textarea id="pt-notes" placeholder="Optional notes..."></textarea></div>

  <!-- Box tick selector -->
  <div class="field">
    <label>Assign Boxes — tick the boxes this patient uses</label>
    <div class="box-tick-grid" id="boxTickGrid"></div>
  </div>

  <!-- Prescription / Medical files -->
  <div class="field">
    <label>Prescription &amp; Medical Files</label>
    <div class="file-drop-zone" id="fileDropZone"
      onclick="document.getElementById('pt-files-input').click()"
      ondragover="event.preventDefault();this.classList.add('drag-over')"
      ondragleave="this.classList.remove('drag-over')"
      ondrop="handleFileDrop(event)">
      <div class="fdz-icon">📎</div>
      <div class="fdz-label">Tap to attach or drag files here<br><strong>JPG · PNG · PDF</strong> supported</div>
    </div>
    <input type="file" id="pt-files-input" accept="image/*,.pdf" multiple style="display:none" onchange="handleFileAttach(this)">
    <div class="file-list" id="ptFileList"></div>
  </div>

  <div class="panel-footer">
    <button class="btn btn-ghost btn-sm" onclick="closePanel()">Cancel</button>
    <button class="btn btn-danger btn-sm" id="pt-del-btn" onclick="deletePatient()" style="display:none">Delete</button>
    <button class="btn btn-primary btn-sm" onclick="savePatient()">Save Patient</button>
  </div>
</div>

<!-- ═══════════════════════════════════════
     PANEL: BOX CONFIG (schedule/dispense)
═══════════════════════════════════════ -->
<div class="panel" id="boxPanel">
  <div class="panel-title" id="boxPanelTitle">BOX 1</div>
  <!-- schedule list -->
  <div class="section-title" style="margin-bottom:10px">Schedules</div>
  <div id="bpSchedList" style="min-height:30px;margin-bottom:12px;"></div>
  <!-- add schedule -->
  <div style="display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:8px;">
    <div class="field" style="margin:0"><label>Time</label><input type="time" id="bp-time" value="08:00"></div>
    <div class="field" style="margin:0"><label>Pills</label><input type="number" id="bp-pills" value="1" min="1" max="20"></div>
  </div>
  <div class="field" style="margin-bottom:8px;">
    <label>Repeat</label>
    <select id="bp-repeat" onchange="toggleRepeatUI()" style="width:100%;padding:10px 12px;background:rgba(255,255,255,.04);border:1px solid var(--border);border-radius:10px;color:var(--text);font-family:var(--fb);font-size:.85rem;outline:none;">
      <option value="daily">Daily</option>
      <option value="weekly">Weekly — pick days</option>
      <option value="date">Specific Date</option>
    </select>
  </div>
  <div id="bp-week-picker" style="display:none;margin-bottom:8px;">
    <div style="font-size:.6rem;font-weight:700;letter-spacing:.12em;text-transform:uppercase;color:var(--muted);margin-bottom:6px;">Days of Week</div>
    <div style="display:flex;gap:5px;flex-wrap:wrap;">
      <button type="button" class="day-chip" data-day="1" onclick="this.classList.toggle('sel')">Mon</button>
      <button type="button" class="day-chip" data-day="2" onclick="this.classList.toggle('sel')">Tue</button>
      <button type="button" class="day-chip" data-day="3" onclick="this.classList.toggle('sel')">Wed</button>
      <button type="button" class="day-chip" data-day="4" onclick="this.classList.toggle('sel')">Thu</button>
      <button type="button" class="day-chip" data-day="5" onclick="this.classList.toggle('sel')">Fri</button>
      <button type="button" class="day-chip" data-day="6" onclick="this.classList.toggle('sel')">Sat</button>
      <button type="button" class="day-chip" data-day="7" onclick="this.classList.toggle('sel')">Sun</button>
    </div>
  </div>
  <div id="bp-date-picker" style="display:none;margin-bottom:8px;">
    <div class="field" style="margin:0"><label>Date</label><input type="date" id="bp-date" style="width:100%;padding:10px 12px;background:rgba(255,255,255,.04);border:1px solid var(--border);border-radius:10px;color:var(--text);font-family:var(--fb);font-size:.85rem;outline:none;"></div>
  </div>
  <button class="btn btn-primary btn-sm" style="width:100%;margin-bottom:16px;" onclick="addSchedule()">+ Add Time Slot</button>
  <!-- dispense now -->
  <div style="display:grid;grid-template-columns:1fr 1fr;gap:8px;">
    <button class="btn btn-ghost btn-sm" onclick="doSemi()">Semi Mode</button>
    <button class="btn btn-primary btn-sm" onclick="doDispense()">Dispense Now</button>
  </div>
  <!-- motor config -->
  <div style="margin-top:14px;padding-top:14px;border-top:1px solid var(--border)">
    <div class="section-title" style="margin-bottom:10px">Motor Config</div>
    <div class="field" style="margin:0"><label>Speed (50-255)</label><input type="number" id="bp-speed" min="50" max="255"></div>
    <button class="btn btn-ghost btn-sm" style="width:100%;margin-top:8px;" onclick="saveBoxConfig()">Apply Config</button>
  </div>
  <div class="panel-footer">
    <button class="btn btn-ghost btn-sm" onclick="closePanel()">Close</button>
  </div>
</div>

<script>
// ═══════════════════════════════════════════
//  STATE
// ═══════════════════════════════════════════
const MAX_PATIENTS = 5;
const BOX_COLORS   = {1:'#00c6ff',2:'#ff4d6d'};

let patients   = [];   // [{id,name,age,gender,height,weight,notes,boxes:{1:name,2:name,...}}]
let schedules  = [];   // [{id,container,pillCount,times:[],patientId}]
let settings   = {};
let logs       = [];   // [{id,ts,patientId,boxNum,pillName,count}]
let boxNames   = {1:'Box 1',2:'Box 2'}; // NEW: global box names
let editingPatientId = null;
let activePanelBox   = null; // {patientId, boxNum}
let logFilterPid     = 'all';

// ═══════════════════════════════════════════
//  BOOT
// ═══════════════════════════════════════════
window.onload = async function(){
  // Handle 3-second loader fade out
  setTimeout(() => {
    let loader = document.getElementById('startupLoader');
    if (loader) {
      loader.style.opacity = '0';
      setTimeout(() => loader.style.display = 'none', 500);
    }
  }, 3000);

  await loadAll();
  // Normalise all loaded log IDs to numbers immediately after load
  logs = logs.map(l=>({...l, patientId:Number(l.patientId), boxNum:Number(l.boxNum)}));
  logs.sort((a,b)=>new Date(b.ts)-new Date(a.ts));
  renderPatients();
  renderBoxGrid();
  renderLogFilter();
  renderLogs();
  refreshKillSwitchUI();
  startClock();
  pollStatus();
  setInterval(pollStatus, 2000);
  const savedPal = localStorage.getItem('fmPalette');
  if (savedPal !== null) applyPalette(parseInt(savedPal));
};

async function loadAll(){
  try{ patients  = await fetchJSON('/getPatients');  }catch(e){ patients=[]; }
  try{ schedules = await fetchJSON('/getSchedules'); }catch(e){ schedules=[]; }
  try{ settings  = await fetchJSON('/getSettings');  }catch(e){ settings={}; }
  try{ logs      = await fetchJSON('/getLogs');      }catch(e){ logs=[]; }
  try{ const bn  = await fetchJSON('/getBoxNames'); if(bn&&typeof bn==='object') boxNames=bn; }catch(e){}
}
async function fetchJSON(url){ return await(await fetch(url)).json(); }

function refreshKillSwitchUI(){
  const irOn = !!settings.irKillSwitch;
  const ultraOn = !!settings.ultrasonicKillSwitch;
  const ir = document.getElementById('killIrSwitch');
  const ultra = document.getElementById('killUltraSwitch');
  const irStatus = document.getElementById('killIrStatus');
  const ultraStatus = document.getElementById('killUltraStatus');
  if(ir) ir.checked = irOn;
  if(ultra) ultra.checked = ultraOn;
  if(irStatus) irStatus.textContent = irOn ? 'IR IGNORED' : 'IR ACTIVE';
  if(ultraStatus) ultraStatus.textContent = ultraOn ? 'TRAY IGNORED' : 'TRAY ACTIVE';
}

function toggleKillSwitch(kind, checked){
  if(kind === 'ir') settings.irKillSwitch = checked;
  if(kind === 'ultra') settings.ultrasonicKillSwitch = checked;
  refreshKillSwitchUI();
  fetch('/saveKillSwitches?ir=' + (settings.irKillSwitch ? '1' : '0') + '&ultra=' + (settings.ultrasonicKillSwitch ? '1' : '0'));
}

// ═══════════════════════════════════════════
//  NAV / PAGES
// ═══════════════════════════════════════════
function showPage(id, btn){
  document.querySelectorAll('.page').forEach(p=>p.classList.remove('active'));
  document.querySelectorAll('.tab').forEach(t=>t.classList.remove('active'));
  document.getElementById(id).classList.add('active');
  btn.classList.add('active');
  if(id==='p3'){ manualRefreshLogs(); }
  if(id==='p_boxcfg'){ renderBoxCfgPage(); }
  if(id==='p2'){ renderBoxGrid(); }
  if(id==='p_sys'){
    renderPaletteGrid();
    refreshKillSwitchUI();
    pollSystemPage();
    clearInterval(sysPageTimer);
    sysPageTimer = setInterval(pollSystemPage, 2000);
  } else {
    clearInterval(sysPageTimer);
    sysPageTimer = null;
  }
}

// ═══════════════════════════════════════════
//  CLOCK
// ═══════════════════════════════════════════
function startClock(){
  setInterval(()=>{
    const n=new Date();
    document.getElementById('nav-clock').textContent=
      pad(n.getHours())+':'+pad(n.getMinutes())+':'+pad(n.getSeconds());
  },1000);
}
function pad(n){ return String(n).padStart(2,'0'); }

// ═══════════════════════════════════════════
//  STATUS POLL
// ═══════════════════════════════════════════
async function pollStatus(){
  try{
    const d = await fetchJSON('/getStatus');
    document.getElementById('sys-status').textContent = d.status.toUpperCase();
    const busy = d.status.toLowerCase()!=='idle';
    document.getElementById('sysDot').className='sdot'+(busy?' busy':'');
    // IR poll
    const ir = await fetchJSON('/getIR');
    const blocked = ir.blocked;
    const irIgnored = !!ir.ignored;
    document.getElementById('irDot').className='sdot'+((blocked && !irIgnored)?' err':'');
    document.getElementById('irVal').textContent = irIgnored ? 'IGNORED' : (blocked?'BLOCKED':'CLEAR');
    document.getElementById('irVal').style.color = irIgnored ? 'var(--amber)' : (blocked?'var(--red)':'var(--green)');
    
    // Tray poll
    const tray = await fetchJSON('/getTray');
    const tv = document.getElementById('trayVal');
    if (tv) {
      if (tray.ignored) {
        tv.textContent = 'IGNORED (' + tray.state + ')';
        document.getElementById('trayDot').className='sdot';
        tv.style.color='var(--amber)';
      } else {
        tv.textContent = tray.dist + ' cm (' + tray.state + ')';
        if(tray.trayPresent) {
          document.getElementById('trayDot').className='sdot';
          tv.style.color='var(--green)';
        } else {
          document.getElementById('trayDot').className='sdot err';
          tv.style.color='var(--red)';
        }
      }
    }

    settings.irKillSwitch = !!d.irKillSwitch;
    settings.ultrasonicKillSwitch = !!d.ultrasonicKillSwitch;
    refreshKillSwitchUI();
    
    // show notification dot on LOGS tab if new dispense happened
    if(d.pillDetected && d.lastDispense){
      showLogsBadge();
    }
  }catch(e){}
}

// Show a dot on the LOGS tab when new data is available — user refreshes manually
function showLogsBadge(){
  const tab = document.querySelector('.tab[onclick*="p3"]');
  if(tab && !tab.querySelector('.new-dot')){
    const dot = document.createElement('span');
    dot.className='new-dot';
    dot.style.cssText='display:inline-block;width:6px;height:6px;border-radius:50%;background:var(--green);margin-left:4px;vertical-align:middle;';
    tab.appendChild(dot);
  }
}

// ═══════════════════════════════════════════
//  PAGE 1 — PATIENTS
// ═══════════════════════════════════════════
function renderPatients(){
  const grid = document.getElementById('patientGrid');
  let html = '';
  for(let i=0;i<MAX_PATIENTS;i++){
    const p = patients[i];
    if(p){
      // build assigned-box pills (only ticked ones)
      const assignedBoxNums = p.assignedBoxes && p.assignedBoxes.length ? p.assignedBoxes : [];
      const boxPills = assignedBoxNums.map(b=>{
        const col=BOX_COLORS[b]||'#888';
        const med=(p.boxes&&(p.boxes[b]||p.boxes[String(b)]))||boxNames[b]||('Box '+b);
        return `<span style="display:inline-block;padding:1px 6px;border-radius:20px;font-size:.55rem;font-weight:700;background:${col}22;color:${col};border:1px solid ${col}44;margin:1px 2px 1px 0;">${escHtml(med)}</span>`;
      }).join('');
      // avatar
      const avatarHtml = p.photo
        ? `<img class="pc-avatar" src="${p.photo}" alt="">`
        : `<div class="pc-avatar-placeholder">${escHtml(p.name.charAt(0).toUpperCase())}</div>`;
      html += `<div class="patient-card filled" onclick="openPatientBoxes(${p.id})">
        <div class="row" style="margin-bottom:8px;">
          ${avatarHtml}
          <div style="flex:1;min-width:0;">
            <div class="pc-name" style="overflow:hidden;text-overflow:ellipsis;white-space:nowrap;">${escHtml(p.name)}</div>
            <div class="pc-detail">${p.age?p.age+' yrs':''} ${p.gender?'· '+p.gender:''}</div>
          </div>
        </div>
        <div style="min-height:18px;">${boxPills||'<span style="font-size:.58rem;color:var(--muted);">No boxes assigned</span>'}</div>
        <div class="pc-boxes-hint" style="margin-top:5px;">Tap to manage →</div>
        <button class="pc-edit" onclick="event.stopPropagation();openEditPatient(${p.id})">✎</button>
      </div>`;
    } else {
      html += `<div class="patient-card empty" onclick="openNewPatient()">
        <div class="pc-plus">+</div>
        <div class="pc-plus-lbl">Add Patient</div>
      </div>`;
    }
  }
  grid.innerHTML = html;
}

// temp storage for files being attached during form editing
let ptPhotoData   = null;  // base64 data URL string
let ptAttachments = [];    // [{name, size, type, data}]

function buildBoxTickGrid(assignedBoxes, medNames){
  const grid = document.getElementById('boxTickGrid');
  if(!grid) return;
  grid.innerHTML = [1,2].map(b=>{
    const col = BOX_COLORS[b]||'#888';
    const label = escHtml(boxNames[b]||('Box '+b));
    const checked = assignedBoxes && assignedBoxes.includes(b);
    const medVal  = (medNames&&(medNames[b]||medNames[String(b)]))||'';
    return `<div class="box-tick${checked?' checked':''}" id="bt-${b}" onclick="toggleBoxTick(${b})" style="--col:${col}">
      <div class="box-tick-dot" style="background:${col}"></div>
      <div style="flex:1;">
        <div class="box-tick-label" style="color:${checked?col:'var(--muted)'};">${label}</div>
        <input class="med-name-input" id="bt-med-${b}" type="text"
          placeholder="Medication name…" maxlength="24"
          value="${escHtml(medVal)}"
          onclick="event.stopPropagation()" />
      </div>
      <div class="svg-check-container">
        <svg viewBox="0 0 64 64" class="svg-check">
          <path d="M 0 16 V 56 A 8 8 90 0 0 8 64 H 56 A 8 8 90 0 0 64 56 V 8 A 8 8 90 0 0 56 0 H 8 A 8 8 90 0 0 0 8 V 16 L 32 48 L 64 16 V 8 A 8 8 90 0 0 56 0 H 8 A 8 8 90 0 0 0 8 V 56 A 8 8 90 0 0 8 64 H 56 A 8 8 90 0 0 64 56 V 16" pathLength="575.0541381835938" class="path"></path>
        </svg>
      </div>
    </div>`;
  }).join('');
}

function toggleBoxTick(b){
  const el = document.getElementById('bt-'+b);
  if(!el) return;
  const col = BOX_COLORS[b]||'#888';
  el.classList.toggle('checked');
  const checked = el.classList.contains('checked');
  el.querySelector('.box-tick-label').style.color = checked ? col : 'var(--muted)';
}

function getTickedBoxes(){
  const result = {assigned:[], names:{}};
  [1,2].forEach(b=>{
    const el = document.getElementById('bt-'+b);
    if(el && el.classList.contains('checked')){
      result.assigned.push(b);
      const medEl = document.getElementById('bt-med-'+b);
      result.names[b] = medEl ? medEl.value.trim()||boxNames[b]||('Box '+b) : (boxNames[b]||('Box '+b));
    }
  });
  return result;
}

function handlePhotoUpload(inp){
  if(!inp.files||!inp.files[0]) return;
  const file = inp.files[0];
  const reader = new FileReader();
  reader.onload = e=>{
    ptPhotoData = e.target.result;
    const preview = document.getElementById('pt-photo-preview');
    preview.src = ptPhotoData;
    document.getElementById('photoCircle').classList.add('has-photo');
    document.getElementById('pt-photo-name').textContent = file.name;
  };
  reader.readAsDataURL(file);
}

function updatePhotoName(){
  const name = document.getElementById('pt-name').value.trim();
  const nameEl = document.getElementById('pt-photo-name');
  if(nameEl && !ptPhotoData) nameEl.textContent = name ? name : 'No photo';
}

function handleFileAttach(inp){
  if(!inp.files) return;
  Array.from(inp.files).forEach(f=>readAndAddFile(f));
  inp.value='';
}

function handleFileDrop(e){
  e.preventDefault();
  document.getElementById('fileDropZone').classList.remove('drag-over');
  Array.from(e.dataTransfer.files).forEach(f=>{
    if(f.type.startsWith('image/')||f.type==='application/pdf') readAndAddFile(f);
  });
}

function readAndAddFile(f){
  if(f.size>2*1024*1024){ alert(f.name+' is too large (max 2 MB).'); return; }
  const reader = new FileReader();
  reader.onload = e=>{
    ptAttachments.push({name:f.name, size:f.size, type:f.type, data:e.target.result});
    renderAttachList();
  };
  reader.readAsDataURL(f);
}

function renderAttachList(){
  const el = document.getElementById('ptFileList');
  if(!el) return;
  el.innerHTML = ptAttachments.map((f,i)=>{
    const icon = f.type==='application/pdf' ? '📄' : '🖼';
    const kb   = (f.size/1024).toFixed(0)+'KB';
    return `<div class="file-chip">
      <span class="fc-icon">${icon}</span>
      <span class="fc-name">${escHtml(f.name)}</span>
      <span class="fc-size">${kb}</span>
      <button class="fc-del" onclick="removeAttachment(${i})" title="Remove">×</button>
    </div>`;
  }).join('');
}

function removeAttachment(i){
  ptAttachments.splice(i,1);
  renderAttachList();
}

function openNewPatient(){
  editingPatientId = null;
  ptPhotoData   = null;
  ptAttachments = [];
  document.getElementById('patPanelTitle').textContent='NEW PATIENT';
  document.getElementById('pt-del-btn').style.display='none';
  clearPatientForm();
  buildBoxTickGrid([], {});
  showPanel('patientPanel');
}

function openEditPatient(id){
  const p = patients.find(x=>x.id===id);
  if(!p) return;
  editingPatientId = id;
  ptPhotoData   = p.photo || null;
  ptAttachments = p.attachments ? JSON.parse(JSON.stringify(p.attachments)) : [];
  document.getElementById('patPanelTitle').textContent='EDIT PATIENT';
  document.getElementById('pt-del-btn').style.display='block';
  document.getElementById('pt-name').value   = p.name||'';
  document.getElementById('pt-age').value    = p.age||'';
  document.getElementById('pt-gender').value = p.gender||'';
  document.getElementById('pt-height').value = p.height||'';
  document.getElementById('pt-weight').value = p.weight||'';
  document.getElementById('pt-notes').value  = p.notes||'';
  // photo preview
  const preview = document.getElementById('pt-photo-preview');
  const circle  = document.getElementById('photoCircle');
  const nameEl  = document.getElementById('pt-photo-name');
  if(ptPhotoData){
    preview.src = ptPhotoData;
    circle.classList.add('has-photo');
    nameEl.textContent = p.name;
  } else {
    preview.src=''; circle.classList.remove('has-photo');
    nameEl.textContent='No photo';
  }
  // box ticks — use saved assignedBoxes, fall back to deriving from boxes object
  const assigned = p.assignedBoxes && p.assignedBoxes.length ? p.assignedBoxes :
    [1,2].filter(b=>p.boxes&&(p.boxes[b]||p.boxes[String(b)]));
  buildBoxTickGrid(assigned, p.boxes||{});
  renderAttachList();
  showPanel('patientPanel');
}

function clearPatientForm(){
  ['pt-name','pt-age','pt-gender','pt-height','pt-weight','pt-notes'].forEach(id=>{
    const el=document.getElementById(id);
    if(el) el.value='';
  });
  // reset photo
  const preview=document.getElementById('pt-photo-preview');
  const circle =document.getElementById('photoCircle');
  const nameEl =document.getElementById('pt-photo-name');
  if(preview){ preview.src=''; }
  if(circle)  circle.classList.remove('has-photo');
  if(nameEl)  nameEl.textContent='No photo';
  // reset attachments
  ptAttachments=[];
  renderAttachList();
}

async function savePatient(){
  const name = document.getElementById('pt-name').value.trim();
  if(!name){ alert('Name is required.'); return; }
  const {assigned, names} = getTickedBoxes();
  // build full boxes object (only ticked boxes get a name)
  const boxes={};
  assigned.forEach(b=>{ boxes[b]=names[b]||boxNames[b]||('Box '+b); });
  const p = {
    id: editingPatientId || Date.now(),
    name,
    age:    document.getElementById('pt-age').value    || '',
    gender: document.getElementById('pt-gender').value || '',
    height: document.getElementById('pt-height').value || '',
    weight: document.getElementById('pt-weight').value || '',
    notes:  document.getElementById('pt-notes').value  || '',
    assignedBoxes: assigned,
    boxes,
    photo:       ptPhotoData || '',
    attachments: ptAttachments,
  };
  if(editingPatientId){
    const idx = patients.findIndex(x=>x.id===editingPatientId);
    if(idx>=0) patients[idx]=p; else patients.push(p);
  } else {
    if(patients.length>=MAX_PATIENTS){ alert('Max '+MAX_PATIENTS+' patients reached.'); return; }
    patients.push(p);
  }
  await fetch('/savePatients',{method:'POST',body:JSON.stringify(patients)});
  closePanel();
  renderPatients();
  renderLogFilter();
  renderLogs();
}

async function deletePatient(){
  if(!editingPatientId) return;
  if(!confirm('Delete this patient? Their schedules and logs will remain.')) return;
  patients = patients.filter(p=>p.id!==editingPatientId);
  // Reset filter if we deleted the currently-filtered patient
  if(String(logFilterPid)===String(editingPatientId)) logFilterPid='all';
  await fetch('/savePatients',{method:'POST',body:JSON.stringify(patients)});
  closePanel();
  renderPatients();
  renderLogFilter();
  renderLogs();
}

// open box grid for a patient
function openPatientBoxes(patientId){
  const p = patients.find(x=>x.id===patientId);
  if(!p) return;
  // inject a mini-page showing their 4 boxes
  const page = document.getElementById('p1');
  // store context then show box chooser
  page.dataset.patientId = patientId;
  renderPatientBoxView(p);
}

function renderPatientBoxView(p){
  const grid = document.getElementById('patientGrid');
  // Only show boxes the patient was assigned (ticked); fall back to all if legacy data
  const assignedNums = (p.assignedBoxes && p.assignedBoxes.length)
    ? p.assignedBoxes
    : [1,2].filter(b=>p.boxes&&(p.boxes[b]||p.boxes[String(b)]));

  // Avatar for header
  const avatarHtml = p.photo
    ? `<img class="pc-avatar" src="${p.photo}" alt="" style="width:30px;height:30px;">`
    : `<div class="pc-avatar-placeholder" style="width:30px;height:30px;font-size:.62rem;">${escHtml(p.name.charAt(0).toUpperCase())}</div>`;

  let html = `
    <div style="grid-column:1/-1;display:flex;align-items:center;gap:10px;margin-bottom:4px;">
      <button class="btn btn-ghost btn-sm" onclick="exitPatientView()" style="padding:6px 10px;">← Back</button>
      ${avatarHtml}
      <span style="font-family:var(--fd);font-size:.8rem;font-weight:700;letter-spacing:.1em;">${escHtml(p.name)}</span>
    </div>`;

  if(!assignedNums.length){
    html += `<div style="grid-column:1/-1;text-align:center;padding:30px 20px;color:var(--muted);font-size:.8rem;">
      No boxes assigned.<br><button class="btn btn-ghost btn-sm" style="margin-top:10px;" onclick="exitPatientView();setTimeout(()=>openEditPatient(${p.id}),100)">Edit Patient</button>
    </div>`;
  } else {
    assignedNums.forEach(b=>{
      const bname = (p.boxes&&(p.boxes[b]||p.boxes[String(b)])) || boxNames[b] || ('Box '+b);
      const col   = BOX_COLORS[b];
      const bsched = schedules.filter(s=>s.patientId===p.id&&s.container===b);
      html += `<div class="patient-card filled" style="--acc:${col};border-left:3px solid ${col};border-top:none;" onclick="openBoxPanel(${p.id},${b})">
        <div style="font-family:var(--fd);font-size:.72rem;font-weight:700;letter-spacing:.1em;color:${col};margin-bottom:4px;">${escHtml(bname)}</div>
        <div style="font-size:.62rem;color:var(--muted);">${bsched.length} schedule${bsched.length!==1?'s':''}</div>
        <div class="pc-boxes-hint">Tap to configure →</div>
      </div>`;
    });
  }
  grid.innerHTML = html;
}

function exitPatientView(){
  document.getElementById('p1').dataset.patientId='';
  renderPatients();
}

// ═══════════════════════════════════════════
//  BOX CONFIG PANEL (patient context)
// ═══════════════════════════════════════════
function openBoxPanel(patientId, boxNum){
  const p = patients.find(x=>x.id===patientId)||{boxes:{}};
  const bname = (p.boxes&&(p.boxes[boxNum]||p.boxes[String(boxNum)]))||boxNames[boxNum]||('Box '+boxNum);
  activePanelBox = {patientId, boxNum};
  document.getElementById('boxPanelTitle').textContent = escHtml(bname).toUpperCase();
  renderBPSchedList(patientId, boxNum);
  // load config
  if(settings[boxNum]){
    document.getElementById('bp-speed').value = settings[boxNum].motorSpeed||150;
  }
  showPanel('boxPanel');
}

function renderBPSchedList(patientId, boxNum){
  const DAY_LABELS=['','Mon','Tue','Wed','Thu','Fri','Sat','Sun'];
  const items = schedules.filter(s=>s.patientId===patientId&&s.container===boxNum);
  const el = document.getElementById('bpSchedList');
  el.innerHTML = items.length ? items.map(s=>{
    let repeatLabel='Daily';
    if(s.repeat==='weekly'&&s.days&&s.days.length) repeatLabel=s.days.map(d=>DAY_LABELS[d]||d).join(', ');
    else if(s.repeat==='date'&&s.date) repeatLabel=s.date;
    return `
    <div class="sched-row">
      <span class="sr-time">${s.times[0]}</span>
      <span class="sr-pill">${s.pillCount} pill${s.pillCount>1?'s':''}</span>
      <span style="font-size:.6rem;color:var(--muted);flex:1;text-align:right;">${escHtml(repeatLabel)}</span>
      <button class="sr-del" onclick="delSchedule(${s.id})">×</button>
    </div>`;
  }).join('')
    : '<div style="font-size:.7rem;color:var(--muted);padding:6px 0;">No schedules yet.</div>';
}

async function addSchedule(){
  if(!activePanelBox) return;
  const t = document.getElementById('bp-time').value;
  const q = parseInt(document.getElementById('bp-pills').value)||1;
  // NEW: collect repeat mode extras (does not affect existing daily logic)
  const repeatMode = document.getElementById('bp-repeat') ? document.getElementById('bp-repeat').value : 'daily';
  let repeatDays=[]; let repeatDate='';
  if(repeatMode==='weekly'){
    document.querySelectorAll('#bp-week-picker .day-chip.sel').forEach(c=>repeatDays.push(Number(c.dataset.day)));
    if(!repeatDays.length){ alert('Please select at least one day of the week.'); return; }
  } else if(repeatMode==='date'){
    repeatDate=document.getElementById('bp-date').value;
    if(!repeatDate){ alert('Please select a date.'); return; }
  }
  schedules.push({id:Date.now(),container:activePanelBox.boxNum,pillCount:q,times:[t],patientId:activePanelBox.patientId,repeat:repeatMode,days:repeatDays,date:repeatDate});
  await fetch('/saveSchedules',{method:'POST',body:JSON.stringify(schedules)});
  renderBPSchedList(activePanelBox.patientId, activePanelBox.boxNum);
  const p=patients.find(x=>x.id===activePanelBox.patientId);
  if(p) renderPatientBoxView(p);
}

async function delSchedule(id){
  schedules = schedules.filter(s=>s.id!==id);
  await fetch('/saveSchedules',{method:'POST',body:JSON.stringify(schedules)});
  if(activePanelBox) renderBPSchedList(activePanelBox.patientId, activePanelBox.boxNum);
}

async function saveBoxConfig(){
  if(!activePanelBox) return;
  const b = activePanelBox.boxNum;
  const s = document.getElementById('bp-speed').value;
  await fetch('/saveConfig?c='+b+'&s='+s);
  if(!settings[b]) settings[b]={};
  settings[b].motorSpeed=+s;
}

function doDispense(){
  if(!activePanelBox) return;
  const b=activePanelBox.boxNum;
  fetch('/testMotor?c='+b+'&pid='+(activePanelBox.patientId||0));
}
function doSemi(){
  if(!activePanelBox) return;
  fetch('/semiMotor?c='+activePanelBox.boxNum);
}

async function testAllMotors(btn) {
  if (btn.disabled) return;
  const oldText = btn.textContent;
  btn.disabled = true;
  btn.textContent = "TESTING MOTORS (2s)...";
  btn.style.opacity = "0.7";
  try {
    await fetch('/testAllMotors');
  } catch(e) {}
  btn.textContent = "DONE!";
  setTimeout(() => {
    btn.textContent = oldText;
    btn.disabled = false;
    btn.style.opacity = "1";
  }, 1000);
}

// ═══════════════════════════════════════════
//  PAGE 2 — BOX TESTING
// ═══════════════════════════════════════════
function renderBoxGrid(){
  const g = document.getElementById('boxGrid');
  g.innerHTML = [1,2].map(b=>{
    const col=BOX_COLORS[b];
    const bLabel=boxNames[b]||('Box '+b);
    return `<div class="box-card" style="--acc:${col}">
      <div class="box-header">
        <span class="box-name">${escHtml(bLabel)}</span>
        <button class="btn btn-ghost btn-sm btn-icon" onclick="openBoxCfgDirect(${b})" title="Config">⚙</button>
      </div>
      <div class="box-btns">
        <button class="bx-btn bx-semi" onclick="fetch('/motorTest?c=${b}&dir=CL')">CL ↺</button>
        <button class="bx-btn bx-semi" onclick="fetch('/motorTest?c=${b}&dir=AL')">AL ↻</button>
        <button class="bx-btn bx-semi" onclick="fetch('/semiMotor?c=${b}')">SEMI</button>
        <button class="bx-btn bx-disp" style="--acc:${col}" onclick="fetch('/testMotor?c=${b}&pid=0')">DISPENSE</button>
      </div>
    </div>`;
  }).join('');
}

function roverMotor(side, dir) {
  fetch('/roverMotor?m=' + side + '&dir=' + dir);
}


function openBoxCfgDirect(b){
  const bLabel=boxNames[b]||('Box '+b);
  activePanelBox={patientId:0, boxNum:b};
  document.getElementById('boxPanelTitle').textContent=escHtml(bLabel).toUpperCase()+' CONFIG';
  document.getElementById('bpSchedList').innerHTML='<div style="font-size:.7rem;color:var(--muted);">Select a patient to manage schedules.</div>';
  if(settings[b]){
    document.getElementById('bp-speed').value=settings[b].motorSpeed||150;
  }
  showPanel('boxPanel');
}

// ═══════════════════════════════════════════
//  PAGE 3 — LOGS
// ═══════════════════════════════════════════
function renderLogFilter(){
  const el=document.getElementById('logFilter');
  const activePid = logFilterPid==='all' ? 'all' : Number(logFilterPid);
  let html=`<button class="lf-btn ${activePid==='all'?'active':''}" onclick="setLogFilter('all')">All</button>`;
  patients.forEach(p=>{
    const pid=Number(p.id);
    const isActive = activePid!=='all' && activePid===pid;
    html+=`<button class="lf-btn ${isActive?'active':''}" onclick="setLogFilter(${pid})">${escHtml(p.name)}</button>`;
  });
  el.innerHTML=html;
}

function setLogFilter(pid){
  logFilterPid = pid==='all' ? 'all' : Number(pid);
  renderLogFilter();
  renderLogs();
}

function renderLogs(){
  const el=document.getElementById('logBody');
  // Normalise IDs to numbers for bulletproof comparison
  const pidNum = logFilterPid==='all' ? 'all' : Number(logFilterPid);
  const filtered = pidNum==='all'
    ? logs
    : logs.filter(l=>Number(l.patientId)===pidNum);

  if(!filtered.length){
    el.innerHTML=`<div class="empty-state">
      <svg viewBox="0 0 24 24"><path d="M14 2H6a2 2 0 0 0-2 2v16"/><polyline points="14 2 14 8 20 8"/></svg>
      No dispense records yet.<br>Tap Refresh to load latest records.
    </div>`;
    return;
  }
  // Group entries with same ts+patientId+boxNum into one row
  const grouped=[];
  const seen={};
  filtered.forEach(l=>{
    const key=l.ts+'|'+Number(l.patientId)+'|'+Number(l.boxNum);
    if(seen[key]!==undefined){
      grouped[seen[key]].count+=l.count;
    } else {
      seen[key]=grouped.length;
      grouped.push(Object.assign({},l));
    }
  });
  el.innerHTML=`<table class="log-table">
    <thead><tr>
      <th style="width:30px;"><input type="checkbox" id="selectAllLogs" onclick="toggleAllLogs(this.checked)" style="transform:scale(1.2);cursor:pointer"></th>
      <th>Time</th><th>Patient</th><th>Box / Pill</th><th style="text-align:right">Pills</th><th></th>
    </tr></thead>
    <tbody>
    ${grouped.map(l=>{
      // Always look up by Number so "1" === 1 always resolves
      const pid=Number(l.patientId);
      const bnum=Number(l.boxNum);
      const p=patients.find(x=>Number(x.id)===pid);
      const pname=p?escHtml(p.name):'<span style="color:var(--muted)">Unknown</span>';
      const boxKey=String(bnum);
      const bname=(p&&p.boxes&&(p.boxes[bnum]||p.boxes[boxKey]))?
        (p.boxes[bnum]||p.boxes[boxKey]) :
        (boxNames[bnum]||boxNames[boxKey]||('Box '+bnum));
      const col=BOX_COLORS[bnum]||'#888';
      return `<tr>
        <td><input type="checkbox" class="log-chk" data-ts="${l.ts}" data-pid="${l.patientId}" data-box="${l.boxNum}" style="transform:scale(1.2);cursor:pointer"></td>
        <td class="lt-time">${fmtTs(l.ts)}</td>
        <td style="font-size:.72rem">${pname}</td>
        <td><span class="lt-box" style="background:${col}22;color:${col};border:1px solid ${col}44">${escHtml(bname)}</span></td>
        <td style="text-align:right;font-weight:700;font-size:.8rem">${l.count}</td>
        <td><button class="sr-del" onclick="deleteLogEntry('${l.ts}', ${l.patientId}, ${l.boxNum})" title="Delete">&#x00D7;</button></td>
      </tr>`;
    }).join('')}
    </tbody>
  </table>`;
}

function fmtTs(ts){
  if(!ts) return '—';
  const d=new Date(ts);
  if(isNaN(d)) return ts;
  return d.toLocaleDateString()+' '+d.toLocaleTimeString([],{hour:'2-digit',minute:'2-digit'});
}

// ═══════════════════════════════════════════
//  PDF DOWNLOAD
// ═══════════════════════════════════════════
function downloadPDF(){
  let filtered = logFilterPid==='all' ? logs : logs.filter(l=>String(l.patientId)===String(logFilterPid));
  
  const chks = document.querySelectorAll('.log-chk:checked');
  if (chks.length > 0) {
    const selected = Array.from(chks).map(c => ({ ts: c.dataset.ts, pid: Number(c.dataset.pid), box: Number(c.dataset.box) }));
    filtered = filtered.filter(l => selected.some(d => d.ts === l.ts && d.pid === Number(l.patientId) && d.box === Number(l.boxNum)));
  }

  const patient  = logFilterPid!=='all' ? patients.find(p=>String(p.id)===String(logFilterPid)) : null;
  const now = new Date().toLocaleString();

  // Always re-fetch patient from live array to ensure name is current
  const patientLive = logFilterPid!=='all' ? patients.find(p=>String(p.id)===String(logFilterPid)) : null;
  let patientBlock = '';
  if(patientLive){
    patientBlock=`<div class="print-patient">
      <strong>${escHtml(patientLive.name)}</strong>
      Age: ${patientLive.age||'—'} &nbsp;|&nbsp; Gender: ${patientLive.gender||'—'} &nbsp;|&nbsp;
      Height: ${patientLive.height?patientLive.height+'cm':'—'} &nbsp;|&nbsp;
      Weight: ${patientLive.weight?patientLive.weight+'kg':'—'}
      ${patientLive.notes?'<br>Notes: '+escHtml(patientLive.notes):''}
    </div>`;
  }

  // Group multi-pill same-time entries before printing
  const grouped=[];
  const seen={};
  filtered.forEach(l=>{
    const key=l.ts+'|'+l.patientId+'|'+l.boxNum;
    if(seen[key]!==undefined){ grouped[seen[key]].count+=l.count; }
    else { seen[key]=grouped.length; grouped.push(Object.assign({},l)); }
  });

  const rows = grouped.map(l=>{
    // Always resolve names live from current patients array
    const p=patients.find(x=>String(x.id)===String(l.patientId));
    const pname=p?p.name:'Unknown';
    const boxKey=String(l.boxNum);
    const bname=(p&&p.boxes&&(p.boxes[boxKey]||p.boxes[Number(boxKey)]))?
      (p.boxes[boxKey]||p.boxes[Number(boxKey)]) :
      (boxNames[l.boxNum]||boxNames[boxKey]||('Box '+l.boxNum));
    return `<tr>
      <td>${fmtTs(l.ts)}</td>
      <td>${escHtml(pname)}</td>
      <td>${escHtml(bname)}</td>
      <td>${l.count}</td>
    </tr>`;
  }).join('');

  document.getElementById('print-area').innerHTML=`
    <div class="print-header">
      <div class="print-title">FELLOWMED PRO — DISPENSE REPORT</div>
      <div class="print-sub">Generated: ${now} &nbsp;|&nbsp; Total records: ${grouped.length}</div>
    </div>
    ${patientBlock}
    <table class="print-table">
      <thead><tr><th>Date &amp; Time</th><th>Patient</th><th>Medication / Box</th><th>Pills</th></tr></thead>
      <tbody>${rows||'<tr><td colspan="4">No records.</td></tr>'}</tbody>
    </table>
    <div class="print-footer">FellowMed Pro Automatic Pill Dispenser &nbsp;|&nbsp; Report printed ${now}</div>
  `;
  window.print();
  setTimeout(() => { document.getElementById('print-area').innerHTML = ''; }, 300);
}

function downloadExcel() {
  let filtered = logFilterPid==='all' ? logs : logs.filter(l=>String(l.patientId)===String(logFilterPid));

  const chks = document.querySelectorAll('.log-chk:checked');
  if (chks.length > 0) {
    const selected = Array.from(chks).map(c => ({ ts: c.dataset.ts, pid: Number(c.dataset.pid), box: Number(c.dataset.box) }));
    filtered = filtered.filter(l => selected.some(d => d.ts === l.ts && d.pid === Number(l.patientId) && d.box === Number(l.boxNum)));
  }

  const grouped=[];
  const seen={};
  filtered.forEach(l=>{
    const key=l.ts+'|'+l.patientId+'|'+l.boxNum;
    if(seen[key]!==undefined){ grouped[seen[key]].count+=l.count; }
    else { seen[key]=grouped.length; grouped.push(Object.assign({},l)); }
  });

  let csv = "Date & Time,Patient Name,Medication / Box,Pills Dispensed\n";
  grouped.forEach(l=>{
    const p=patients.find(x=>String(x.id)===String(l.patientId));
    const pname=p?p.name:'Unknown';
    const boxKey=String(l.boxNum);
    const bname=(p&&p.boxes&&(p.boxes[boxKey]||p.boxes[Number(boxKey)]))?
      (p.boxes[boxKey]||p.boxes[Number(boxKey)]) :
      (boxNames[l.boxNum]||boxNames[boxKey]||('Box '+l.boxNum));
    
    const esc = s => '"' + String(s).replace(/"/g, '""') + '"';
    csv += `${esc(fmtTs(l.ts))},${esc(pname)},${esc(bname)},${l.count}\n`;
  });

  const blob = new Blob([csv], { type: 'text/csv;charset=utf-8;' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = `FellowMed_Report_${new Date().getTime()}.csv`;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
}

// ═══════════════════════════════════════════
//  PANEL HELPERS
// ═══════════════════════════════════════════
function showPanel(id){
  document.getElementById('overlay').style.display='block';
  const p=document.getElementById(id);
  p.style.display='block';
  requestAnimationFrame(()=>p.classList.add('open'));
}
function closePanel(){
  document.querySelectorAll('.panel').forEach(p=>p.classList.remove('open'));
  setTimeout(()=>{
    document.getElementById('overlay').style.display='none';
    document.querySelectorAll('.panel').forEach(p=>p.style.display='none');
  },280);
}

// ═══════════════════════════════════════════
//  UTILS
// ═══════════════════════════════════════════
function escHtml(s){
  if(!s) return '';
  return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;');
}

// ═══════════════════════════════════════════
//  NEW: REPEAT UI TOGGLE
// ═══════════════════════════════════════════
function toggleRepeatUI(){
  const mode=document.getElementById('bp-repeat').value;
  document.getElementById('bp-week-picker').style.display=mode==='weekly'?'block':'none';
  document.getElementById('bp-date-picker').style.display=mode==='date'?'block':'none';
}

// ═══════════════════════════════════════════
//  MANUAL REFRESH — reloads patients + logs fresh from server
// ═══════════════════════════════════════════
async function manualRefreshLogs(){
  const btn = document.getElementById('refreshLogsBtn');
  if(btn){ btn.disabled=true; btn.style.opacity='.5'; }
  try{
    // Always reload BOTH so patientId → name resolution is guaranteed fresh
    try{ patients = await fetchJSON('/getPatients'); }catch(e){}
    try{ logs     = await fetchJSON('/getLogs');     }catch(e){ logs=[]; }
    // Normalise patientId to number in every log entry so === comparisons work
    logs = logs.map(l=>({...l, patientId: Number(l.patientId), boxNum: Number(l.boxNum)}));
    // Sort newest first
    logs.sort((a,b)=>new Date(b.ts)-new Date(a.ts));
  }finally{
    if(btn){ btn.disabled=false; btn.style.opacity='1'; }
  }
  // Clear badge from tab
  document.querySelectorAll('.new-dot').forEach(d=>d.remove());
  renderLogFilter();
  renderLogs();
}

// ═══════════════════════════════════════════
//  NEW: LOG DELETE & CLEAR
// ═══════════════════════════════════════════
async function deleteLogEntry(lts, lpid, lbox){
  if(!confirm('Delete this dispense record?')) return;
  logs = logs.filter(l => !(l.ts === String(lts) && Number(l.patientId) === Number(lpid) && Number(l.boxNum) === Number(lbox)));
  await fetch('/saveLogs',{method:'POST',body:JSON.stringify(logs)});
  renderLogs();
}
async function clearAllHistory(){
  if(!confirm('Clear ALL dispense history? This cannot be undone.')) return;
  logs=[];
  await fetch('/saveLogs',{method:'POST',body:JSON.stringify(logs)});
  renderLogs();
}
async function clearSelectedHistory(){
  const chks = document.querySelectorAll('.log-chk:checked');
  if(chks.length === 0){
    alert('Please tick the checkboxes next to the entries you want to delete.');
    return;
  }
  if(!confirm(`Delete ${chks.length} selected sequence(s)?`)) return;
  
  const toDelete = Array.from(chks).map(c => ({
    ts: c.dataset.ts,
    pid: Number(c.dataset.pid),
    box: Number(c.dataset.box)
  }));
  
  logs = logs.filter(l => {
    // Return true to KEEP the log, false to DELETE it.
    const lpid = Number(l.patientId);
    const lbox = Number(l.boxNum);
    const shouldDelete = toDelete.some(d => d.ts === l.ts && d.pid === lpid && d.box === lbox);
    return !shouldDelete;
  });
  
  await fetch('/saveLogs',{method:'POST',body:JSON.stringify(logs)});
  renderLogs();
}

function toggleAllLogs(checked) {
  document.querySelectorAll('.log-chk').forEach(c => c.checked = checked);
}

async function stopSystem() {
  if (confirm('EMERGENCY STOP! Stop all motors and reset immediately?')) {
    await fetch('/stopSystem');
    toggleMenu();
  }
}

// ═══════════════════════════════════════════
//  NEW: GLOBAL BOX CONFIG PAGE
// ═══════════════════════════════════════════
function renderBoxCfgPage(){
  const el=document.getElementById('boxCfgFields');
  el.innerHTML=[1,2].map(b=>{
    const col=BOX_COLORS[b];
    return `<div style="display:flex;align-items:center;gap:10px;margin-bottom:10px;">
      <div style="width:10px;height:10px;border-radius:50%;background:${col};flex-shrink:0;"></div>
      <span style="font-family:var(--fd);font-size:.65rem;color:var(--muted);width:48px;flex-shrink:0;">BOX ${b}</span>
      <input type="text" id="gbn-${b}" value="${escHtml(boxNames[b]||('Box '+b))}" maxlength="24"
        style="flex:1;padding:9px 12px;background:rgba(255,255,255,.04);border:1px solid var(--border);border-radius:10px;color:var(--text);font-family:var(--fb);font-size:.85rem;outline:none;">
    </div>`;
  }).join('');

  // Add toggle slider
  const modeVal = settings.dispenserOnlyMode ? 'checked' : '';
  el.innerHTML += `<div style="margin-top:20px;padding-top:20px;border-top:1px solid var(--border);display:flex;justify-content:space-between;align-items:center;">
    <div>
      <div style="font-family:var(--fb);font-size:.85rem;margin-bottom:4px;">Dispenser Only Mode</div>
      <div style="font-size:.65rem;color:var(--muted);width:90%;">Disable rover handshakes. System will act as a static pill dispenser.</div>
    </div>
    <label class="switch-button" for="rovTgl">
      <div class="switch-outer">
        <input id="rovTgl" type="checkbox" onchange="toggleRoverMode(this.checked)" ${modeVal}>
        <div class="button">
          <span class="button-toggle"></span>
          <span class="button-indicator"></span>
        </div>
      </div>
    </label>
  </div>`;
}

function toggleRoverMode(isDispOnly){
  fetch('/saveRoverMode?st='+(isDispOnly?'1':'0'));
  settings.dispenserOnlyMode = isDispOnly;
}

async function saveBoxNames(){
  for(let b=1;b<=2;b++){
    const v=document.getElementById('gbn-'+b);
    if(v) boxNames[b]=v.value.trim()||('Box '+b);
  }
  await fetch('/saveBoxNames',{method:'POST',body:JSON.stringify(boxNames)});
  renderBoxGrid();
  alert('Box names saved!');
}

const RANDOM_PATIENTS = [
  ["Arjun V. Nair",45,172,68,"Male"],["Mateo Santiago",62,165,82,"Male"],["Fatima",29,158,54,"Female"],["Chloe Marie Lefebvre",74,181,91,"Female"],
  ["J. Thompson",51,170,70,"Other"],["Wei Chen",33,177,63,"Male"],["Alessandro Rossi",68,163,88,"Female"],["Valentina Sofia Silva",41,188,59,"Female"],
  ["Olumide",55,155,74,"Male"],["Mikhail Volkov",82,174,95,"Male"],["Sarah Rose Williams",37,180,67,"Female"],["Tanaka",60,169,72,"Male"],
  ["Fernanda Maria de Souza",49,176,80,"Female"],["Lukas",21,160,51,"Male"],["K. Nowak",77,185,86,"Female"],["Priya Lakshmi Devi",39,152,60,"Female"],
  ["Omar Al-Farsi",53,173,78,"Male"],["Freja Sigrid Nielsen",65,167,84,"Female"],["G. Moretti",28,179,55,"Male"],["Nguyen Van Hai",71,161,89,"Male"],
  ["Liam Miller",44,184,73,"Male"],["Elena G. Papadopoulos",58,157,65,"Female"],["Chinua Achebe",80,175,92,"Other"],["Sakura",35,168,58,"Female"],
  ["B. Andersson",64,182,76,"Male"],["Maria Clara Santos",47,154,61,"Female"],["Mustafa",19,171,52,"Male"],["Olena Ihorivna Shevchenko",73,166,83,"Female"],
  ["Arjun",31,186,64,"Male"],["Jack T. Walker",56,159,77,"Male"],["Amadou B. Diallo",69,178,90,"Female"],["Yumi M. Takahashi",42,164,57,"Female"],
  ["Hans Schmidt",85,183,85,"Male"],["L. Zhang",36,156,62,"Male"],["Noor Al-Zahra",61,172,71,"Female"],["Finn O'Connor",50,165,66,"Female"],
  ["Thabo",24,187,53,"Male"],["Isabella C. Wright",76,153,87,"Female"],["Kim Ji-woo",40,174,69,"Female"],["Victor Hugo Sanchez",67,161,75,"Male"],
  ["P. Ramesh",54,180,81,"Male"],["Aisha",88,158,98,"Female"],["Lars J. Olsen",32,176,56,"Male"],["Malaya",59,169,79,"Female"],
  ["Kwame A. Mensah",70,182,83,"Male"],["D. Petrov",43,155,64,"Male"],["Beatrice",22,173,50,"Female"],["Hiro K. Nakamura",75,167,92,"Female"],
  ["Tendai James Matola",38,179,61,"Male"],["R. Te Wiata",63,160,74,"Male"],["Sven Magnusson",52,185,67,"Female"],["Layla M. Haddad",81,152,88,"Male"],
  ["Santiago",34,177,59,"Male"],["Emily S. Clarke",66,163,85,"Female"],["Aung San Myo",46,188,60,"Male"],["Zanele M. Mbeki",25,157,52,"Female"],
  ["G. Silva",78,175,93,"Female"],["Olumide A. Balogun",41,168,71,"Male"],["Katya",57,181,77,"Female"],["Rajesh",72,154,84,"Male"],
  ["Maria Jose Ferreira",30,170,55,"Male"],["T. Tanaka",84,166,96,"Female"],["Benjamin David Harrison",45,184,68,"Male"],["Ibrahim R. Qureshi",60,159,73,"Female"],
  ["Seraphina",51,178,80,"Female"],["K. Sato",20,164,49,"Male"],["Ahmed",74,183,91,"Male"],["Jean-Pierre Dupont",39,156,62,"Female"],
  ["S. Somchai",68,172,86,"Male"],["Putu",47,165,70,"Female"],["Tatiana",55,187,76,"Female"],["Xavier",83,153,94,"Male"],
  ["Luca F. Bianchi",37,174,65,"Male"],["N. Nguyen",62,162,82,"Female"],["C. Evans",49,180,69,"Male"],["Oksana",26,158,54,"Female"],
  ["Manuel de Jesus Castro",79,176,90,"Female"],["S. Gupta",33,169,63,"Male"],["Hansel",58,182,78,"Female"],["Z. Malik",71,155,87,"Male"],
  ["Kenji",44,173,66,"Male"],["S. Rodriguez",86,167,97,"Female"],["Ananya",31,179,61,"Female"],["M. Al-Saeed",65,160,83,"Male"],
  ["Ivan",53,185,75,"Female"],["Sofia Maria Conti",23,152,51,"Male"],["Rahul V. Deshmukh",77,177,89,"Female"],["L. Kipchoge",42,163,64,"Male"],
  ["A. Khan",64,188,79,"Male"],["Hiroshi Sato",50,157,72,"Male"],["Dakota",87,175,95,"Female"],["Elena",35,168,60,"Female"],
  ["Khalid",61,181,81,"Male"],["Peter J. Radic",48,154,68,"Male"],["Ming-Na",27,171,53,"Female"],["Gabrielle",76,166,85,"Female"],
  ["Bodhi",40,184,70,"Male"],["Fatima bint Hassan",69,159,77,"Female"],["Arana",54,178,66,"Female"],["Teuila",89,182,88,"Male"]
];

function fillRandomPatient() {
  const r = RANDOM_PATIENTS[Math.floor(Math.random() * RANDOM_PATIENTS.length)];
  document.getElementById('pt-name').value = r[0];
  document.getElementById('pt-age').value = r[1];
  document.getElementById('pt-height').value = r[2];
  document.getElementById('pt-weight').value = r[3];
  document.getElementById('pt-gender').value = r[4];
  updatePhotoName();
}

// ═══════════════════════════════════════════
//  HAMBURGER & SIDE MENU
// ═══════════════════════════════════════════
let menuOpen = false;
function toggleMenu() {
  menuOpen = !menuOpen;
  document.getElementById('burgerBtn').classList.toggle('open', menuOpen);
  const m = document.getElementById('sideMenu');
  const o = document.getElementById('menuOverlay');
  if (menuOpen) {
    o.style.display = 'block';
    setTimeout(() => { o.style.opacity = '1'; m.classList.add('open'); }, 10);
  } else {
    o.style.opacity = '0';
    m.classList.remove('open');
    setTimeout(() => o.style.display = 'none', 300);
  }
}

// ═══════════════════════════════════════════
//  HELP PANEL (3D PILL)
// ═══════════════════════════════════════════
function openHelp() { toggleMenu(); const p=document.getElementById('helpPanel'); p.style.display='flex'; hTab('fn'); }
function closeHelp() { document.getElementById('helpPanel').style.display = 'none'; }

function hTab(name) {
  ['fn','pin','dl'].forEach(t => {
    const btn = document.getElementById('htab-'+t);
    const panel = document.getElementById('htab-'+t+'-content');
    const active = t === name;
    if(btn) { btn.style.background = active ? 'rgba(124,106,255,.15)' : 'transparent'; btn.style.borderBottom = active ? '2px solid var(--accent)' : '2px solid transparent'; btn.style.color = active ? 'var(--accent)' : 'var(--muted)'; }
    if(panel) panel.style.display = active ? 'block' : 'none';
  });
}

function downloadFirmware() {
  const a = document.createElement('a');
  a.href = '/'; // The ESP32 serves itself — user downloads by saving the page source
  a.download = 'FellowMed_PRO_V20_rover.ino';
  alert('To download the firmware: open your browser menu and use Save Page As, then rename the file to .ino');
}

function downloadRoverCode() {
  const code = `#include <SoftwareSerial.h>
// === ROVER BASE v1.0 ===
// Flash to Arduino Uno
#define ESP_RX_PIN 11
#define ESP_TX_PIN 13
SoftwareSerial espSerial(ESP_RX_PIN, ESP_TX_PIN);
#define ENA 5
#define IN1 6
#define IN2 7
#define IN3 8
#define IN4 9
#define ENB 10
#define IR_LEFT  A0
#define IR_RIGHT A1
#define TRIG_PIN 2
#define ECHO_PIN 3
#define BASE_SPEED 150
#define TURN_SPEED 180
#define MIN_DIST_CM 15
enum RoverState { IDLE, MOVING, OBSTACLE_PAUSE };
RoverState state = IDLE;
String inputBuffer = "";
void setup() {
  Serial.begin(115200); espSerial.begin(9600);
  int pins[]={ENA,IN1,IN2,IN3,IN4,ENB};
  for(int p:pins){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
  pinMode(IR_LEFT,INPUT); pinMode(IR_RIGHT,INPUT);
  pinMode(TRIG_PIN,OUTPUT); pinMode(ECHO_PIN,INPUT);
  Serial.println("ROVER BASE READY");
}
void loop() {
  while(espSerial.available()>0){char c=espSerial.read();if(c=='\\n'||c=='>'){parseHS(inputBuffer);inputBuffer="";}else if(c!='<'&&c!='\\r')inputBuffer+=c;}
  while(Serial.available()>0){char c=Serial.read();if(c=='\\n'||c=='>'){parseHS(inputBuffer);inputBuffer="";}else if(c!='<'&&c!='\\r')inputBuffer+=c;}
  if(state==MOVING){
    long d=dist();
    if(d>0&&d<MIN_DIST_CM){stopM();state=OBSTACLE_PAUSE;return;}
    bool L=digitalRead(IR_LEFT),R=digitalRead(IR_RIGHT);
    if(L&&R){stopM();state=IDLE;espSerial.println("<ARRIVED>");delay(2000);}
    else if(!L&&!R)fwd(BASE_SPEED);
    else if(L&&!R)turnL(TURN_SPEED);
    else if(!L&&R)turnR(TURN_SPEED);
  } else if(state==OBSTACLE_PAUSE){
    if(dist()==0||dist()>MIN_DIST_CM+5)state=MOVING;
    delay(100);
  }
}
void parseHS(String m){
  if(m.startsWith("MOVE:")){Serial.println("[LINK] En route: "+m.substring(5));state=MOVING;espSerial.println("<ACK>");}
  else if(m=="DONE"||m=="<DONE>"){Serial.println("[LINK] Done, returning.");fwd(BASE_SPEED);delay(600);state=MOVING;}
}
long dist(){digitalWrite(TRIG_PIN,LOW);delayMicroseconds(2);digitalWrite(TRIG_PIN,HIGH);delayMicroseconds(10);digitalWrite(TRIG_PIN,LOW);long d=pulseIn(ECHO_PIN,HIGH,30000);return d==0?0:d*0.034/2;}
void fwd(int s){digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);analogWrite(ENA,s);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW);analogWrite(ENB,s);}
void turnL(int s){digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);analogWrite(ENA,s);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW);analogWrite(ENB,s);}
void turnR(int s){digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);analogWrite(ENA,s);digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH);analogWrite(ENB,s);}
void stopM(){digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);analogWrite(ENA,0);digitalWrite(IN3,LOW);digitalWrite(IN4,LOW);analogWrite(ENB,0);}
`;
  const blob = new Blob([code], {type:'text/plain'});
  const a = document.createElement('a'); a.href = URL.createObjectURL(blob);
  a.download = 'Rover_Base.ino'; a.click(); URL.revokeObjectURL(a.href);
}


// ═══════════════════════════════════════════
//  ABOUT PANEL
// ═══════════════════════════════════════════
function openAbout() {
  toggleMenu();
  document.getElementById('aboutPanel').style.display = 'block';
  aboutTab('project');
}

function closeAbout() {
  document.getElementById('aboutPanel').style.display = 'none';
}

function aboutTab(name) {
  ['project', 'future'].forEach(key => {
    const btn = document.getElementById('aboutTab-' + key);
    const page = document.getElementById('aboutPage-' + key);
    const active = key === name;
    if (btn) btn.classList.toggle('active', active);
    if (page) page.classList.toggle('active', active);
  });
}

// Legacy stub — box selection now handled by tick grid (buildBoxTickGrid)
function populateBoxSelects(currentVals){ /* replaced by buildBoxTickGrid */ }

function toggleLightMode() {
  document.body.classList.toggle('light-theme');
  const s = document.getElementById('sys-darkToggle');
  if (s) s.checked = !document.body.classList.contains('light-theme');
}

// ═══════════════════════════════════════════
//  SYSTEM PAGE
// ═══════════════════════════════════════════
const PALETTES = [
  {name:'Deep Space Med',    accent:'#7C6AFF', bg:'#0A0B0F'},
  {name:'Clinical Cyan',     accent:'#00C6FF', bg:'#F8F9FA'},
  {name:'Vitality Mint',     accent:'#00E5A0', bg:'#13141A'},
  {name:'Serene Lavender',   accent:'#A78BFA', bg:'#1A1B23'},
  {name:'Safety Amber',      accent:'#FFCC00', bg:'#020203'},
  {name:'Midnight Teal',     accent:'#10B981', bg:'#0F172A'},
  {name:'Arctic Frost',      accent:'#00BFFF', bg:'#FFFFFF'},
  {name:'Compassion Rose',   accent:'#FF4D6D', bg:'#13141A'},
  {name:'Golden Health',     accent:'#F59E0B', bg:'#1E293B'},
  {name:'Slate Modern',      accent:'#94A3B8', bg:'#F1F5F9'},
];
let activePaletteIdx = 0;

function renderPaletteGrid() {
  const g = document.getElementById('paletteGrid');
  if (!g) return;
  g.innerHTML = PALETTES.map((p, i) => `
    <button onclick="applyPalette(${i})" title="${p.name}"
      style="aspect-ratio:1;border-radius:10px;border:2px solid ${i===activePaletteIdx?'#fff':'transparent'};
             background:${p.bg};cursor:pointer;position:relative;overflow:hidden;transition:transform .15s;"
      onmouseover="this.style.transform='scale(1.08)'" onmouseout="this.style.transform='scale(1)'">
      <div style="position:absolute;inset:0;display:flex;align-items:center;justify-content:center;">
        <div style="width:40%;height:40%;border-radius:50%;background:${p.accent};box-shadow:0 0 8px ${p.accent}88;"></div>
      </div>
    </button>`).join('');
}

function applyPalette(idx) {
  activePaletteIdx = idx;
  const p = PALETTES[idx];
  document.documentElement.style.setProperty('--accent', p.accent);
  const isLight = parseInt(p.bg.replace('#',''),16) > 0x888888;
  if (isLight && document.body.classList.contains('light-theme') === false) {
    document.body.classList.add('light-theme');
    const chk = document.querySelector('.theme-switch__checkbox');
    if (chk) chk.checked = false;
    const s = document.getElementById('sys-darkToggle');
    if (s) s.checked = false;
  } else if (!isLight && document.body.classList.contains('light-theme')) {
    document.body.classList.remove('light-theme');
    const chk = document.querySelector('.theme-switch__checkbox');
    if (chk) chk.checked = true;
    const s = document.getElementById('sys-darkToggle');
    if (s) s.checked = true;
  }
  renderPaletteGrid();
  localStorage.setItem('fmPalette', idx);
}

function syncDarkToggle(isDark) {
  if (isDark) document.body.classList.remove('light-theme');
  else        document.body.classList.add('light-theme');
  const chk = document.querySelector('.theme-switch__checkbox');
  if (chk) chk.checked = isDark;
}

async function saveTrayThreshold() {
  const v = parseFloat(document.getElementById('sys-trayIn').value);
  if (isNaN(v) || v < 1 || v > 30) { alert('Enter a value between 1 and 30 cm'); return; }
  await fetch('/saveTrayDist?v=' + v);
  alert('Tray threshold updated to ' + v + ' cm!');
}

async function pollSystemPage() {
  try {
    const ir = await fetchJSON('/getIR');
    const blocked = ir.blocked;
    const ignored = !!ir.ignored;
    const d = document.getElementById('sys-irDot');
    const v = document.getElementById('sys-irVal');
    if (d) d.className = 'sdot' + ((blocked && !ignored) ? ' err' : '');
    if (v) {
      v.textContent = ignored ? 'IGNORED' : (blocked ? 'BLOCKED' : 'CLEAR');
      v.style.color = ignored ? 'var(--amber)' : (blocked ? 'var(--red)' : 'var(--green)');
    }
  } catch(e) {}
  try {
    const t = await fetchJSON('/getTray');
    const td = document.getElementById('sys-trayDot');
    const ts = document.getElementById('sys-trayStatus');
    const dn = document.getElementById('sys-distNum');
    const df = document.getElementById('sys-distFill');
    const dl = document.getElementById('sys-distLabel');
    if (td) td.className = 'sdot' + ((t.trayPresent || t.ignored) ? '' : ' err');
    if (ts) {
      ts.textContent = t.ignored ? 'IGNORED' : (t.trayPresent ? 'PRESENT' : 'REMOVED');
      ts.style.color = t.ignored ? 'var(--amber)' : (t.trayPresent ? 'var(--green)' : 'var(--red)');
    }
    if (dn) dn.textContent = parseFloat(t.dist).toFixed(1);
    if (df) {
      const pct = Math.min(100, (t.dist / 30) * 100);
      df.style.width = pct + '%';
      df.style.background = t.ignored ? 'var(--amber)' : (t.trayPresent ? 'var(--green)' : 'var(--red)');
    }
    if (dl) dl.textContent = t.ignored ? 'Ultrasonic kill switch is active — tray input ignored.' : (t.trayPresent ? 'Tray seated — ready to dispense' : 'Tray absent — pill will not drop!');
    const input = document.getElementById('sys-trayIn');
    if (input && t.threshold) input.value = t.threshold;
  } catch(e) {}
  refreshKillSwitchUI();
}

let sysPageTimer = null;
</script>

</body>
</html>
)rawliteral";

// ============================================================
//  LCD HELPERS
// ============================================================

// Pad or truncate a string to exactly 16 chars (fills empty space so old chars
// are erased)
String lcdLine(String s) {
  s = s.substring(0, 16);
  while ((int)s.length() < 16)
    s += ' ';
  return s;
}

// ── LCD write cache (prevents I2C flooding and redundant writes) ──
String lcdCacheL1 = "";
String lcdCacheL2 = "";
unsigned long lastLCDWrite = 0;
unsigned long lastLCDReinit = 0;
const unsigned long LCD_WRITE_INTERVAL_MS = 200;    // min ms between any write
const unsigned long LCD_REINIT_INTERVAL_MS = 10000; // full reinit every 10 s

// Write to LCD only when content changed AND enough time has passed
void showLCD(const String &l1, const String &l2) {
  String p1 = lcdLine(l1);
  String p2 = lcdLine(l2);
  if (p1 == lcdCacheL1 && p2 == lcdCacheL2)
    return; // nothing changed
  unsigned long now = millis();
  if (now - lastLCDWrite < LCD_WRITE_INTERVAL_MS)
    return; // too soon
  lcdCacheL1 = p1;
  lcdCacheL2 = p2;
  lastLCDWrite = now;
  lcd.setCursor(0, 0);
  lcd.print(p1);
  lcd.setCursor(0, 1);
  lcd.print(p2);
}

// Recover from motor-noise corruption by fully reinitialising the LCD
void periodicLCDReinit() {
  if (motorRunning)
    return; // skip while motor runs
  unsigned long now = millis();
  if (now - lastLCDReinit < LCD_REINIT_INTERVAL_MS)
    return;
  lastLCDReinit = now;
  lcd.init();
  lcd.begin(16, 2);
  lcd.backlight();
  // Rewrite cached content
  lcd.setCursor(0, 0);
  lcd.print(lcdCacheL1);
  lcd.setCursor(0, 1);
  lcd.print(lcdCacheL2);
  Serial.println("[LCD] Reinitialised.");
}

// Look up patient name from LittleFS patients.json
String getPatientName(String patientId) {
  if (patientId == "-1" || patientId == "")
    return "Unknown Patient";
  File f = LittleFS.open("/patients.json", "r");
  if (!f)
    return "Unknown Patient";
  DynamicJsonDocument doc(8192);
  if (deserializeJson(doc, f) != DeserializationError::Ok) {
    f.close();
    return "Unknown Patient";
  }
  f.close();
  for (JsonObject p : doc.as<JsonArray>()) {
    if (p["id"].as<String>() == patientId) {
      return p["name"].as<String>();
    }
  }
  return "Unknown Patient";
}

// Look up custom box label from boxnames.json
String getBoxLabel(int boxNum) {
  File f = LittleFS.open("/boxnames.json", "r");
  if (!f)
    return "Box " + String(boxNum);
  DynamicJsonDocument doc(512);
  if (deserializeJson(doc, f) != DeserializationError::Ok) {
    f.close();
    return "Box " + String(boxNum);
  }
  f.close();
  String key = String(boxNum);
  if (doc.containsKey(key))
    return doc[key].as<String>();
  return "Box " + String(boxNum);
}

// ============================================================
//  STORAGE FUNCTIONS
// ============================================================
void saveSettingsToFS() {
  File f = LittleFS.open("/settings.json", "w");
  DynamicJsonDocument doc(2048);
  doc["dispenserOnlyMode"] = dispenserOnlyMode;
  doc["trayAbsentCm"] = TRAY_ABSENT_CM;
  doc["irKillSwitch"] = irKillSwitch;
  doc["ultrasonicKillSwitch"] = ultrasonicKillSwitch;
  for (int i = 0; i < NUM_MOTORS; i++) {
    JsonObject obj = doc.createNestedObject(String(i + 1));
    obj["motorSpeed"] = motorPwmValues[i];
  }
  serializeJson(doc, f);
  f.close();
  Serial.println("[FS] Settings saved.");
}

void loadSettings() {
  if (!LittleFS.exists("/settings.json"))
    return;
  File f = LittleFS.open("/settings.json", "r");
  DynamicJsonDocument doc(2048);
  if (deserializeJson(doc, f) == DeserializationError::Ok) {
    if (doc.containsKey("dispenserOnlyMode"))
      dispenserOnlyMode = doc["dispenserOnlyMode"].as<bool>();
    if (doc.containsKey("trayAbsentCm"))
      TRAY_ABSENT_CM = doc["trayAbsentCm"].as<float>();
    if (doc.containsKey("irKillSwitch"))
      irKillSwitch = doc["irKillSwitch"].as<bool>();
    if (doc.containsKey("ultrasonicKillSwitch"))
      ultrasonicKillSwitch = doc["ultrasonicKillSwitch"].as<bool>();
    for (int i = 0; i < NUM_MOTORS; i++) {
      String key = String(i + 1);
      if (doc.containsKey(key)) {
        motorPwmValues[i] = doc[key]["motorSpeed"];
      }
    }
    Serial.println("[FS] Settings loaded.");
  }
  f.close();
}

bool isIRBlockedRaw() { return digitalRead(IR_SENSOR_PIN) == LOW; }

bool isIRBlockedActive() { return !irKillSwitch && isIRBlockedRaw(); }

bool isTrayPresentFromDistance(float dist) {
  return ultrasonicKillSwitch ? true : (dist < TRAY_ABSENT_CM);
}

int getSemiPwm(int basePwm) {
  int semi = basePwm / 2;
  return semi < SEMI_MIN_PWM ? SEMI_MIN_PWM : semi;
}

void stopRoverMotorTest() {
  roverMotorRunning = false;
  roverMotorTarget = "";
  roverMotorDirection = "";
  roverMotorSpeed = 0;
  roverMotorStartMs = 0;
  analogWrite(ROV_ENA, 0);
  analogWrite(ROV_ENB, 0);
  digitalWrite(ROV_IN1, LOW);
  digitalWrite(ROV_IN2, LOW);
  digitalWrite(ROV_IN3, LOW);
  digitalWrite(ROV_IN4, LOW);
}

void startRoverMotorTest(const String &target, const String &dir, int speed) {
  auto setMotor = [&](int in1, int in2, int en, const String &d) {
    if (d == "FWD") {
      analogWrite(en, speed);
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
    } else if (d == "REV") {
      analogWrite(en, speed);
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
    } else {
      analogWrite(en, 0);
      digitalWrite(in1, LOW);
      digitalWrite(in2, LOW);
    }
  };

  stopRoverMotorTest();
  if (target == "L" || target == "BOTH")
    setMotor(ROV_IN1, ROV_IN2, ROV_ENA, dir);
  if (target == "R" || target == "BOTH")
    setMotor(ROV_IN3, ROV_IN4, ROV_ENB, dir);

  roverMotorRunning = true;
  roverMotorTarget = target;
  roverMotorDirection = dir;
  roverMotorSpeed = speed;
  roverMotorStartMs = millis();
}

void syncIgnoredTrayState() {
  if (!ultrasonicKillSwitch || trayState == TRAY_IDLE)
    return;
  trayState = TRAY_IDLE;
  systemStatus = "Complete";
  lastLCDWrite = 0;
  showLCD("Please Take Pill", getPatientName(activePatientId));
  if (!dispenserOnlyMode)
    Serial2.println("<DONE>");
}

// ============================================================
//  MOTOR FUNCTIONS
// ============================================================
void stopMotor() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    analogWrite(MOTOR_PINS[i][0], 0);
    analogWrite(MOTOR_PINS[i][1], 0);
  }
  motorRunning = false;
  manualTestActive = false;
  dispenserRunMode = DISP_IDLE;
  currentMotor = -1;
  currentMotorPwm = 0;
  dispenseCycleStartMs = 0;
  dispenseJiggleDone = false;
  Serial.println("[MOTOR] Stopped.");
  showLCD("FellowMed Pro", "System Idle");
}

// dispense log entry sent to client via /getStatus
struct LastDispense {
  bool fresh = false;
  String patientId = "-1";
  int boxNum = -1;
  int count = 0;
  String pillName = "";
  String ts = "";
};
LastDispense lastDispenseInfo;

void startMotor(int c, int pwm, MotorDir dir, DispenserRunMode mode) {
  if (c < 1 || c > 2)
    return;
  currentMotor = c - 1;
  currentMotorPwm = pwm;
  motorRunning = true;
  dispenserRunMode = mode;
  manualTestActive = (mode == DISP_MANUAL_TEST);
  currentMotorDir = dir;
  motorStartMs = millis();
  if (mode == DISP_MANUAL_TEST) {
    systemStatus =
        (dir == DIR_FWD ? "Test CL Box " : "Test AL Box ") + String(c);
  } else if (mode == DISP_MANUAL_SEMI) {
    systemStatus = "Semi Box " + String(c);
  } else if (mode == DISP_MANUAL_DISPENSE) {
    systemStatus = "Manual Dispense Box " + String(c);
  } else {
    systemStatus = "Dispensing Box " + String(c);
  }
  // Show dispensing state on LCD BEFORE motor noise begins
  lastLCDWrite = 0; // force immediate bypass of 200ms rate limit
  if (mode == DISP_MANUAL_TEST) {
    showLCD(dir == DIR_FWD ? "Test CL" : "Test AL", getBoxLabel(c));
  } else if (mode == DISP_MANUAL_SEMI) {
    showLCD("Semi Mode", getBoxLabel(c));
  } else if (mode == DISP_MANUAL_DISPENSE) {
    showLCD("Manual Dispense", getBoxLabel(c));
  } else {
    showLCD("Dispensing...", getBoxLabel(c));
  }
  delay(15); // let I2C finish sending before inductive spike hits

  if (dir == DIR_FWD) {
    analogWrite(MOTOR_PINS[currentMotor][0], pwm);
    analogWrite(MOTOR_PINS[currentMotor][1], 0);
  } else {
    analogWrite(MOTOR_PINS[currentMotor][0], 0);
    analogWrite(MOTOR_PINS[currentMotor][1], pwm);
  }
  Serial.print("[MOTOR] Start box ");
  Serial.println(c);
}

void logDispense(String patientId, int boxNum, int pillCount,
                 const String &pillName) {
  // Build timestamp from RTC
  rtc.refresh();
  char ts[25];
  sprintf(ts, "2024-%02d-%02dT%02d:%02d:%02d", rtc.month(), rtc.day(),
          rtc.hour(), rtc.minute(), rtc.second());

  lastDispenseInfo.fresh = true;
  lastDispenseInfo.patientId = patientId;
  lastDispenseInfo.boxNum = boxNum;
  lastDispenseInfo.count = pillCount;
  lastDispenseInfo.pillName = pillName;
  lastDispenseInfo.ts = String(ts);

  // Append to logs.json
  DynamicJsonDocument logDoc(16384);
  File fr = LittleFS.open("/logs.json", "r");
  if (fr) {
    deserializeJson(logDoc, fr);
    fr.close();
  }
  // Ensure root is an array (handles empty/corrupt file)
  if (!logDoc.is<JsonArray>())
    logDoc.to<JsonArray>();
  JsonArray arr = logDoc.as<JsonArray>();

  JsonObject entry = arr.createNestedObject();
  entry["id"] = (long)millis();
  entry["ts"] = String(ts);
  entry["patientId"] = patientId;
  entry["boxNum"] = boxNum;
  entry["pillName"] = pillName;
  entry["count"] = pillCount;

  File fw = LittleFS.open("/logs.json", "w");
  serializeJson(logDoc, fw);
  fw.close();
  Serial.println("[LOG] Dispense logged.");

  // ── LCD DISPLAY: patient name + pill info ──
  String patName = getPatientName(patientId);
  String boxLabel = getBoxLabel(boxNum);
  lastLCDWrite = 0; // force immediate write (motor has just stopped)
  if (!roverArrived && !dispenserOnlyMode) {
    showLCD("Pill Dispensed", "Rover En Route..");
  } else {
    showLCD("Please Take Pill", patName);
  }
}

// ============================================================
//  ULTRASONIC DISTANCE MEASUREMENT
// ============================================================
float measureDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 25000); // 25ms timeout ~4m max
  if (duration == 0)
    return 999.0;                 // no echo = open air
  return duration * 0.0343 / 2.0; // cm
}

// ============================================================
//  TRAY STATE MACHINE
// ============================================================
void checkTray() {
  if (ultrasonicKillSwitch) {
    syncIgnoredTrayState();
    return;
  }
  float dist = measureDistance();
  lastTrayDistance = dist;
  bool trayPresent = isTrayPresentFromDistance(dist);

  switch (trayState) {

  case TRAY_IDLE:
    // Nothing to watch — do nothing
    break;

  case WAITING_TRAY_REMOVAL:
    // Dispensing done, waiting for user to pick up the tray
    if (!trayPresent) {
      if (millis() - trayStateMs >= TRAY_CONFIRM_MS) {
        // Tray has been lifted — pill is being taken
        trayState = TRAY_REMOVED;
        trayStateMs = millis();
        systemStatus = "Tray Removed";
        Serial.println("[TRAY] Tray removed — pill taken by user.");
        lastLCDWrite = 0;
        showLCD(getPatientName(trayPatientId), "Pill Taken  OK");
      }
    } else {
      trayStateMs = millis(); // reset debounce while tray still present
    }
    break;

  case TRAY_REMOVED:
    // Tray is out — waiting for it to be returned
    if (trayPresent) {
      if (millis() - trayStateMs >= TRAY_CONFIRM_MS) {
        // Tray returned — dispense session fully complete
        trayState = TRAY_RETURNED;
        trayStateMs = millis();
        systemStatus = "Complete";
        Serial.println(
            "[TRAY] Tray returned — dispense session confirmed complete.");
        lastLCDWrite = 0;
        showLCD(getPatientName(trayPatientId), "Dispense Done!");
      }
    } else {
      trayStateMs = millis(); // reset debounce while tray still absent
    }
    break;

  case TRAY_RETURNED:
    // Brief confirmation hold, then go back to idle
    if (millis() - trayStateMs >= 3000) {
      trayState = TRAY_IDLE;
      systemStatus = "Idle";
      lastLCDWrite = 0;
      showLCD("FellowMed Pro", "System Idle");
      Serial.println("[TRAY] Back to idle.");

      // Tell Rover the patient is done with the pill!
      Serial2.println("<DONE>");
    }
    break;

  case TRAY_RETURN_TERMINATED:
    if (trayPresent) {
      if (millis() - trayStateMs >= TRAY_CONFIRM_MS) {
        trayState = TRAY_IDLE;
        systemStatus = "Idle";
        lastLCDWrite = 0;
        showLCD("FellowMed Pro", "System Idle");
        Serial.println("[TRAY] Tray returned after termination. Back to idle.");

        // Tell Rover the sequence was aborted/finished
        Serial2.println("<DONE>");
      }
    } else {
      trayStateMs = millis(); // reset debounce while STILL absent
      // Force LCD to stay on terminated warning
      showLCD("Terminated", "Put tray back");
    }
    break;
  }
}

void checkRoverSchedules() {
  if (dispenserOnlyMode)
    return;
  rtc.refresh();

  // Advance time by 25 seconds for the rover (+15 seconds prior to the +10s
  // dispense trigger)
  int s = rtc.second();
  int m = rtc.minute();
  int h = rtc.hour();

  s += 25;
  if (s >= 60) {
    s -= 60;
    m += 1;
    if (m >= 60) {
      m -= 60;
      h = (h + 1) % 24;
    }
  }

  char buf[6];
  sprintf(buf, "%02d:%02d", h, m);
  String roverTime = String(buf);
  if (roverTime == lastRoverCheckedMinute)
    return;
  lastRoverCheckedMinute = roverTime;

  File f = LittleFS.open("/schedules.json", "r");
  if (!f)
    return;
  DynamicJsonDocument doc(8192);
  deserializeJson(doc, f);
  f.close();

  for (JsonObject sched : doc.as<JsonArray>()) {
    if (sched["times"][0].as<String>() == roverTime) {
      String pid = sched.containsKey("patientId")
                       ? sched["patientId"].as<String>()
                       : "-1";
      String pname = getPatientName(pid);

      // Handshake to Rover Base
      roverArrived = false;
      Serial2.println("<MOVE:" + pname + ">");
      Serial.println("[ROVER] Handshake sent: <MOVE:" + pname + ">");

      // Update UI Status temporarily
      systemStatus = "Rover Moving";
      showLCD("Rover Moving to:", pname);
    }
  }
}

void checkSchedules() {
  rtc.refresh();

  // Advance time by 10 seconds to start dispense exactly 10s early
  int s = rtc.second();
  int m = rtc.minute();
  int h = rtc.hour();

  s += 10;
  if (s >= 60) {
    s -= 60;
    m += 1;
    if (m >= 60) {
      m -= 60;
      h = (h + 1) % 24;
    }
  }

  char buf[6];
  sprintf(buf, "%02d:%02d", h, m);
  String nowTime = String(buf);
  if (nowTime == lastCheckedMinute)
    return;
  lastCheckedMinute = nowTime;

  File f = LittleFS.open("/schedules.json", "r");
  if (!f)
    return;
  DynamicJsonDocument doc(8192);
  deserializeJson(doc, f);
  f.close();

  for (JsonObject s : doc.as<JsonArray>()) {
    if (s["times"][0].as<String>() == nowTime) {
      int c = s["container"];
      String pid =
          s.containsKey("patientId") ? s["patientId"].as<String>() : "-1";
      dispenseQueue.push_back({c, motorPwmValues[c - 1], s["pillCount"], pid});
      Serial.println("[SCHED] Triggered!");
    }
  }
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);

  // Begin Serial2 for Rover Communication (RX=16, TX=17)
  Serial2.begin(9600, SERIAL_8N1, 16, 17);

  delay(500);
  Serial.println("\n--- FELLOWMED PRO ---");

  // I2C at 100 kHz — required for LCD PCF8574 backpack stability on ESP32
  // Default 400 kHz causes garbled characters on most LCD I2C modules
  Wire.begin(21, 22, 100000);
  rtc.set_model(URTCLIB_MODEL_DS3231);

  // ── LCD INIT ──
  lcd.init();       // initialise PCF8574 I2C expander
  lcd.begin(16, 2); // tell the LCD it is 16 cols x 2 rows
  lcd.backlight();
  delay(100); // let LCD finish its internal reset
  lcd.clear();
  lcdCacheL1 = "";
  lcdCacheL2 = ""; // clear cache so showLCD writes immediately
  lastLCDWrite = 0;
  lastLCDReinit = millis(); // don't reinit again right away
  showLCD("  FellowMed Pro ", " Initialising.. ");

  if (!LittleFS.begin(true))
    Serial.println("[FS] Mount failed!");
  else {
    Serial.println("[FS] OK");
    loadSettings();
  }

  for (int i = 0; i < NUM_MOTORS; i++) {
    pinMode(MOTOR_PINS[i][0], OUTPUT);
    pinMode(MOTOR_PINS[i][1], OUTPUT);
    analogWrite(MOTOR_PINS[i][0], 0);
    analogWrite(MOTOR_PINS[i][1], 0);
  }
  pinMode(IR_SENSOR_PIN, INPUT);

  // ── Rover TT Motor pins via L298N ──
  int rovPins[] = {ROV_ENA, ROV_IN1, ROV_IN2, ROV_ENB, ROV_IN3, ROV_IN4};
  for (int p : rovPins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
  Serial.println("[ROVER] TT Motor pins initialized.");

  // ── Ultrasonic Tray Sensor pins ──
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  delay(50);
  lastTrayDistance = measureDistance(); // baseline measurement
  Serial.print("[TRAY] Baseline distance: ");
  Serial.print(lastTrayDistance);
  Serial.println(" cm");

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("[WiFi] IP: ");
  Serial.println(WiFi.softAPIP());

  // ── ROUTES ──

  server.on("/", []() { server.send_P(200, "text/html", index_html); });

  server.on("/getStatus", []() {
    rtc.refresh();
    char b[10];
    sprintf(b, "%02d:%02d:%02d", rtc.hour(), rtc.minute(), rtc.second());
    String json =
        "{\"time\":\"" + String(b) + "\",\"status\":\"" + systemStatus + "\"";
    json += ",\"irKillSwitch\":" + String(irKillSwitch ? "true" : "false");
    json += ",\"ultrasonicKillSwitch\":" +
            String(ultrasonicKillSwitch ? "true" : "false");
    if (lastDispenseInfo.fresh) {
      json += ",\"pillDetected\":true,\"lastDispense\":{";
      json += "\"patientId\":\"" + lastDispenseInfo.patientId + "\"";
      json += ",\"boxNum\":" + String(lastDispenseInfo.boxNum);
      json += ",\"pillName\":\"" + lastDispenseInfo.pillName + "\"";
      json += ",\"count\":" + String(lastDispenseInfo.count);
      json += ",\"ts\":\"" + lastDispenseInfo.ts + "\"}";
      lastDispenseInfo.fresh = false;
    } else {
      json += ",\"pillDetected\":false";
    }
    json += "}";
    server.send(200, "application/json", json);
  });

  server.on("/getIR", []() {
    bool blocked = isIRBlockedRaw();
    String json = "{\"blocked\":";
    json += blocked ? "true" : "false";
    json += ",\"ignored\":";
    json += irKillSwitch ? "true" : "false";
    json += "}";
    server.send(200, "application/json", json);
  });

  server.on("/getPatients", []() {
    File f = LittleFS.open("/patients.json", "r");
    server.send(200, "application/json", f ? f.readString() : "[]");
    if (f)
      f.close();
  });

  server.on("/savePatients", HTTP_POST, []() {
    File f = LittleFS.open("/patients.json", "w");
    f.print(server.arg("plain"));
    f.close();
    server.send(200);
  });

  server.on("/stopSystem", []() {
    roverArrived = true; // Reset the rover interlock
    stopMotor();
    stopRoverMotorTest();
    dispenseQueue.clear();
    pillsInCurrentTask = 0;
    totalPillsInTask = 0;
    unjamRetries = 0;

    // In rover mode: also signal the Uno to brake immediately
    if (!dispenserOnlyMode) {
      Serial2.println("<STOP>");
      Serial.println("[ESTOP] <STOP> sent to Rover Uno.");
    }

    if (!ultrasonicKillSwitch && measureDistance() >= TRAY_ABSENT_CM) {
      trayState = TRAY_RETURN_TERMINATED;
      trayStateMs = millis();
      systemStatus = "Terminated";
      lastLCDWrite = 0;
      showLCD("Terminated", "Put tray back");
    } else {
      trayState = TRAY_IDLE;
      systemStatus = "Idle";
      lastLCDWrite = 0;
      showLCD("FellowMed Pro", "System Idle");
    }
    server.send(200, "application/json", "{\"status\":\"stopped\"}");
  });

  server.on("/getSchedules", []() {
    File f = LittleFS.open("/schedules.json", "r");
    server.send(200, "application/json", f ? f.readString() : "[]");
    if (f)
      f.close();
  });

  server.on("/saveSchedules", HTTP_POST, []() {
    File f = LittleFS.open("/schedules.json", "w");
    f.print(server.arg("plain"));
    f.close();
    server.send(200);
  });

  server.on("/getLogs", []() {
    File f = LittleFS.open("/logs.json", "r");
    server.send(200, "application/json", f ? f.readString() : "[]");
    if (f)
      f.close();
  });

  server.on("/saveLogs", HTTP_POST, []() {
    File f = LittleFS.open("/logs.json", "w");
    f.print(server.arg("plain"));
    f.close();
    server.send(200);
  });

  server.on("/getSettings", []() {
    DynamicJsonDocument doc(1024);
    doc["dispenserOnlyMode"] = dispenserOnlyMode;
    doc["trayAbsentCm"] = TRAY_ABSENT_CM;
    doc["irKillSwitch"] = irKillSwitch;
    doc["ultrasonicKillSwitch"] = ultrasonicKillSwitch;
    for (int i = 0; i < NUM_MOTORS; i++) {
      JsonObject o = doc.createNestedObject(String(i + 1));
      o["motorSpeed"] = motorPwmValues[i];
    }
    String out;
    serializeJson(doc, out);
    server.send(200, "application/json", out);
  });

  server.on("/saveRoverMode", []() {
    dispenserOnlyMode = (server.arg("st") == "1");
    if (dispenserOnlyMode)
      roverArrived = true;
    saveSettingsToFS();
    server.send(200);
  });

  server.on("/saveKillSwitches", []() {
    irKillSwitch = (server.arg("ir") == "1");
    ultrasonicKillSwitch = (server.arg("ultra") == "1");
    syncIgnoredTrayState();
    saveSettingsToFS();
    server.send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/saveConfig", []() {
    int c = server.arg("c").toInt() - 1;
    if (c >= 0 && c < NUM_MOTORS) {
      motorPwmValues[c] = server.arg("s").toInt();
      saveSettingsToFS();
    }
    server.send(200);
  });

  server.on("/testMotor", []() {
    int c = server.arg("c").toInt();
    String pid = server.arg("pid");
    if (pid == "")
      pid = "-1";
    if (c < 1 || c > NUM_MOTORS) {
      server.send(400, "application/json", "{\"error\":\"Invalid container\"}");
      return;
    }
    roverArrived = true; // Bypass rover handshake lock for manual dispenses
    activePatientId = pid;
    if (motorRunning && currentMotor == (c - 1) &&
        dispenserRunMode == DISP_MANUAL_DISPENSE) {
      stopMotor();
      systemStatus = "Manual Stop";
    } else {
      stopMotor();
      delay(50);
      pillsInCurrentTask = 0;
      totalPillsInTask = 1;
      dispenseCycleStartMs = millis();
      dispenseJiggleDone = false;
      startMotor(c, motorPwmValues[c - 1], DIR_FWD, DISP_MANUAL_DISPENSE);
    }
    server.send(200);
  });

  server.on("/semiMotor", []() {
    int c = server.arg("c").toInt();
    if (c < 1 || c > NUM_MOTORS) {
      server.send(400, "application/json", "{\"error\":\"Invalid container\"}");
      return;
    }
    roverArrived = true;
    if (motorRunning && currentMotor == (c - 1) &&
        dispenserRunMode == DISP_MANUAL_SEMI) {
      stopMotor();
      systemStatus = "Manual Stop";
    } else {
      stopMotor();
      delay(50);
      pillsInCurrentTask = 0;
      totalPillsInTask = 0;
      startMotor(c, getSemiPwm(motorPwmValues[c - 1]), DIR_FWD,
                 DISP_MANUAL_SEMI);
    }
    server.send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/roverMotor", []() {
    String m = server.arg("m");     // L, R, BOTH
    String dir = server.arg("dir"); // FWD, REV, SEMI
    int speed = (dir == "SEMI") ? ROV_SEMI_SPEED : ROV_TEST_SPEED;
    String actualDir = (dir == "REV") ? "REV" : "FWD";

    if (roverMotorRunning && roverMotorTarget == m &&
        roverMotorDirection == actualDir && roverMotorSpeed == speed) {
      stopRoverMotorTest();
      systemStatus = "Idle";
      showLCD("Rover Test", "Stopped");
    } else {
      startRoverMotorTest(m, actualDir, speed);
      showLCD("Rover Test",
              (m == "BOTH" ? "Both " : (m == "L" ? "Left  " : "Right ")) +
                  (dir == "SEMI" ? "Semi" : actualDir));
    }
    server.send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/testAllMotors", []() {
    server.send(200, "application/json", "{\"status\":\"ok\"}");
    stopMotor(); // abort whatever is running natively safely
    stopRoverMotorTest();
    systemStatus = "Testing All";
    showLCD("Hardware Test", "All Motors FWD");
    Serial.println("[TEST] Testing ALL motors FWD for 2 seconds.");

    // Dispenser box motors FWD
    for (int i = 0; i < NUM_MOTORS; i++) {
      analogWrite(MOTOR_PINS[i][0], motorPwmValues[i]);
      analogWrite(MOTOR_PINS[i][1], 0);
    }
    // TT Rover motors FWD (both)
    analogWrite(ROV_ENA, ROV_TEST_SPEED);
    digitalWrite(ROV_IN1, HIGH);
    digitalWrite(ROV_IN2, LOW);
    analogWrite(ROV_ENB, ROV_TEST_SPEED);
    digitalWrite(ROV_IN3, HIGH);
    digitalWrite(ROV_IN4, LOW);

    delay(2000);

    // Stop all dispenser motors
    for (int i = 0; i < NUM_MOTORS; i++) {
      analogWrite(MOTOR_PINS[i][0], 0);
      analogWrite(MOTOR_PINS[i][1], 0);
    }
    // Stop TT rover motors
    analogWrite(ROV_ENA, 0);
    analogWrite(ROV_ENB, 0);
    digitalWrite(ROV_IN1, LOW);
    digitalWrite(ROV_IN2, LOW);
    digitalWrite(ROV_IN3, LOW);
    digitalWrite(ROV_IN4, LOW);

    systemStatus = "Idle";
    showLCD("FellowMed Pro", "System Idle");
  });

  server.on("/motorTest", []() {
    int c = server.arg("c").toInt();
    String dirStr = server.arg("dir"); // "CL" or "AL"
    roverArrived = true;               // Bypass rover handshake
    MotorDir dir = (dirStr == "AL") ? DIR_REV : DIR_FWD;

    // Toggle logic: If click same button while running, stop it
    if (motorRunning && manualTestActive && currentMotor == (c - 1) &&
        currentMotorDir == dir) {
      stopMotor();
      systemStatus = "Manual Stop";
    } else {
      stopMotor();
      delay(50); // small delay to let H-bridge settle before reversing
      pillsInCurrentTask = 0;
      totalPillsInTask = 0;
      startMotor(c, motorPwmValues[c - 1], dir, DISP_MANUAL_TEST);
    }
    server.send(200);
  });

  server.on("/syncRTC", []() {
    rtc.set(server.arg("s").toInt(), server.arg("m").toInt(),
            server.arg("h").toInt(), 1, server.arg("d").toInt(),
            server.arg("mo").toInt(), server.arg("y").toInt());
    server.send(200);
  });

  server.on("/getBoxNames", []() {
    File f = LittleFS.open("/boxnames.json", "r");
    server.send(200, "application/json",
                f ? f.readString() : "{\"1\":\"Box 1\",\"2\":\"Box 2\"}");
    if (f)
      f.close();
  });

  server.on("/saveBoxNames", HTTP_POST, []() {
    File f = LittleFS.open("/boxnames.json", "w");
    f.print(server.arg("plain"));
    f.close();
    server.send(200);
  });

  // ── Serve static files from LittleFS ──
  server.onNotFound([]() {
    String uri = server.uri();
    if (LittleFS.exists(uri)) {
      File f = LittleFS.open(uri, "r");
      if (f) {
        String contentType = "text/plain";
        if (uri.endsWith(".html"))
          contentType = "text/html";
        else if (uri.endsWith(".css"))
          contentType = "text/css";
        else if (uri.endsWith(".js"))
          contentType = "application/javascript";
        else if (uri.endsWith(".json"))
          contentType = "application/json";
        server.streamFile(f, contentType);
        f.close();
        return;
      }
    }
    server.send(404, "text/plain", "File Not Found");
  });

  // ── Tray status endpoint ──
  server.on("/getTray", []() {
    float d = measureDistance();
    bool trayPresent = isTrayPresentFromDistance(d);
    String state = "idle";
    if (trayState == WAITING_TRAY_REMOVAL)
      state = "waiting";
    else if (trayState == TRAY_REMOVED)
      state = "removed";
    else if (trayState == TRAY_RETURNED)
      state = "returned";
    String json = "{\"dist\":" + String(d, 1);
    json += ",\"trayPresent\":" + String(trayPresent ? "true" : "false");
    json += ",\"threshold\":" + String(TRAY_ABSENT_CM, 1);
    json += ",\"ignored\":" + String(ultrasonicKillSwitch ? "true" : "false");
    json += ",\"state\":\"" + state + "\"}";
    server.send(200, "application/json", json);
  });

  server.on("/saveTrayDist", []() {
    float v = server.arg("v").toFloat();
    if (v >= 1.0 && v <= 30.0) {
      TRAY_ABSENT_CM = v;
      saveSettingsToFS();
      Serial.println("[SYS] Tray threshold set to " + String(v) + " cm");
    }
    server.send(200, "application/json", "{\"ok\":true}");
  });

  server.begin();
  Serial.println("[SERVER] Ready — connect to " + String(AP_SSID));
  lastLCDWrite = 0;
  showLCD("  FellowMed Pro ", " System  Ready! ");
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  server.handleClient();
  checkRoverSchedules();

  while (Serial2.available() > 0) {
    String msg = Serial2.readStringUntil('\n');
    msg.trim();
    if (msg.indexOf("<ARRIVED>") >= 0) {
      roverArrived = true;
      Serial.println("[ROVER] Arrival Confirmed");
      if (trayState == WAITING_TRAY_REMOVAL) {
        lastLCDWrite = 0;
        showLCD("Please Take Pill", getPatientName(trayPatientId));
      } else if (trayState == TRAY_IDLE && !motorRunning) {
        lastLCDWrite = 0;
        showLCD("Rover Arrived", "Waiting...");
      }
    }
  }

  if (roverMotorRunning && (millis() - roverMotorStartMs > MOTOR_TIMEOUT_MS)) {
    stopRoverMotorTest();
    systemStatus = "Idle";
    lastLCDWrite = 0;
    showLCD("Rover Test", "Auto Stopped");
  }

  if (motorRunning) {
    bool pillDropped = isIRBlockedActive();
    bool shouldStop = false;
    bool timedOut = false;
    bool allowLogging =
        (dispenserRunMode == DISP_AUTO || dispenserRunMode == DISP_MANUAL_DISPENSE);

    if (dispenserRunMode == DISP_AUTO ||
        dispenserRunMode == DISP_MANUAL_DISPENSE) {
      if (pillDropped) {
        shouldStop = true;
      } else {
        unsigned long dispenseElapsed = millis() - dispenseCycleStartMs;
        if (!dispenseJiggleDone && dispenseElapsed >= DISPENSE_JIGGLE_AT_MS) {
          int jiggleContainer = currentMotor + 1;
          int jigglePwm = currentMotorPwm;
          DispenserRunMode jiggleMode = dispenserRunMode;
          unsigned long jiggleSessionStart = dispenseCycleStartMs;
          dispenseJiggleDone = true;
          systemStatus = "Unjamming...";
          lastLCDWrite = 0;
          showLCD("Box " + String(jiggleContainer) + " Stuck",
                  "Jiggle retry...");
          Serial.println("[MOTOR] No pill detected after 5s. Running jiggle.");

          stopMotor();
          delay(180);
          startMotor(jiggleContainer, 255, DIR_REV, DISP_MANUAL_TEST);
          delay(220);
          stopMotor();
          delay(120);
          startMotor(jiggleContainer, 255, DIR_FWD, DISP_MANUAL_TEST);
          delay(180);
          stopMotor();
          delay(120);
          startMotor(jiggleContainer, jigglePwm, DIR_FWD, jiggleMode);
          motorStartMs = millis();
          dispenseCycleStartMs = jiggleSessionStart;
          dispenseJiggleDone = true;
          dispenserRunMode = jiggleMode;
          manualTestActive = false;
          currentMotorPwm = jigglePwm;
          return;
        }
        if (dispenseElapsed >= DISPENSE_TOTAL_MS) {
          shouldStop = true;
          timedOut = true;
        }
      }
    } else if (dispenserRunMode == DISP_MANUAL_SEMI) {
      shouldStop = pillDropped;
    } else if (dispenserRunMode == DISP_MANUAL_TEST &&
               (millis() - motorStartMs > MOTOR_TIMEOUT_MS)) {
      shouldStop = true;
      timedOut = true;
    }

    if (shouldStop) {
      int activeContainer = currentMotor + 1;
      int activePwm = currentMotorPwm;
      DispenserRunMode activeMode = dispenserRunMode;

      if (pillDropped && allowLogging) {
        unjamRetries = 0;
        systemStatus = "Pill Detected";
        Serial.println("[IR] Pill detected!");

        if (pillsInCurrentTask == 0) {
          // ── Last pill of this task ── log once with the TOTAL count
          logDispense(activePatientId, currentMotor + 1, totalPillsInTask,
                      "Box " + String(currentMotor + 1));

          bool moreForSamePatient =
              (!dispenseQueue.empty() &&
               dispenseQueue.front().patientId == activePatientId);

          if (ultrasonicKillSwitch) {
            trayState = TRAY_IDLE;
            systemStatus = "Complete";
            lastLCDWrite = 0;
            showLCD("Please Take Pill", getPatientName(activePatientId));
            if (!dispenserOnlyMode)
              Serial2.println("<DONE>");
          } else if (!moreForSamePatient) {
            // Arm tray detection after ALL tasks for this patient are done
            trayState = WAITING_TRAY_REMOVAL;
            trayStateMs = millis();
            trayPatientId = activePatientId;
            trayBoxNum = currentMotor + 1;
            trayPillCount = totalPillsInTask;
            systemStatus = "Waiting Pickup";
            Serial.println("[TRAY] Watching for tray removal...");
            lastLCDWrite = 0;
            showLCD(lcdCacheL1,
                    "Take your pills!"); // keep patient name on line 1
          } else {
            Serial.println("[TRAY] More pills queued for this patient, "
                           "skipping tray arm for now.");
          }
        } else {
          // ── More pills remaining ── don't log yet, just update status
          Serial.print("[IR] Pill ");
          Serial.print(totalPillsInTask - pillsInCurrentTask);
          Serial.print(" of ");
          Serial.print(totalPillsInTask);
          Serial.println(" dispensed.");
        }
      } else if (pillDropped && activeMode == DISP_MANUAL_SEMI) {
        systemStatus = "Semi Complete";
      } else {
        if (timedOut) {
          systemStatus = "Timeout Box " + String(activeContainer);
          lastLCDWrite = 0;
          showLCD("Timeout", getBoxLabel(activeContainer));
          if (activeMode == DISP_AUTO || activeMode == DISP_MANUAL_DISPENSE)
            pillsInCurrentTask = 0;
        } else {
          systemStatus = "Idle";
        }
      }
      stopMotor();
      delay(INTER_CYCLE_DELAY);
      if (activeMode == DISP_AUTO && pillsInCurrentTask > 0 && pillDropped) {
        pillsInCurrentTask--;
        dispenseCycleStartMs = millis();
        dispenseJiggleDone = false;
        startMotor(activeContainer, activePwm, DIR_FWD, DISP_AUTO);
      }
    }
  } else if (!dispenseQueue.empty() && trayState == TRAY_IDLE &&
             (roverArrived || dispenserOnlyMode)) {
    DispenseTask t = dispenseQueue.front();
    dispenseQueue.erase(dispenseQueue.begin());
    activePatientId = t.patientId;
    pillsInCurrentTask = t.pillCount - 1;
    totalPillsInTask = t.pillCount; // remember the full requested amount
    unjamRetries = 0;               // reset retries for new box
    dispenseCycleStartMs = millis();
    dispenseJiggleDone = false;
    startMotor(t.container, t.motorSpeed, DIR_FWD, DISP_AUTO);
  }

  // ── Tray state machine ── (run when not actively dispensing)
  if (trayState != TRAY_IDLE) {
    checkTray();
  }

  // ── Periodic LCD reinit — recovers from motor electrical noise ──
  periodicLCDReinit();

  if (millis() - lastScheduleCheck >= SCHEDULE_CHECK_MS) {
    lastScheduleCheck = millis();
    checkSchedules();
  }
}
