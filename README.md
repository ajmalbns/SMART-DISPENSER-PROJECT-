>Project Overview :
  FellowMed Pro is an autonomous, smart medical appliance designed to automate and monitor the delivery of medication. This project integrates a centralized dispensing unit with a mobile robotic base to provide a complete end-to-end healthcare solution.

>Why This Project Is Done :
  Reducing medical errors by automating pill timing and pill count with the RTC-driven schedule.
  Improving mechanical reliability with intelligent unjamming logic that can recover from stuck pills.
  Adding a safety watchdog through tray monitoring so the machine can react when the tray is missing or returned.
  Providing data accountability through flash-based dispense history with downloadable PDF and Excel reports.
  Who It Is For
  The system is designed for hospital patients, elderly or homebound users who need reliable medication schedules, and healthcare providers or caregivers who need to manage multiple patient profiles and monitor compliance from a web dashboard.

>How the System Works :
  The ESP32 dispenser serves the dashboard, stores patient schedules, manages the schedule logic, logs dispense history, and starts the delivery sequence.
  The rover base handles movement with line-following and obstacle-aware travel, then sends bedside arrival confirmation before pill release in rover mode.
  Key Technical Features
  Dispenser Only Mode for tabletop use without the rover base.
  Offline operation with LittleFS, so the system can work without internet access.
  UART communication between the dispenser and rover controllers.
  LCD and motor-noise hardening to improve hardware stability.
  Smart jam recovery, sensor monitoring, and dispense reporting.
