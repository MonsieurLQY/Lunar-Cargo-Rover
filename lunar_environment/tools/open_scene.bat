@echo off
rem Double-click to open the lunar scene in the MuJoCo viewer.
rem Auto-selects the full scene when models\assets\*.stl exists, otherwise the physics-check scene.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0open_scene.ps1" %*
if errorlevel 1 pause
