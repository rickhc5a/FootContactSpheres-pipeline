@echo off
REM --- Abrir Anaconda Prompt, activar entorno y ejecutar Python con OpenSim ---
cmd /k "C:\Users\%USERNAME%\anaconda3\Scripts\activate.bat && conda activate opensim_scripting && python -c "import opensim as osim; print(osim.GetVersionAndDate())""
