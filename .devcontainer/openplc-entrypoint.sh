#!/bin/bash
# openplc-entrypoint.sh: compiles the cell's ST program, makes it OpenPLC's active program in run mode, then starts the web server.

set -e
cd /opt/openplc/webserver

# --- Program ---
# The compose file mounts plc/ at st_files/cell/, so an edited cell.st is picked up on restart.
if [ -f st_files/cell/cell.st ]; then
    cp st_files/cell/cell.st st_files/cell.st
fi
./scripts/compile_program.sh cell.st

# --- Run mode ---
# Register the program (the web UI lists it) and start the runtime as soon as the server is up.
sqlite3 openplc.db "DELETE FROM Programs WHERE File = 'cell.st';"
sqlite3 openplc.db "INSERT INTO Programs (Name, Description, File, Date_upload) VALUES ('cell', 'Robot cell sequencer (plc/cell.st)', 'cell.st', strftime('%s', 'now'));"
sqlite3 openplc.db "UPDATE Settings SET Value = 'true' WHERE Key = 'Start_run_mode';"
sqlite3 openplc.db "UPDATE Settings SET Value = '502' WHERE Key = 'Modbus_port';"

exec /opt/openplc/.venv/bin/python3 webserver.py
