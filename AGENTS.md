# Barns Dispenser

Use `motor_board_controller_2/` on `main` for Mega firmware development.
The single-file sketch in `standalone/` is an export. The older Mega sketch
in `dispenser_I2C_master_modbusRTU_slave/` is retained for reference.

After each completed change, run the relevant checks and inspect the diff.
Commit the files for that change and push the current branch to `origin`.
Verify the remote commit and report its ID. If a check or push fails,
preserve the work and report what remains. Keep local toolchains, board
backups, and build output out of Git.
