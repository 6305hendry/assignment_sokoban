# Pocketbot firmware excerpts used by the executor

These four files are copied from `pocketbot files/firmware/src/programs` in the
workspace. The executor serial frame is based on `irforwarding.c`; robot IDs,
command values, and the 4-bit step ID are based on `sokoban1.c`.

The canonical firmware project remains in the workspace-level `pocketbot files`
directory. Keep both copies synchronized if the firmware protocol changes.
