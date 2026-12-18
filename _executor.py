import time
from solver import solve_sokoban
from camera import VisionTracker
from executor import RobotExecutor

def main():
    cam = VisionTracker(cam_index=0)
    exe = RobotExecutor(serial_port="COM3", baud=19200)

    # 1. Capture initial board state and solve once
    init_state = cam.get_board_state()
    sequences, expected_states = solve_sokoban(init_state)
    # Note: len(expected_states) == len(sequences) + 1

    step = 0
    while step < len(sequences):
        cmd_code = sequences[step]          # e.g., "130"
        target_state = expected_states[step + 1]

        # 2. Check Robot Dog flag (1st digit)
        if cmd_code[0] == "2":
            exe.send_pbot_stop_all()        # sends "100" -> all pbots stay (0)
            exe.execute_dog_move(target_state)
        else:
            # 3. Execute Pocket Bot move (automatically upgrades '1' to push+retreat if cap is ahead)
            exe.execute_pbot_step(
                cmd_code=cmd_code,
                step_id=step,
                curr_state=cam.get_board_state(),
                target_state=target_state,
                cam=cam
            )

        # 4. Verify board settled into target_state before advancing
        settled_state = exe.wait_until_settled(cam, target_state, timeout=4.0)
        if settled_state == target_state:
            step += 1
        else:
            # Re-plan from actual physical positions if something went wrong
            exe.send_pbot_stop_all()
            sequences, expected_states = solve_sokoban(settled_state)
            step = 0

    exe.send_pbot_stop_all()
    print("Puzzle solved!")

if __name__ == "__main__":
    main()
