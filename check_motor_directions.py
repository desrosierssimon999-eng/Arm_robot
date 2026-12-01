"""Small-step web tester for checking the robot's DH-positive joint directions."""

import asyncio
import logging
import threading

from flask import Flask, jsonify, render_template_string

import remote_control_cell as controller


app = Flask(__name__)
TEST_STEP_DEGREES = 1.0
TEST_SPEED_DEGREES_PER_SECOND = 2.0
_motion_lock = threading.Lock()
_MOTORS = ("motor1", "motor2", "motor3", "motor4", "motor5", "motor6")
HTML_TEMPLATE = """
<!doctype html>
<html lang="en">
<head>
    <meta charset="utf-8">
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>Joint Direction Check</title>
    <style>
        * { box-sizing: border-box; }
        body {
            margin: 0;
            padding: 24px 12px;
            color: #1c1c1e;
            background: #f2f2f7;
            font: 16px -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
        }
        main { width: 100%; max-width: 520px; margin: auto; }
        h1 { font-size: 24px; }
        .notice, .joint {
            margin: 12px 0;
            padding: 16px;
            border-radius: 12px;
            background: white;
            box-shadow: 0 2px 8px #0000000d;
        }
        .notice { line-height: 1.5; }
        .joint { display: flex; align-items: center; justify-content: space-between; gap: 12px; }
        button {
            min-width: 120px;
            padding: 14px;
            border: 0;
            border-radius: 9px;
            color: white;
            background: #007aff;
            font-size: 16px;
            font-weight: 600;
        }
        button:disabled { opacity: 0.55; }
        #status { min-height: 1.5em; margin: 12px 2px; }
    </style>
</head>
<body>
<main>
    <h1>Joint Direction Check</h1>
    <div class="notice">
        Each click makes one slow, bounded <strong>+1° DH joint step</strong>
        (positive follows the right-hand rule around that joint's DH axis).
        Stop any other arm-control program first. Test one joint at a time from a
        clear, stable pose. Be ready to cut motor power if anything moves
        unexpectedly. This page is not an emergency stop.
        For joints 5 and 6, both wrist motors move as a coordinated pair; watch
        for unintended motion on the other wrist joint. If a joint moves opposite
        to its DH-positive direction, flip its corresponding sign in
        <code>remote_control_cell.py</code> and run this check again.
    </div>
    {% for axis in axes %}
    <section class="joint">
        <strong>Joint {{ axis }}</strong>
        <button type="button" data-axis="{{ axis }}">Test +1°</button>
    </section>
    {% endfor %}
    <p id="status" role="status">Ready. Click only one joint at a time.</p>
</main>
<script>
    const buttons = [...document.querySelectorAll("button[data-axis]")];
    const status = document.getElementById("status");
    buttons.forEach((button) => {
        button.addEventListener("click", async () => {
            buttons.forEach((item) => item.disabled = true);
            status.textContent = `Moving joint ${button.dataset.axis} by +1°…`;
            try {
                const response = await fetch(`/test/${button.dataset.axis}`, {method: "POST"});
                const result = await response.json();
                if (!response.ok) throw new Error(result.error || "Move failed");
                status.textContent = result.message;
            } catch (error) {
                status.textContent = `Error: ${error.message}`;
            } finally {
                buttons.forEach((item) => item.disabled = false);
            }
        });
    });
</script>
</body>
</html>
"""


def joint_motor_deltas(axis):
    """Return user-position deltas for a positive step of one DH joint."""
    if not 1 <= axis <= 6:
        raise ValueError("Joint number must be from 1 to 6")
    if (
        len(controller.MOTOR_DIRECTION_SIGNS) != 6
        or any(sign not in (-1, 1) for sign in controller.MOTOR_DIRECTION_SIGNS)
    ):
        raise ValueError("MOTOR_DIRECTION_SIGNS must contain six values, each 1 or -1")

    deltas = [0.0] * 6
    if axis <= 4:
        index = axis - 1
        deltas[index] = (
            TEST_STEP_DEGREES
            * controller.JOINT_GEAR_RATIOS[index]
            * controller.MOTOR_DIRECTION_SIGNS[index]
        )
    elif axis == 5:
        deltas[4] = (
            TEST_STEP_DEGREES
            * controller.JOINT_GEAR_RATIOS[4]
            * controller.MOTOR_DIRECTION_SIGNS[4]
        )
        deltas[5] = (
            -TEST_STEP_DEGREES
            * controller.JOINT_GEAR_RATIOS[5]
            * controller.MOTOR_DIRECTION_SIGNS[5]
        )
    else:
        deltas[4] = (
            TEST_STEP_DEGREES
            * controller.JOINT_GEAR_RATIOS[4]
            * controller.MOTOR_DIRECTION_SIGNS[4]
        )
        deltas[5] = (
            TEST_STEP_DEGREES
            * controller.JOINT_GEAR_RATIOS[5]
            * controller.MOTOR_DIRECTION_SIGNS[5]
        )
    return tuple(deltas)


async def move_joint_step(axis):
    motors = tuple(getattr(controller, name) for name in _MOTORS)
    deltas = joint_motor_deltas(axis)
    active = tuple(
        (index, motor, deltas[index])
        for index, motor in enumerate(motors)
        if deltas[index] != 0.0
    )
    positions = await asyncio.gather(
        *(motor.get_current_position_user() for _, motor, _ in active)
    )
    await asyncio.gather(
        *(
            motor.move_to_position_abs_user(
                position + delta,
                speed_user=(
                    TEST_SPEED_DEGREES_PER_SECOND
                    * controller.JOINT_GEAR_RATIOS[index]
                ),
                wait=True,
            )
            for (index, motor, delta), position in zip(active, positions)
        )
    )


@app.get("/")
def index():
    return render_template_string(
        HTML_TEMPLATE,
        axes=range(1, 7),
    )


@app.post("/test/<int:axis>")
def test_joint_direction(axis):
    if not 1 <= axis <= 6:
        return jsonify(error="Joint number must be from 1 to 6"), 400
    motors = tuple(getattr(controller, name) for name in _MOTORS)
    if any(motor is None for motor in motors) or controller.motor_loop is None:
        return jsonify(error="Arm motors are not initialized"), 409
    if not _motion_lock.acquire(blocking=False):
        return jsonify(error="A joint test is already running"), 409

    try:
        future = asyncio.run_coroutine_threadsafe(
            move_joint_step(axis),
            controller.motor_loop,
        )
        future.result()
        message = f"Joint {axis} completed one +{TEST_STEP_DEGREES:g}° step."
        return jsonify(message=message)
    except Exception as error:
        app.logger.exception("Joint %s direction test failed", axis)
        return jsonify(error=f"Joint move failed: {error}"), 500
    finally:
        _motion_lock.release()


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    threading.Thread(target=controller.start_asyncio_loop, daemon=True).start()
    app.run(host="127.0.0.1", port=5000, debug=False, use_reloader=False)
