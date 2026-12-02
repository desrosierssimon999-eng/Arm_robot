"""Start the robot web application in explicitly configured simulation or hardware mode."""

import atexit

from waitress import serve

from robot_arm.config import RobotConfig
from robot_arm.runtime import create_hardware_runtime, create_simulated_runtime
from robot_arm.web.app import create_app


#/home/jesus/.pyenv/versions/3.12.2/bin/python /home/jesus/Documents/project_arm/run.py

def main():
    config = RobotConfig.from_env()
    runtime = (
        create_hardware_runtime(config)
        if config.mode == "hardware"
        else create_simulated_runtime(config)
    )
    atexit.register(runtime.close)
    app = create_app(runtime)
    try:
        serve(app, host=config.web_host, port=config.web_port, threads=4)
    finally:
        runtime.close()


if __name__ == "__main__":
    main()
