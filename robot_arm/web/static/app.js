async function postRequest(url, body = {}) {
    const token = document.querySelector('meta[name="csrf-token"]').content;
    return fetch(url, {
        method: 'POST',
        headers: {
            'Content-Type': 'application/json',
            'X-CSRF-Token': token
        },
        body: JSON.stringify(body)
    });
}

async function postAction(url, body = {}) {
    try {
        const response = await postRequest(url, body);
        if (!response.ok) {
            const result = await response.json();
            if (url === '/stop' || url.endsWith('/safety/stop')) {
                const status = document.getElementById('software-stop-status');
                if (status) {
                    status.textContent =
                        'Software stop is latched; inspect actuators and power before proceeding.';
                }
            }
            throw new Error(result.error || 'Command failed');
        }
        const status = document.getElementById('software-stop-status');
        if (status && (url === '/stop' || url.endsWith('/safety/stop'))) {
            status.textContent = 'Software stop is latched.';
        } else if (status && url.endsWith('/safety/reset')) {
            status.textContent = 'Software stop is clear.';
        }
    } catch (error) {
        alert('Robot command failed: ' + error.message);
    }
}

async function loadCameraFollowerStatus(camera = 'camera') {
    const status = document.getElementById(`${camera}-follow-status`);
    const toggle = document.getElementById(`${camera}-follow-toggle`);
    if (!status || !toggle) {
        return;
    }

    try {
        const response = await fetch(`/api/v1/${camera}/status`);
        const result = await response.json();
        if (!response.ok) {
            throw new Error(result.error || 'Unable to read camera status');
        }

        toggle.disabled = !result.available;
        toggle.setAttribute('aria-pressed', String(Boolean(result.following)));
        toggle.textContent = result.following
            ? 'Stop bottle following'
            : 'Start bottle following';
        const formatMetric = (value, unit) =>
            value !== null && value !== undefined && Number.isFinite(Number(value))
                ? `${Number(value).toFixed(1)}${unit}`
                : '—';
        document.getElementById(`${camera}-servo-angle`).textContent =
            formatMetric(result.servo_angle, '°');
        if (camera === 'camera2') {
            document.getElementById('camera2-tilt-servo-angle').textContent =
                formatMetric(result.tilt_servo_angle, '°');
        }
        if (camera === 'camera') {
            document.getElementById('camera-y-position').textContent =
                formatMetric(result.fixed_y_mm, ' mm');
            document.getElementById('camera-optical-angle').textContent =
                formatMetric(result.camera_angle, '°');
            document.getElementById('camera-predicted-x').textContent =
                formatMetric(result.predicted_x_mm, ' mm');
        }

        if (result.state === 'unavailable') {
            status.textContent = result.error || 'Camera controls are unavailable.';
        } else if (result.state === 'error') {
            status.textContent = `Camera error: ${result.error || 'unknown error'}`;
        } else if (result.state === 'starting') {
            status.textContent = camera === 'camera'
                ? 'Starting camera, detector, and position model…'
                : 'Starting camera and detector…';
        } else {
            status.textContent = result.following
                ? 'Bottle following is active.'
                : 'Camera preview is ready. Bottle following is stopped.';
        }
    } catch (error) {
        toggle.disabled = true;
        status.textContent = `Unable to read camera status: ${error.message}`;
    }
}

async function toggleCameraFollowing(camera) {
    const toggle = document.getElementById(`${camera}-follow-toggle`);
    const status = document.getElementById(`${camera}-follow-status`);
    const enabled = toggle.getAttribute('aria-pressed') !== 'true';
    toggle.disabled = true;
    try {
        const response = await postRequest(`/api/v1/${camera}/follow`, { enabled });
        const result = await response.json();
        if (!response.ok) {
            throw new Error(result.error || 'Unable to change bottle following');
        }
        toggle.setAttribute('aria-pressed', String(Boolean(result.following)));
        toggle.textContent = result.following
            ? 'Stop bottle following'
            : 'Start bottle following';
        status.textContent = result.following
            ? 'Bottle following is active.'
            : 'Bottle following is stopped.';
    } catch (error) {
        status.textContent = `Unable to change bottle following: ${error.message}`;
    } finally {
        await loadCameraFollowerStatus(camera);
    }
}

for (const camera of ['camera', 'camera2']) {
    const toggle = document.getElementById(`${camera}-follow-toggle`);
    if (toggle) {
        toggle.addEventListener('click', () => toggleCameraFollowing(camera));
        loadCameraFollowerStatus(camera);
        window.setInterval(() => loadCameraFollowerStatus(camera), 1000);
    }
}

let cameraArmTargetReadInProgress = false;
let latestCameraArmTarget = null;
let cameraArmCommandInProgress = false;

async function loadCameraArmTarget() {
    const panel = document.getElementById('camera-arm-target');
    if (!panel || cameraArmTargetReadInProgress) {
        return false;
    }
    cameraArmTargetReadInProgress = true;
    const reminder = document.getElementById('camera-dh-reminder');
    const controls = document.getElementById('camera-arm-target-controls');
    const status = document.getElementById('camera-arm-target-status');
    const sendButton = document.getElementById('send-camera-arm-command');
    const clearDeltas = () => {
        document.getElementById('camera-target-dx').value = '—';
        document.getElementById('camera-target-dy').value = '—';
        document.getElementById('camera-target-dz').value = '—';
    };
    latestCameraArmTarget = null;
    sendButton.disabled = true;

    try {
        const appResponse = await fetch('/api/v1/status');
        const appState = await appResponse.json();
        if (!appResponse.ok) {
            throw new Error(appState.error || 'Unable to read DH-zero status');
        }
        const dhZeroActive = appState.calibration?.state === 'active';
        panel.dataset.dhZeroActive = String(dhZeroActive);
        reminder.hidden = dhZeroActive;
        controls.hidden = !dhZeroActive;
        if (!dhZeroActive) {
            reminder.textContent = appState.calibration?.state === 'confirmation_required'
                ? 'Verify the arm is at DH zero, then confirm the saved calibration before calculating or sending an arm target.'
                : 'Capture or confirm DH zero calibration before calculating or sending an arm target.';
            return false;
        }

        const [cameraResponse, poseResponse] = await Promise.all([
            fetch('/api/v1/camera/status'),
            fetch('/robot-state')
        ]);
        const cameraState = await cameraResponse.json();
        const robotPose = await poseResponse.json();
        if (!cameraResponse.ok) {
            throw new Error(cameraState.error || 'Unable to read camera prediction');
        }
        if (!poseResponse.ok) {
            throw new Error(robotPose.error || 'Unable to read calibrated arm pose');
        }
        if (
            !cameraState.available
            || cameraState.predicted_x_mm === null
            || !Number.isFinite(Number(cameraState.predicted_x_mm))
        ) {
            clearDeltas();
            status.textContent = 'Start the camera service and wait for a bottle prediction before calculating the arm target.';
            return false;
        }
        if (!Array.isArray(robotPose.xyz) || robotPose.xyz.length !== 3) {
            throw new Error('Live arm pose did not contain XYZ coordinates');
        }

        const currentPosition = robotPose.xyz.map(Number);
        if (!currentPosition.every(Number.isFinite)) {
            throw new Error('Live arm position contains invalid XYZ values');
        }
        const fixedY = Number(cameraState.fixed_y_mm);
        const targetZ = Number(cameraState.arm_target_z);
        const predictedX = Number(cameraState.predicted_x_mm);
        const offset = [
            predictedX - currentPosition[0],
            fixedY - currentPosition[1],
            targetZ - currentPosition[2]
        ];
        if (!offset.every(Number.isFinite)) {
            throw new Error('Camera-derived arm target is not finite');
        }

        document.getElementById('camera-target-dx').value = offset[0].toFixed(1);
        document.getElementById('camera-target-dy').value = offset[1].toFixed(1);
        document.getElementById('camera-target-dz').value = offset[2].toFixed(1);
        latestCameraArmTarget = {
            offset,
            predictedX,
            fixedY,
            targetZ,
            currentPosition
        };
        sendButton.disabled = cameraArmCommandInProgress;
        status.textContent = `Target Z ${targetZ.toFixed(1)} mm; live DH-calibrated Z ${currentPosition[2].toFixed(1)} mm gives ΔZ ${offset[2].toFixed(1)} mm.`;
        return true;
    } catch (error) {
        clearDeltas();
        status.textContent = `Unable to calculate arm target: ${error.message}`;
        return false;
    } finally {
        cameraArmTargetReadInProgress = false;
    }
}

async function sendCameraArmCommand() {
    const status = document.getElementById('camera-arm-target-status');
    const sendButton = document.getElementById('send-camera-arm-command');
    if (document.getElementById('camera-arm-target').dataset.dhZeroActive !== 'true') {
        status.textContent = 'Capture or confirm DH zero calibration before sending an arm command.';
        await loadCameraArmTarget();
        return;
    }

    cameraArmCommandInProgress = true;
    sendButton.disabled = true;
    try {
        if (!await loadCameraArmTarget() || !latestCameraArmTarget) {
            throw new Error('A calibrated arm pose and current camera prediction are required');
        }
        const direction = ['x', 'y', 'z'].map(axis =>
            Number(document.getElementById(`camera-tool-direction-${axis}`).value)
        );
        const rollDegrees = Number(document.getElementById('camera-tool-roll').value);
        if (!direction.every(Number.isFinite) || !Number.isFinite(rollDegrees)) {
            throw new Error('Enter finite gripper direction and roll values');
        }
        if (Math.hypot(...direction) === 0) {
            throw new Error('Gripper +Z direction cannot be the zero vector');
        }

        const pose = {
            offset: latestCameraArmTarget.offset,
            direction,
            roll_degrees: rollDegrees
        };
        status.textContent = 'Checking the requested arm pose…';
        const previewResponse = await postRequest(
            '/api/v1/cartesian/approach/preview',
            pose
        );
        const preview = await previewResponse.json();
        if (!previewResponse.ok) {
            throw new Error(preview.error || 'Unable to preview arm pose');
        }
        const violations = preview.joint_limit_violations || [];
        if (violations.length) {
            throw new Error(
                `Joint change limit exceeded: ${violations.map(item => `J${item.joint} ${item.delta_degrees.toFixed(1)}°`).join(', ')}`
            );
        }
        const previousPoints = preview.current_points;
        const previousJointDegrees = preview.current_joint_degrees;

        const [dx, dy, dz] = pose.offset;
        if (!window.confirm(
            `Move the gripper by ΔX ${dx.toFixed(1)} mm, ΔY ${dy.toFixed(1)} mm, ΔZ ${dz.toFixed(1)} mm to target Z ${latestCameraArmTarget.targetZ.toFixed(1)} mm; +Z direction (${direction.join(', ')}), roll ${rollDegrees.toFixed(1)}°?`
        )) {
            status.textContent = 'Arm command cancelled.';
            return;
        }

        status.textContent = 'Sending arm command…';
        const response = await postRequest('/api/v1/cartesian/approach', pose);
        const result = await response.json();
        if (!response.ok) {
            throw new Error(result.error || 'Unable to send arm command');
        }
        status.textContent = 'Arm reached the camera-derived target.';
        await loadRobotPose({ previousPoints, previousJointDegrees });
        await loadCameraArmTarget();
    } catch (error) {
        status.textContent = `Unable to send arm command: ${error.message}`;
    } finally {
        cameraArmCommandInProgress = false;
        await loadCameraArmTarget();
    }
}

const sendCameraArmCommandButton = document.getElementById(
    'send-camera-arm-command'
);
if (sendCameraArmCommandButton) {
    sendCameraArmCommandButton.addEventListener('click', sendCameraArmCommand);
    loadCameraArmTarget();
    window.setInterval(loadCameraArmTarget, 2000);
}

async function loadSavedMotorPositionStatus() {
    const status = document.getElementById('saved-motor-position-status');
    const setButton = document.getElementById('set-saved-motor-position');
    setButton.disabled = true;
    try {
        const response = await fetch('/saved-motor-position');
        const result = await response.json();
        if (!response.ok) {
            throw new Error(result.error || 'Unable to read saved motor position');
        }
        setButton.disabled = !result.available;
        status.textContent = result.available
            ? `Saved arm position from ${new Date(result.saved_at).toLocaleString()}.`
            : 'No saved arm position. Save the current position first.';
    } catch (error) {
        status.textContent = `Unable to read saved arm position: ${error.message}`;
    }
}

async function saveCurrentMotorPosition() {
    const saveButton = document.getElementById('save-motor-position-button');
    const status = document.getElementById('saved-motor-position-status');
    if (!window.confirm(
        'Save the current measured positions of arm motors M1–M6? This replaces the previous saved position.'
    )) {
        return;
    }

    saveButton.disabled = true;
    try {
        const response = await postRequest('/save-motor-position');
        const result = await response.json();
        if (!response.ok) {
            throw new Error(result.error || 'Unable to save motor position');
        }
        status.textContent =
            `Saved arm position from ${new Date(result.saved_at).toLocaleString()}.`;
        document.getElementById('set-saved-motor-position').disabled = false;
    } catch (error) {
        status.textContent = `Unable to save arm position: ${error.message}`;
    } finally {
        saveButton.disabled = false;
    }
}

async function setSavedMotorPosition() {
    const setButton = document.getElementById('set-saved-motor-position');
    const status = document.getElementById('saved-motor-position-status');
    if (setButton.disabled || !window.confirm(
        'Move all six arm motors to the saved absolute position? Check that the entire arm path is clear. The claw is not included.'
    )) {
        return;
    }

    setButton.disabled = true;
    status.textContent = 'Moving arm motors to the saved position…';
    try {
        const response = await postRequest('/set-saved-motor-position', {
            operator_confirmed: true
        });
        const result = await response.json();
        if (!response.ok) {
            throw new Error(result.error || 'Unable to set saved motor position');
        }
        status.textContent = 'Arm motors reached the saved position.';
        await loadMotorPositions();
    } catch (error) {
        status.textContent = `Unable to set saved arm position: ${error.message}`;
    } finally {
        await loadSavedMotorPositionStatus();
    }
}

function updateSpeedLabel(motorId, value) {
            document.getElementById('speed-value-' + motorId).value = value + '%';
        }

        let motorPositionReadInProgress = false;
        async function loadMotorPositions() {
            if (motorPositionReadInProgress) {
                return;
            }
            motorPositionReadInProgress = true;
            const status = document.getElementById('motor-position-status');
            try {
                const response = await fetch('/motor-positions');
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to read motor positions');
                }
                if (
                    !Array.isArray(result.motor_positions_units) ||
                    result.motor_positions_units.length !== 6 ||
                    !Array.isArray(result.motor_equivalent_degrees) ||
                    result.motor_equivalent_degrees.length !== 6 ||
                    !Number.isFinite(Number(result.gripper_commanded_degrees))
                ) {
                    throw new Error('Motor position response has an invalid shape');
                }

                for (let index = 0; index < 6; index++) {
                    const units = Number(result.motor_positions_units[index]);
                    const degrees = Number(result.motor_equivalent_degrees[index]);
                    if (!Number.isFinite(units) || !Number.isFinite(degrees)) {
                        throw new Error(`Motor ${index + 1} position is not finite`);
                    }
                    document.getElementById(`motor-units-${index + 1}`).textContent =
                        units.toFixed(2);
                    document.getElementById(`motor-degrees-${index + 1}`).textContent =
                        `${degrees.toFixed(2)}°`;
                }
                document.getElementById('motor-degrees-7').textContent =
                    `${Number(result.gripper_commanded_degrees).toFixed(1)}° (commanded)`;
                status.textContent =
                    `Updated ${new Date().toLocaleTimeString()}.`;
            } catch (error) {
                status.textContent = `Unable to read motor positions: ${error.message}`;
            } finally {
                motorPositionReadInProgress = false;
            }
        }

        function setSpeed(motorId, value) {
            postRequest('/speed?motor=' + motorId + '&value=' + value)
                .then(response => {
                    if (!response.ok) {
                        return response.json().then(result => { throw new Error(result.error); });
                    }
                })
                .catch(error => alert('Unable to update speed: ' + error.message));
        }
        function updateIncrementLabel(motorId, value, updateDegreeInput = true) {
            const incrementLabel = document.getElementById('increment-value-' + motorId);
            if (motorId === 7) {
                incrementLabel.value = value + '°';
                return;
            }

            incrementLabel.value = value + ' units';
            const degreeSlider = document.getElementById('degree-' + motorId);
            const ratio = Number(degreeSlider.dataset.gearRatio);
            const degrees = Math.min(Number(degreeSlider.max), Number(value) / ratio);
            degreeSlider.value = String(degrees);
            document.getElementById('degree-value-' + motorId).value =
                degrees.toFixed(2) + '°';
            const degreeInput = document.getElementById('degree-number-' + motorId);
            if (updateDegreeInput) {
                degreeInput.value = degrees.toFixed(2);
            }
        }
        function updateMotorIncrementFromDegrees(
            motorId,
            value,
            updateDegreeInput = true
        ) {
            if (String(value).trim() === '' || !Number.isFinite(Number(value))) {
                return;
            }

            const incrementSlider = document.getElementById('increment-' + motorId);
            const degreeSlider = document.getElementById('degree-' + motorId);
            const ratio = Number(
                degreeSlider.dataset.gearRatio
            );
            const minimum = Number(incrementSlider.min);
            const maximum = Number(incrementSlider.max);
            const step = Number(incrementSlider.step);
            const minimumDegrees = minimum / ratio;
            const requestedDegrees = Math.min(
                Number(degreeSlider.max),
                Math.max(minimumDegrees, Number(value))
            );
            const requestedIncrement = requestedDegrees * ratio;
            const increment = Math.min(
                maximum,
                Math.max(
                    minimum,
                    minimum + Math.round((requestedIncrement - minimum) / step) * step
                )
            );
            incrementSlider.value = String(increment);
            updateIncrementLabel(
                motorId,
                incrementSlider.value,
                updateDegreeInput
            );
        }
        function setIncrementFromDegrees(motorId, fromSlider = false) {
            const degreeInput = document.getElementById('degree-number-' + motorId);
            if (!fromSlider && (
                degreeInput.value.trim() === '' ||
                !Number.isFinite(Number(degreeInput.value))
            )) {
                alert('Enter a valid degree increment before saving.');
                return;
            }
            if (!fromSlider) {
                updateMotorIncrementFromDegrees(motorId, degreeInput.value);
            }
            setIncrement(
                motorId,
                document.getElementById('increment-' + motorId).value
            );
        }
        function initializeMotorDegreeSliders() {
            for (let motorId = 1; motorId <= 6; motorId++) {
                const incrementSlider = document.getElementById('increment-' + motorId);
                const degreeSlider = document.getElementById('degree-' + motorId);
                const ratio = Number(degreeSlider.dataset.gearRatio);
                degreeSlider.min = String(Number(incrementSlider.min) / ratio);
                degreeSlider.step = 'any';
                const degreeInput = document.getElementById(
                    'degree-number-' + motorId
                );
                degreeInput.min = degreeSlider.min;
                degreeInput.max = degreeSlider.max;
                degreeInput.step = 'any';
                updateIncrementLabel(motorId, incrementSlider.value);
            }
        }
        function setIncrement(motorId, value) {
            postRequest('/increment?motor=' + motorId + '&value=' + value)
                .then(response => {
                    if (!response.ok) {
                        return response.json().then(result => { throw new Error(result.error); });
                    }
                })
                .catch(error => alert('Unable to update increment: ' + error.message));
        }
        initializeMotorDegreeSliders();

        async function jogCartesian(axis, direction) {
            const step = document.getElementById('cartesian-step-' + axis).value;
            const query = new URLSearchParams({
                axis,
                direction: String(direction),
                step_mm: step
            });
            const previousPoints = armPoints.map(point => [...point]);
            const previousJointDegrees = currentJointDegrees.slice();
            try {
                const response = await postRequest('/cartesian-jog?' + query);
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to jog Cartesian axis');
                }
                await loadRobotPose({ previousPoints, previousJointDegrees });
            } catch (error) {
                alert('Unable to jog Cartesian axis: ' + error.message);
            }
        }
        function updateCartesianStepLabel(axis, value) {
            document.getElementById('cartesian-step-value-' + axis).value =
                value + ' mm';
            document.getElementById('cartesian-step-plus-' + axis).textContent = value;
            document.getElementById('cartesian-step-minus-' + axis).textContent = value;
        }
        function setCartesianIncrement(axis, value) {
            const query = new URLSearchParams({ axis, value });
            postRequest('/cartesian-increment?' + query)
                .then(async response => {
                    if (!response.ok) {
                        const result = await response.json();
                        throw new Error(result.error);
                    }
                })
                .catch(error => alert('Unable to update Cartesian increment: ' + error.message));
        }

        const robotPageConfig = JSON.parse(document.getElementById("robot-config").textContent);
        let armPoints = robotPageConfig.referencePoints;
        let predictedArmPoints = null;
        let targetPoint = null;
        const dhParameters = robotPageConfig.dhParameters;
        let currentJointDegrees = Array(6).fill(0);
        let predictedJointDegrees = null;
        let poseComparisonLabel = 'Preview q (°)';
        let motorPositionRefreshTimer = null;
        const defaultCamera = {
            azimuth: Math.PI / 4,
            elevation: Math.atan(1 / Math.sqrt(2))
        };
        const camera = { ...defaultCamera };

        function projectIsometric([x, y, z]) {
            const cosAzimuth = Math.cos(camera.azimuth);
            const sinAzimuth = Math.sin(camera.azimuth);
            const rotatedX = cosAzimuth * x - sinAzimuth * y;
            const rotatedY = sinAzimuth * x + cosAzimuth * y;
            return [
                rotatedX,
                Math.cos(camera.elevation) * z
                    - Math.sin(camera.elevation) * rotatedY
            ];
        }

        function projectAxisDirection(axis, vector) {
            const [x, y] = projectIsometric(vector);
            return { axis, x, y };
        }

        const robotViews = [
            {
                id: 'view-top',
                project: ([x, y]) => [x, y],
                axes: 'X / Y',
                directions: [{ axis: 'X', x: 1, y: 0 }, { axis: 'Y', x: 0, y: 1 }]
            },
            {
                id: 'view-front',
                project: ([x, , z]) => [x, z],
                axes: 'X / Z',
                directions: [{ axis: 'X', x: 1, y: 0 }, { axis: 'Z', x: 0, y: 1 }]
            },
            {
                id: 'view-side',
                project: ([, y, z]) => [y, z],
                axes: 'Y / Z',
                directions: [{ axis: 'Y', x: 1, y: 0 }, { axis: 'Z', x: 0, y: 1 }]
            },
            {
                id: 'view-3d',
                project: projectIsometric,
                axes: 'isometric',
                directions: () => [
                    projectAxisDirection('X', [1, 0, 0]),
                    projectAxisDirection('Y', [0, 1, 0]),
                    projectAxisDirection('Z', [0, 0, 1])
                ]
            }
        ];
        function formatLivePoseStatus(xyz, jointDegrees) {
            const joints = jointDegrees
                .map((angle, index) => `J${index + 1} ${angle.toFixed(1)}°`)
                .join(' · ');
            return `Live pose · tool X ${xyz[0].toFixed(1)}, Y ${xyz[1].toFixed(1)}, Z ${xyz[2].toFixed(1)} mm
Joint angles · ${joints}`;
        }

        function renderSegmentDetails() {
            document.getElementById('pose-comparison-heading').textContent =
                poseComparisonLabel;
            document.getElementById('segment-details-body').innerHTML =
                dhParameters.map(([alpha, a, thetaOffset, d], index) => {
                    const predicted = predictedJointDegrees
                        ? predictedJointDegrees[index].toFixed(1)
                        : '—';
                    return `<tr>
                        <th scope="row">L${index + 1} / J${index + 1}</th>
                        <td>${a}</td>
                        <td>${d}</td>
                        <td>${alpha.toFixed(1)}</td>
                        <td>${thetaOffset.toFixed(1)}</td>
                        <td>${currentJointDegrees[index].toFixed(1)}</td>
                        <td>${predicted}</td>
                    </tr>`;
                }).join('');
        }

        function renderCalculationDetails(result, offset) {
            const content = document.getElementById('calculation-details-content');
            if (!result) {
                content.innerHTML =
                    '<p>Preview a target to see the formulas populated with the current pose and requested values.</p>';
                return;
            }

            const format = value => value.toFixed(2);
            const vector = values => `(${values.map(format).join(', ')})`;
            const jointChanges = result.joint_delta_degrees;
            const motorChanges = result.motor_rotation_changes;
            const hasPoseTarget = Boolean(result.grasp_orientation || result.tool_direction);
            const poseDescription = result.tool_direction
                ? `tool +Z direction ${vector(result.tool_direction)}, roll ${format(result.tool_roll_degrees)}°`
                : `${result.grasp_orientation} approach`;
            const inverseKinematicsDescription = hasPoseTarget
                ? 'A numerical 6×6 Jacobian solves position error and rotation-matrix orientation error together using damped least squares. Orientation rows are scaled by 100 mm/radian; each iteration is limited to 8° and converges to 0.25 mm position and 0.01 rad orientation tolerances.'
                : 'The XYZ-only solver uses damped least squares for position and leaves tool orientation unconstrained.';
            const inverseKinematicsMethod = hasPoseTarget
                ? `IK<sub>pose</sub>(p<sub>target</sub>, R<sub>target</sub>, q<sub>current</sub>)`
                : 'IK<sub>XYZ</sub>(p<sub>target</sub>, q<sub>current</sub>)';
            const inverseKinematicsFormula = hasPoseTarget
                ? `IK_pose(${vector(result.target_xyz)} mm, ${poseDescription}, q current) = q preview ${vector(result.predicted_joint_degrees)}°`
                : `IK_XYZ(${vector(result.target_xyz)} mm, q current) = q preview ${vector(result.predicted_joint_degrees)}°`;
            const motorLines = [
                ...jointChanges.slice(0, 4).map((delta, index) =>
                    `M${index + 1}: ΔM${index + 1} = s${index + 1} × G${index + 1} × Δq${index + 1} = (${result.motor_direction_signs[index]}) × (${format(result.joint_gear_ratios[index])}) × (${format(delta)}°) = ${format(motorChanges[index])}°`
                ),
                `M5: ΔM5 = s5 × G5 × (Δq5 + Δq6) = (${result.motor_direction_signs[4]}) × (${format(result.joint_gear_ratios[4])}) × (${format(jointChanges[4])}° + ${format(jointChanges[5])}°) = ${format(motorChanges[4])}°`,
                `M6: ΔM6 = s6 × G6 × (Δq6 − Δq5) = (${result.motor_direction_signs[5]}) × (${format(result.joint_gear_ratios[5])}) × (${format(jointChanges[5])}° − ${format(jointChanges[4])}°) = ${format(motorChanges[5])}°`
            ].join('\n');
            const dhMatrices = dhParameters.map(
                ([alphaDegrees, a, thetaOffset, d], index) => {
                    const thetaDegrees =
                        result.predicted_joint_degrees[index] + thetaOffset;
                    const alpha = alphaDegrees * Math.PI / 180;
                    const theta = thetaDegrees * Math.PI / 180;
                    const ca = Math.cos(alpha), sa = Math.sin(alpha);
                    const ct = Math.cos(theta), st = Math.sin(theta);
                    const matrix = [
                        [ct, -st, 0, a],
                        [st * ca, ct * ca, -sa, -d * sa],
                        [st * sa, ct * sa, ca, d * ca],
                        [0, 0, 0, 1]
                    ];
                    const matrixText = matrix
                        .map(row => `[ ${row.map(format).join(', ')} ]`)
                        .join('\n');
                    return `<section>
                        <h4>Link ${index + 1} / J${index + 1}: substituted DH transform</h4>
                        <p>α = ${format(alphaDegrees)}°, a = ${format(a)} mm, d = ${format(d)} mm; θ = q + θ offset = ${format(result.predicted_joint_degrees[index])}° + ${format(thetaOffset)}° = ${format(thetaDegrees)}°.</p>
                        <pre>T${index + 1} =
${matrixText}</pre>
                    </section>`;
                }
            ).join('');

            content.innerHTML = `
                <section>
                    <h4>1. Cartesian target</h4>
                    <p>Formula: p<sub>target</sub> = p<sub>current</sub> + (ΔX, ΔY, ΔZ).</p>
                    <pre>${vector(result.target_xyz)} mm = ${vector(result.current_xyz)} mm + ${vector(offset)} mm</pre>
                </section>
                <section>
                    <h4>2. Inverse kinematics and joint changes</h4>
                    <p>Formula: q<sub>preview</sub> = ${inverseKinematicsMethod}; Δq = q<sub>preview</sub> − q<sub>current</sub>. ${inverseKinematicsDescription}</p>
                    <pre>q current (J1–J6) = ${vector(result.current_joint_degrees)}°
${inverseKinematicsFormula}
Δq = q preview − q current = ${vector(jointChanges)}°</pre>
                </section>
                <section>
                    <h4>3. Modified DH transforms for the preview pose</h4>
                    <p>Craig modified-DH order for each incoming table row: T<sub>i−1,i</sub> = R<sub>x</sub>(α<sub>i</sub>) T<sub>x</sub>(a<sub>i</sub>) R<sub>z</sub>(q<sub>i</sub> + θ offset<sub>i</sub>) T<sub>z</sub>(d<sub>i</sub>). Thus θ<sub>i</sub> = q<sub>i</sub> + θ offset<sub>i</sub>, and T<sub>0→6</sub> = T<sub>0,1</sub> × … × T<sub>5,6</sub>; the tool position is the translation column of T<sub>0→6</sub>.</p>
                    <pre>T(α,a,d,θ) =
[ cosθ       −sinθ       0       a       ]
[ cosα·sinθ   cosα·cosθ  −sinα  −d·sinα ]
[ sinα·sinθ   sinα·cosθ   cosα   d·cosα ]
[ 0            0           0      1       ]</pre>
                    ${dhMatrices}
                    <p>Resulting tool XYZ = ${vector(result.target_xyz)} mm.</p>
                </section>
                <section>
                    <h4>4. Motor shaft rotations</h4>
                    <p>For M1–M4: ΔM<sub>i</sub> = s<sub>i</sub>G<sub>i</sub>Δq<sub>i</sub>. For the differential wrist: ΔM5 = s5G5(Δq5 + Δq6); ΔM6 = s6G6(Δq6 − Δq5). Zero offsets cancel in the deltas. Results are motor-shaft degrees, not encoder ticks.</p>
                    <pre>${motorLines}</pre>
                </section>
            `;
        }

        function renderAxisDirections(view) {
            const originX = 570, originY = 96, arrowLength = 34;
            const axisColors = { X: '#ff3b30', Y: '#34a853', Z: '#007aff' };
            let drawing = '<g aria-label="Positive base-frame axis directions"><rect x="520" y="42" width="112" height="108" rx="8" fill="#ffffff" fill-opacity="0.94" stroke="#e5e5ea"/>';
            const directions = typeof view.directions === 'function'
                ? view.directions()
                : view.directions;
            directions.forEach(({ axis, x, y }) => {
                const screenX = x, screenY = -y;
                const magnitude = Math.hypot(screenX, screenY);
                const unitX = screenX / magnitude, unitY = screenY / magnitude;
                const endX = originX + unitX * arrowLength;
                const endY = originY + unitY * arrowLength;
                const baseX = endX - unitX * 7, baseY = endY - unitY * 7;
                const perpendicularX = -unitY * 4, perpendicularY = unitX * 4;
                const labelAnchor = unitX < -0.25 ? 'end' : unitX > 0.25 ? 'start' : 'middle';
                drawing += `<line x1="${originX}" y1="${originY}" x2="${endX}" y2="${endY}" stroke="${axisColors[axis]}" stroke-width="3"/>`;
                drawing += `<polygon points="${endX},${endY} ${baseX + perpendicularX},${baseY + perpendicularY} ${baseX - perpendicularX},${baseY - perpendicularY}" fill="${axisColors[axis]}"/>`;
                drawing += `<text x="${endX + unitX * 9}" y="${endY + unitY * 9}" fill="${axisColors[axis]}" font-size="13" font-weight="700" text-anchor="${labelAnchor}" dominant-baseline="middle">+${axis}</text>`;
            });
            drawing += `<circle cx="${originX}" cy="${originY}" r="3" fill="#1c1c1e"/></g>`;
            return drawing;
        }

        function renderRobotViews() {
            robotViews.forEach(view => {
                const svg = document.getElementById(view.id);
                const projectedArm = armPoints.map(view.project);
                const projectedPrediction = predictedArmPoints
                    ? predictedArmPoints.map(view.project)
                    : null;
                const projectedTarget = targetPoint ? view.project(targetPoint) : null;
                const allPoints = [
                    ...projectedArm,
                    ...(projectedPrediction || []),
                    ...(projectedTarget ? [projectedTarget] : [])
                ];
                const xs = allPoints.map(point => point[0]);
                const ys = allPoints.map(point => point[1]);
                const minX = Math.min(...xs), maxX = Math.max(...xs);
                const minY = Math.min(...ys), maxY = Math.max(...ys);
                const spanX = Math.max(maxX - minX, 1);
                const spanY = Math.max(maxY - minY, 1);
                const padding = 34;
                const scale = Math.min((640 - padding * 2) / spanX, (220 - padding * 2) / spanY);
                const centerX = (minX + maxX) / 2;
                const centerY = (minY + maxY) / 2;
                const screenPoint = ([x, y]) => [
                    320 + (x - centerX) * scale,
                    110 - (y - centerY) * scale
                ];
                const screenArm = projectedArm.map(screenPoint);
                const pointsAttribute = screenArm.map(point => point.join(',')).join(' ');
                let drawing = '<rect x="0" y="0" width="640" height="220" rx="8" fill="#fafafa"/>';
                for (let index = 1; index < 10; index++) {
                    const x = index * 64, y = index * 22;
                    drawing += `<path d="M ${x} 0 V 220 M 0 ${y} H 640" stroke="#eeeeF2" stroke-width="1"/>`;
                }
                drawing += `<polyline points="${pointsAttribute}" fill="none" stroke="#007aff" stroke-width="10" stroke-linecap="round" stroke-linejoin="round"/>`;
                screenArm.forEach((point, index) => {
                    const radius = index === 0 ? 9 : 7;
                    drawing += `<circle cx="${point[0]}" cy="${point[1]}" r="${radius}" fill="${index === 0 ? '#1c1c1e' : '#ffffff'}" stroke="#007aff" stroke-width="4"/>`;
                });
                if (projectedPrediction) {
                    const screenPrediction = projectedPrediction.map(screenPoint);
                    const predictedAttribute = screenPrediction.map(point => point.join(',')).join(' ');
                    drawing += `<polyline points="${predictedAttribute}" fill="none" stroke="#34c759" stroke-width="8" stroke-linecap="round" stroke-linejoin="round" stroke-dasharray="12 6"/>`;
                    screenPrediction.forEach((point, index) => {
                        drawing += `<circle cx="${point[0]}" cy="${point[1]}" r="${index === 0 ? 8 : 6}" fill="#ffffff" stroke="#34c759" stroke-width="4"/>`;
                    });
                }
                const jointLabelOffsets = [
                    [10, -12], [10, 18], [10, -12],
                    [-10, 18], [10, -12], [-10, 18]
                ];
                screenArm.slice(1).forEach((point, index) => {
                    const [offsetX, offsetY] = jointLabelOffsets[index];
                    const anchor = offsetX < 0 ? 'end' : 'start';
                    drawing += `<text x="${point[0] + offsetX}" y="${point[1] + offsetY}" fill="#0056b3" font-size="14" font-weight="700" text-anchor="${anchor}" dominant-baseline="middle" paint-order="stroke" stroke="#fafafa" stroke-width="4" stroke-linejoin="round">J${index + 1}</text>`;
                });
                if (projectedTarget) {
                    const target = screenPoint(projectedTarget);
                    const tool = screenArm[screenArm.length - 1];
                    drawing += `<line x1="${tool[0]}" y1="${tool[1]}" x2="${target[0]}" y2="${target[1]}" stroke="#ff9500" stroke-width="2" stroke-dasharray="7 6"/>`;
                    drawing += `<circle cx="${target[0]}" cy="${target[1]}" r="10" fill="#ff3b30" stroke="#ffffff" stroke-width="3"/>`;
                    drawing += `<path d="M ${target[0] - 15} ${target[1]} H ${target[0] + 15} M ${target[0]} ${target[1] - 15} V ${target[1] + 15}" stroke="#ff3b30" stroke-width="2"/>`;
                }
                drawing += renderAxisDirections(view);
                drawing += `<text x="14" y="204" fill="#636366" font-size="13">${view.axes} · mm</text>`;
                svg.innerHTML = drawing;
            });
        }

        const rotatableView = document.getElementById('view-3d');
        let orbitDrag = null;
        const minimumElevation = 0.08;
        const maximumElevation = Math.PI / 2 - minimumElevation;
        const radiansPerPixel = 0.01;

        rotatableView.addEventListener('pointerdown', event => {
            if (event.pointerType === 'mouse' && event.button !== 0) {
                return;
            }
            orbitDrag = {
                pointerId: event.pointerId,
                x: event.clientX,
                y: event.clientY
            };
            rotatableView.setPointerCapture(event.pointerId);
            rotatableView.classList.add('is-dragging');
            event.preventDefault();
        });

        rotatableView.addEventListener('pointermove', event => {
            if (!orbitDrag || event.pointerId !== orbitDrag.pointerId) {
                return;
            }
            const deltaX = event.clientX - orbitDrag.x;
            const deltaY = event.clientY - orbitDrag.y;
            orbitDrag.x = event.clientX;
            orbitDrag.y = event.clientY;
            camera.azimuth += deltaX * radiansPerPixel;
            camera.elevation = Math.max(
                minimumElevation,
                Math.min(
                    maximumElevation,
                    camera.elevation + deltaY * radiansPerPixel
                )
            );
            renderRobotViews();
        });

        function finishOrbitDrag(event) {
            if (!orbitDrag || event.pointerId !== orbitDrag.pointerId) {
                return;
            }
            orbitDrag = null;
            rotatableView.classList.remove('is-dragging');
        }

        rotatableView.addEventListener('pointerup', finishOrbitDrag);
        rotatableView.addEventListener('pointercancel', finishOrbitDrag);
        rotatableView.addEventListener('keydown', event => {
            const rotationStep = Math.PI / 24;
            if (event.key === 'ArrowLeft') {
                camera.azimuth -= rotationStep;
            } else if (event.key === 'ArrowRight') {
                camera.azimuth += rotationStep;
            } else if (event.key === 'ArrowUp') {
                camera.elevation = Math.min(
                    maximumElevation,
                    camera.elevation + rotationStep
                );
            } else if (event.key === 'ArrowDown') {
                camera.elevation = Math.max(
                    minimumElevation,
                    camera.elevation - rotationStep
                );
            } else {
                return;
            }
            event.preventDefault();
            renderRobotViews();
        });
        document.getElementById('reset-3d-view').addEventListener('click', () => {
            camera.azimuth = defaultCamera.azimuth;
            camera.elevation = defaultCamera.elevation;
            renderRobotViews();
            rotatableView.focus();
        });

        const approachInputAxes = ['x', 'y', 'z'];
        const approachOffsetInputs = approachInputAxes.map(axis =>
            document.getElementById(`approach-offset-${axis}`)
        );
        const approachDirectionInputs = approachInputAxes.map(axis =>
            document.getElementById(`approach-direction-${axis}`)
        );
        const approachRollInput = document.getElementById('approach-roll-degrees');
        const applyApproachButton = document.getElementById('apply-approach');
        let approachPreviewKey = null;

        function readApproachPoseInputs() {
            const readValues = inputs => inputs.map(input =>
                input.value.trim() === '' ? NaN : Number(input.value)
            );
            const offset = readValues(approachOffsetInputs);
            const direction = readValues(approachDirectionInputs);
            const roll_degrees = approachRollInput.value.trim() === ''
                ? NaN
                : Number(approachRollInput.value);
            if (
                !offset.every(Number.isFinite)
                || !direction.every(Number.isFinite)
                || !Number.isFinite(roll_degrees)
            ) {
                throw new Error('Enter finite numbers for position, direction, and roll.');
            }
            if (Math.hypot(...direction) <= 1e-12) {
                throw new Error('The gripper direction cannot be the zero vector.');
            }
            return { offset, direction, roll_degrees };
        }

        function invalidateApproachPreview() {
            approachPreviewKey = null;
            applyApproachButton.disabled = true;
            poseComparisonLabel = 'Preview q (°)';
            document.getElementById('pose-comparison-label').textContent =
                'Target pose (preview)';
            const status = document.getElementById('approach-status');
            status.classList.remove('warning');
            status.textContent = 'Pose changed. Preview the new target before applying it.';
            predictedArmPoints = null;
            predictedJointDegrees = null;
            targetPoint = null;
            renderCalculationDetails(null);
            renderSegmentDetails();
            renderRobotViews();
        }

        [...approachOffsetInputs, ...approachDirectionInputs, approachRollInput].forEach(input => {
            input.addEventListener('input', invalidateApproachPreview);
        });

        document.getElementById('preview-approach').addEventListener('click', async () => {
            const status = document.getElementById('approach-status');
            status.classList.remove('warning');
            applyApproachButton.disabled = true;
            approachPreviewKey = null;
            try {
                const { offset, direction, roll_degrees } = readApproachPoseInputs();
                const previewKey = JSON.stringify([offset, direction, roll_degrees]);
                status.textContent = 'Calculating gripper pose…';
                const response = await postRequest(
                    '/api/v1/cartesian/approach/preview',
                    { offset, direction, roll_degrees }
                );
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to calculate gripper pose');
                }
                if (
                    JSON.stringify(readApproachPoseInputs())
                    !== JSON.stringify({ offset, direction, roll_degrees })
                ) {
                    throw new Error('Inputs changed while previewing. Preview the updated pose.');
                }
                armPoints = result.current_points;
                predictedArmPoints = result.predicted_points;
                predictedJointDegrees = result.predicted_joint_degrees;
                poseComparisonLabel = 'Preview q (°)';
                document.getElementById('pose-comparison-label').textContent =
                    'Target pose (preview)';
                currentJointDegrees = result.current_joint_degrees;
                targetPoint = result.target_xyz;
                renderCalculationDetails(result, offset);
                renderSegmentDetails();
                const violations = result.joint_limit_violations || [];
                if (violations.length) {
                    const details = violations
                        .map(({ joint, delta_degrees, limit_degrees }) =>
                            `J${joint} ${delta_degrees.toFixed(2)}° (limit ±${limit_degrees.toFixed(2)}°)`
                        )
                        .join('; ');
                    status.classList.add('warning');
                    status.textContent =
                        `WARNING — over joint limit: ${details}. Reduce the requested motion or review the configured limit; this pose cannot be applied under the current limit.`;
                } else {
                    approachPreviewKey = previewKey;
                    applyApproachButton.disabled = false;
                    status.textContent =
                        `Previewed offset (${offset.map(value => value.toFixed(1)).join(', ')}) mm, tool +Z direction (${result.tool_direction.map(value => value.toFixed(3)).join(', ')}), roll ${result.tool_roll_degrees}°. Predicted joint changes: ${result.joint_delta_degrees.map(value => value.toFixed(1)).join(', ')}°. Preview only; no motors moved.`;
                }
                renderRobotViews();
            } catch (error) {
                predictedArmPoints = null;
                predictedJointDegrees = null;
                targetPoint = null;
                poseComparisonLabel = 'Preview q (°)';
                document.getElementById('pose-comparison-label').textContent =
                    'Target pose (preview)';
                renderCalculationDetails(null);
                renderSegmentDetails();
                status.classList.remove('warning');
                status.textContent = `Unable to preview approach: ${error.message}`;
                renderRobotViews();
            }
        });

        applyApproachButton.addEventListener('click', async () => {
            let pose;
            try {
                pose = readApproachPoseInputs();
            } catch (error) {
                document.getElementById('approach-status').textContent = error.message;
                return;
            }
            const previewKey = JSON.stringify([
                pose.offset,
                pose.direction,
                pose.roll_degrees
            ]);
            if (approachPreviewKey !== previewKey) {
                return;
            }
            if (!window.confirm(
                `Apply this gripper pose? Move by (${pose.offset.join(', ')}) mm, point tool +Z along (${pose.direction.join(', ')}), and roll ${pose.roll_degrees}°.`
            )) {
                return;
            }

            const status = document.getElementById('approach-status');
            const previousPoints = armPoints.map(point => [...point]);
            const previousJointDegrees = currentJointDegrees.slice();
            applyApproachButton.disabled = true;
            status.textContent = 'Applying gripper pose…';
            try {
                const response = await postRequest(
                    '/api/v1/cartesian/approach',
                    pose
                );
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to apply gripper pose');
                }
                approachPreviewKey = null;
                status.textContent = 'Applied gripper pose.';
                await loadRobotPose({ previousPoints, previousJointDegrees });
            } catch (error) {
                status.textContent = `Unable to apply gripper pose: ${error.message}`;
            }
        });

        const approachSequenceCommands = document.getElementById(
            'approach-sequence-commands'
        );
        const addApproachCommandButton = document.getElementById(
            'add-approach-command'
        );
        const approachSequenceAddMenu = document.getElementById(
            'approach-sequence-add-menu'
        );
        const runApproachSequenceButton = document.getElementById(
            'run-approach-sequence'
        );
        const approachSequenceStatus = document.getElementById(
            'approach-sequence-status'
        );
        let approachSequenceRunning = false;

        function updateApproachSequenceControls() {
            const rows = [...approachSequenceCommands.children];
            rows.forEach((row, index) => {
                row.querySelector('.sequence-command-number').textContent =
                    String(index + 1);
                const removeButton = row.querySelector('.sequence-remove-button');
                removeButton.setAttribute('aria-label', `Remove command ${index + 1}`);
                removeButton.hidden = rows.length === 1;
                removeButton.disabled = approachSequenceRunning;
                row.querySelectorAll('input').forEach(input => {
                    input.disabled = approachSequenceRunning;
                });
            });
            addApproachCommandButton.disabled =
                approachSequenceRunning || rows.length >= 10;
            approachSequenceAddMenu.querySelectorAll('button').forEach(button => {
                button.disabled = approachSequenceRunning || rows.length >= 10;
            });
            runApproachSequenceButton.disabled =
                approachSequenceRunning;
            runApproachSequenceButton.textContent = approachSequenceRunning
                ? 'Sequence running…'
                : 'Run sequence';
        }

        function showApproachSequenceReadyStatus() {
            const count = approachSequenceCommands.children.length;
            approachSequenceStatus.textContent =
                `${count} ${count === 1 ? 'command' : 'commands'} ready.`;
        }

        addApproachCommandButton.addEventListener('click', () => {
            const rows = [...approachSequenceCommands.children];
            if (rows.length >= 10 || approachSequenceRunning) {
                return;
            }
            approachSequenceAddMenu.hidden = !approachSequenceAddMenu.hidden;
            addApproachCommandButton.setAttribute(
                'aria-expanded',
                String(!approachSequenceAddMenu.hidden)
            );
        });

        approachSequenceAddMenu.addEventListener('click', event => {
            const addButton = event.target.closest('[data-add-command]');
            if (!addButton || approachSequenceRunning) {
                return;
            }
            const rows = [...approachSequenceCommands.children];
            if (rows.length >= 10) {
                return;
            }
            const row = rows[0].cloneNode(true);
            const type = addButton.dataset.addCommand;
            row.dataset.commandType = type;
            row.querySelector('.sequence-action-title').textContent =
                type === 'close-gripper' ? 'Close gripper' : 'Move arms';
            row.querySelector('.approach-sequence-arm-fields').hidden =
                type !== 'arm';
            row.querySelectorAll('input').forEach(input => {
                input.value = input.defaultValue;
            });
            approachSequenceCommands.append(row);
            approachSequenceAddMenu.hidden = true;
            addApproachCommandButton.setAttribute('aria-expanded', 'false');
            updateApproachSequenceControls();
            showApproachSequenceReadyStatus();
        });

        approachSequenceCommands.addEventListener('click', event => {
            const removeButton = event.target.closest('.sequence-remove-button');
            if (!removeButton || approachSequenceRunning) {
                return;
            }
            removeButton.closest('.approach-sequence-command').remove();
            updateApproachSequenceControls();
            showApproachSequenceReadyStatus();
        });

        function readApproachSequence() {
            return [...approachSequenceCommands.children].map((row, index) => {
                if (row.dataset.commandType === 'close-gripper') {
                    return { type: 'close-gripper' };
                }
                const read = field => {
                    const input = row.querySelector(`[data-field="${field}"]`);
                    const value = input.value.trim() === '' ? NaN : Number(input.value);
                    if (!Number.isFinite(value)) {
                        throw new Error(
                            `Command ${index + 1}: enter finite numbers for all fields.`
                        );
                    }
                    return value;
                };
                const pose = {
                    offset: ['x', 'y', 'z'].map(axis => read(`offset-${axis}`)),
                    direction: ['x', 'y', 'z'].map(axis => read(`direction-${axis}`)),
                    roll_degrees: read('roll-degrees')
                };
                if (Math.hypot(...pose.direction) <= 1e-12) {
                    throw new Error(
                        `Command ${index + 1}: the gripper direction cannot be the zero vector.`
                    );
                }
                return { type: 'arm', pose };
            });
        }

        function wait(milliseconds) {
            return new Promise(resolve => setTimeout(resolve, milliseconds));
        }

        runApproachSequenceButton.addEventListener('click', async () => {
            let commands;
            try {
                commands = readApproachSequence();
            } catch (error) {
                approachSequenceStatus.textContent = error.message;
                return;
            }
            if (!window.confirm(
                `Run ${commands.length} command${commands.length === 1 ? '' : 's'} in order?\n${commands.map((command, index) => `${index + 1}. ${command.type === 'close-gripper' ? 'Close gripper' : 'Move arms'}`).join('\n')}`
            )) {
                return;
            }

            approachSequenceAddMenu.hidden = true;
            addApproachCommandButton.setAttribute('aria-expanded', 'false');
            approachSequenceRunning = true;
            updateApproachSequenceControls();
            let completedCommands = 0;
            let activeCommand = 1;
            try {
                for (const [index, command] of commands.entries()) {
                    activeCommand = index + 1;
                    let response;
                    let previousPoints = armPoints.map(point => [...point]);
                    let previousJointDegrees = currentJointDegrees.slice();
                    if (command.type === 'close-gripper') {
                        approachSequenceStatus.textContent =
                            `Command ${activeCommand} of ${commands.length}: closing gripper…`;
                        response = await postRequest('/api/v1/gripper/close', {
                            additional_degrees: 10
                        });
                    } else {
                        approachSequenceStatus.textContent =
                            `Command ${activeCommand} of ${commands.length}: previewing arm target…`;
                        const previewResponse = await postRequest(
                            '/api/v1/cartesian/approach/preview',
                            command.pose
                        );
                        const preview = await previewResponse.json();
                        if (!previewResponse.ok) {
                            throw new Error(
                                preview.error || 'Unable to preview gripper pose'
                            );
                        }
                        previousPoints = preview.current_points;
                        previousJointDegrees = preview.current_joint_degrees;
                        const violations = preview.joint_limit_violations || [];
                        if (violations.length) {
                            const details = violations
                                .map(({ joint, delta_degrees, limit_degrees }) =>
                                    `J${joint} ${delta_degrees.toFixed(2)}° (limit ±${limit_degrees.toFixed(2)}°)`
                                )
                                .join('; ');
                            throw new Error(`Joint limit exceeded: ${details}`);
                        }

                        approachSequenceStatus.textContent =
                            `Command ${activeCommand} of ${commands.length}: moving arms…`;
                        response = await postRequest(
                            '/api/v1/cartesian/approach',
                            command.pose
                        );
                    }
                    const result = await response.json();
                    if (!response.ok) {
                        throw new Error(
                            result.error ||
                            (command.type === 'close-gripper'
                                ? 'Unable to close gripper'
                                : 'Unable to move arms')
                        );
                    }
                    await loadRobotPose({ previousPoints, previousJointDegrees });
                    completedCommands++;
                    approachSequenceStatus.textContent =
                        `Command ${activeCommand} of ${commands.length} complete.`;
                    if (activeCommand < commands.length) {
                        approachSequenceStatus.textContent =
                            `Command ${activeCommand} of ${commands.length} complete. Waiting 1 second before the next command…`;
                        await wait(1000);
                    }
                }
                approachSequenceStatus.textContent =
                    `Sequence complete: ${completedCommands} of ${commands.length} commands executed.`;
            } catch (error) {
                approachSequenceStatus.textContent =
                    `Sequence stopped at command ${activeCommand} of ${commands.length}: ${error.message} No later commands were sent.`;
            } finally {
                approachSequenceRunning = false;
                updateApproachSequenceControls();
            }
        });
        updateApproachSequenceControls();

        async function loadRobotPose({ previousPoints = null, previousJointDegrees = null } = {}) {
            const status = document.getElementById('pose-status');
            status.textContent = 'Reading live robot pose…';
            predictedArmPoints = null;
            predictedJointDegrees = null;
            poseComparisonLabel = 'Preview q (°)';
            document.getElementById('pose-comparison-label').textContent =
                'Target pose (preview)';
            targetPoint = null;
            const targetStatus = document.getElementById('target-status');
            targetStatus.classList.remove('warning');
            targetStatus.textContent = 'No target preview.';
            renderCalculationDetails(null);
            renderSegmentDetails();
            renderRobotViews();
            if (motorPositionRefreshTimer === null) {
                motorPositionRefreshTimer = window.setInterval(loadMotorPositions, 2000);
            }
            loadSavedMotorPositionStatus();
            try {
                const response = await fetch('/robot-state');
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to read robot pose');
                }
                armPoints = result.points;
                currentJointDegrees = result.joint_degrees;
                if (previousPoints && previousJointDegrees) {
                    predictedArmPoints = previousPoints.map(point => [...point]);
                    predictedJointDegrees = previousJointDegrees.slice();
                    poseComparisonLabel = 'Previous q (°)';
                    document.getElementById('pose-comparison-label').textContent =
                        'Previous pose';
                }
                const confirmButton = document.getElementById('confirm-calibration-button');
                if (confirmButton) {
                    confirmButton.hidden = true;
                }
                renderSegmentDetails();
                status.textContent = formatLivePoseStatus(
                    result.xyz,
                    result.joint_degrees
                );
                await loadMotorPositions();
                renderRobotViews();
                await loadCameraArmTarget();
                return true;
            } catch (error) {
                status.textContent = `Reference pose shown; live pose unavailable: ${error.message}`;
                return false;
            }
        }

        async function calibrateZeroPose() {
            if (!window.confirm(
                'First align all joints to the DH zero reference pose. This action only reads encoder positions; it will not move the motors. Capture this pose as zero?'
            )) {
                return;
            }
            const status = document.getElementById('pose-status');
            status.textContent = 'Capturing DH zero from encoder readings; motors will not move…';
            try {
                const response = await postRequest('/calibrate-zero');
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to capture DH zero');
                }

                armPoints = result.points;
                currentJointDegrees = result.joint_degrees;
                const confirmButton = document.getElementById('confirm-calibration-button');
                if (confirmButton) {
                    confirmButton.hidden = true;
                }
                predictedArmPoints = null;
                predictedJointDegrees = null;
                poseComparisonLabel = 'Preview q (°)';
                document.getElementById('pose-comparison-label').textContent =
                    'Target pose (preview)';
                targetPoint = null;
                document.getElementById('target-status').textContent =
                    'No target preview.';
                document.getElementById('target-status').classList.remove('warning');
                renderCalculationDetails(null);
                renderSegmentDetails();
                status.textContent =
                    `DH zero captured for this run; no motors moved. ${formatLivePoseStatus(result.xyz, result.joint_degrees)}`;
                renderRobotViews();
                await loadCameraArmTarget();
            } catch (error) {
                status.textContent = `Unable to capture DH zero: ${error.message}`;
            }
        }

        async function homeJoints() {
            if (!window.confirm(
                'Homing MOVES the arm: each joint with a home sensor scans until it finds the sensor, then centers on it. Make sure the arm is clear and the emergency stop is within reach. Continue?'
            )) {
                return;
            }
            const button = document.getElementById('home-joints-button');
            const status = document.getElementById('homing-status');
            button.disabled = true;
            status.textContent = 'Homing in progress; the arm is moving…';
            try {
                const response = await postRequest('/api/v1/homing', { operator_confirmed: true });
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to home the joints');
                }
                status.textContent = 'Homing complete: ' + result.joints.map((joint) =>
                    `J${joint.joint} centered at ${joint.center_joint_angle.toFixed(2)}° (sensor width ${joint.sensor_width_degrees.toFixed(2)}°)`
                ).join('; ') + '.';
            } catch (error) {
                status.textContent = `Homing failed: ${error.message}`;
            } finally {
                button.disabled = false;
            }
        }

        async function confirmSavedCalibration() {
            if (!window.confirm(
                'Verify that the arm is physically at DH zero before activating the saved encoder offsets. Continue?'
            )) {
                return;
            }
            const status = document.getElementById('pose-status');
            status.textContent = 'Confirming saved calibration for this run…';
            try {
                const response = await postRequest('/api/v1/calibration/confirm');
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to confirm saved calibration');
                }
                status.textContent = 'Saved DH-zero calibration confirmed for this run.';
                document.getElementById('confirm-calibration-button').hidden = true;
                await loadRobotPose();
                await loadCameraArmTarget();
            } catch (error) {
                status.textContent = `Unable to confirm calibration: ${error.message}`;
            }
        }

        async function resetSoftwareStop() {
            if (!window.confirm(
                'Only reset after inspecting the robot and ensuring the area is safe. Reset the software stop latch?'
            )) {
                return;
            }
            await postAction('/api/v1/safety/reset', { operator_confirmed: true });
        }

        document.getElementById('target-form').addEventListener('submit', async event => {
            event.preventDefault();
            const targetStatus = document.getElementById('target-status');
            targetStatus.classList.remove('warning');
            const offset = ['dx', 'dy', 'dz'].map(axis => Number(document.getElementById('target-' + axis).value));
            if (!offset.every(Number.isFinite)) {
                targetStatus.textContent = 'Enter finite offsets for ΔX, ΔY, and ΔZ.';
                return;
            }
            predictedArmPoints = null;
            predictedJointDegrees = null;
            targetPoint = null;
            poseComparisonLabel = 'Preview q (°)';
            document.getElementById('pose-comparison-label').textContent =
                'Target pose (preview)';
            renderCalculationDetails(null);
            renderSegmentDetails();
            renderRobotViews();
            targetStatus.textContent = 'Calculating predicted arm pose…';
            const query = new URLSearchParams({
                dx: String(offset[0]),
                dy: String(offset[1]),
                dz: String(offset[2])
            });
            try {
                const response = await postRequest('/cartesian-preview?' + query);
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to calculate target pose');
                }
                armPoints = result.current_points;
                predictedArmPoints = result.predicted_points;
                targetPoint = result.target_xyz;
                poseComparisonLabel = 'Preview q (°)';
                document.getElementById('pose-comparison-label').textContent =
                    'Target pose (preview)';
                currentJointDegrees = result.current_joint_degrees;
                predictedJointDegrees = result.predicted_joint_degrees;
                renderCalculationDetails(result, offset);
                renderSegmentDetails();
                document.getElementById('pose-status').textContent =
                    formatLivePoseStatus(
                        result.current_xyz,
                        result.current_joint_degrees
                    );
                const targetText = result.target_xyz.map(value => value.toFixed(1)).join(', ');
                const jointChanges = result.joint_delta_degrees.map(value => value.toFixed(1)).join(', ');
                const motorRotations = result.motor_rotation_changes
                    .map((degrees, index) => `M${index + 1} ${degrees.toFixed(1)}°`)
                    .join(', ');
                const previewSummary = result.grasp_orientation
                    ? `Predicted ${result.grasp_orientation} approach at XYZ (${targetText}) mm; joint Δ° (J1–J6): (${jointChanges}); motor-shaft Δ°: ${motorRotations}. M5/M6 form the differential wrist pair. Preview only; no motors moved.`
                    : `Predicted position-only XYZ target (${targetText}) mm; tool orientation may change. Preview only; no motors moved.`;
                const violations = result.joint_limit_violations || [];
                if (violations.length) {
                    const details = violations
                        .map(({ joint, delta_degrees, limit_degrees }) =>
                            `J${joint} ${delta_degrees.toFixed(2)}° (limit ±${limit_degrees.toFixed(2)}°)`
                        )
                        .join('; ');
                    targetStatus.classList.add('warning');
                    targetStatus.textContent =
                        `WARNING — over joint limit: ${details}. ${previewSummary}`;
                } else {
                    targetStatus.textContent = previewSummary;
                }
                renderRobotViews();
            } catch (error) {
                predictedArmPoints = null;
                predictedJointDegrees = null;
                targetPoint = null;
                poseComparisonLabel = 'Preview q (°)';
                document.getElementById('pose-comparison-label').textContent =
                    'Target pose (preview)';
                renderCalculationDetails(null);
                renderSegmentDetails();
                targetStatus.classList.remove('warning');
                targetStatus.textContent = `Unable to preview target: ${error.message}`;
                renderRobotViews();
            }
        });

        document.getElementById('clear-target').addEventListener('click', () => {
            predictedArmPoints = null;
            predictedJointDegrees = null;
            targetPoint = null;
            renderCalculationDetails(null);
            const targetStatus = document.getElementById('target-status');
            targetStatus.classList.remove('warning');
            targetStatus.textContent = 'No target preview.';
                poseComparisonLabel = 'Preview q (°)';
                document.getElementById('pose-comparison-label').textContent =
                    'Target pose (preview)';
            renderSegmentDetails();
            renderRobotViews();
        });

        renderSegmentDetails();
        renderRobotViews();
        loadRobotPose();
